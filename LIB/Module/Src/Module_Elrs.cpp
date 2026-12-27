#include "Module_Elrs.h"
#include <cstring>

Elrs* Elrs::s_instance_ = nullptr;

// 私有构造函数，只绑定串口，允许在外设初始化前获取实例
Elrs::Elrs(UART_HandleTypeDef* huart) : huart_(huart)
{
}

// 获取单例实例
Elrs& Elrs::getInstance(UART_HandleTypeDef* huart)
{
    static Elrs instance(huart);
    if (instance.huart_ == nullptr) instance.huart_ = huart;
    return instance;
}

HAL_StatusTypeDef Elrs::init()
{
    if (huart_ == nullptr || huart_->Instance == nullptr || huart_->Init.BaudRate != 420000U ||
        huart_->Init.WordLength != UART_WORDLENGTH_8B || huart_->Init.Parity != UART_PARITY_NONE ||
        huart_->Init.StopBits != UART_STOPBITS_1 || !(huart_->Init.Mode & UART_MODE_RX))
    {
        return HAL_ERROR;
    }

    // 先完成回调和串口的绑定，再允许接收中断进入
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    HAL_StatusTypeDef status = (s_instance_ == nullptr) ? startReceive() : HAL_OK;
    __set_PRIMASK(primask);
    return status;
}

HAL_StatusTypeDef Elrs::startReceive()
{
    HAL_StatusTypeDef status = HAL_UARTEx_ReceiveToIdle_IT(huart_, rx_buffer_, sizeof(rx_buffer_));
    s_instance_ = (status == HAL_OK) ? this : nullptr;
    if (status != HAL_OK)
    {
        frame_size_ = 0;
        has_frame_ = false;
    }
    return status;
}

// 空闲或缓冲区收满时触发，同一串口中断不会重入，先开启下一次接收
void Elrs::rxEventCallback(UART_HandleTypeDef* huart, uint16_t size)
{
    Elrs* elrs = s_instance_;
    if (elrs == nullptr || huart != elrs->huart_) return;
    if (huart->ErrorCode != HAL_UART_ERROR_NONE) return; // 交给错误回调处理
    if (elrs->startReceive() != HAL_OK) return;

    // 断开后重新收到数据时，不能与断开前的残帧拼接
    uint32_t now = HAL_GetTick();
    if (now - elrs->last_rx_ms_ >= TIMEOUT_MS) elrs->frame_size_ = 0;
    elrs->last_rx_ms_ = now;

    if (size > sizeof(elrs->rx_buffer_))
    {
        elrs->frame_size_ = 0;
        return;
    }

    for (uint16_t i = 0; i < size; ++i)
    {
        elrs->parseByte(elrs->rx_buffer_[i]);
    }
}

// 串口出错时丢弃残帧，重新启动接收
void Elrs::errorCallback(UART_HandleTypeDef* huart)
{
    Elrs* elrs = s_instance_;
    if (elrs == nullptr || huart != elrs->huart_) return;

    elrs->frame_size_ = 0;
    HAL_UART_AbortReceive(huart);
    elrs->startReceive();
}

// CRC8-DVB-S2，校验范围为帧类型和载荷
uint8_t Elrs::crc8(const uint8_t* data, uint8_t length)
{
    uint8_t crc = 0;
    for (uint8_t i = 0; i < length; ++i)
    {
        crc ^= data[i];
        for (uint8_t bit = 0; bit < 8; ++bit)
        {
            crc = (crc & 0x80U) ? (crc << 1) ^ 0xD5U : (crc << 1);
        }
    }
    return crc;
}

void Elrs::parseByte(uint8_t data)
{
    // 帧头不匹配时，当前字节仍可能是下一个地址
    static constexpr uint8_t header[] = {0xC8, 0x18, 0x16};
    if (frame_size_ < sizeof(header) && data != header[frame_size_])
    {
        frame_size_ = 0;
        if (data != header[0]) return;
    }

    frame_[frame_size_++] = data;
    if (frame_size_ < FRAME_SIZE) return;

    // 只用通过校验的通道帧刷新在线状态
    if (crc8(frame_ + 2, FRAME_SIZE - 3) == frame_[FRAME_SIZE - 1])
    {
        decodeChannels();
    }

    // 保留可能重叠的下一帧头，即使噪声恰好通过 CRC 也能重新同步
    frame_size_ = 0;
    for (uint8_t i = 1; i < FRAME_SIZE; ++i)
    {
        if (frame_[i] != header[0]) continue;
        uint8_t remain = FRAME_SIZE - i;
        uint8_t length = (remain < sizeof(header)) ? remain : sizeof(header);
        if (std::memcmp(frame_ + i, header, length) == 0)
        {
            frame_size_ = remain;
            std::memmove(frame_, frame_ + i, remain);
            break;
        }
    }
}

// 16 个通道按低位在前连续排列，每个通道占 11 位
void Elrs::decodeChannels()
{
    const uint8_t* data = frame_ + 3;
    uint32_t bits = 0;
    uint8_t bit_count = 0;
    uint16_t channels[CHANNEL_COUNT];
    for (uint8_t i = 0; i < CHANNEL_COUNT; ++i)
    {
        while (bit_count < 11)
        {
            bits |= static_cast<uint32_t>(*data++) << bit_count;
            bit_count += 8;
        }
        channels[i] = bits & 0x07FFU;
        bits >>= 11;
        bit_count -= 11;
    }

    // 解包完成后一次性更新，避免读取到两帧混合的数据
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    std::memcpy(channels_, channels, sizeof(channels_));
    last_frame_ms_ = HAL_GetTick();
    has_frame_ = true;
    __set_PRIMASK(primask);
}

bool Elrs::isOnline() const
{
    if (!has_frame_) return false;
    uint32_t last_frame = last_frame_ms_;
    return HAL_GetTick() - last_frame < TIMEOUT_MS;
}

uint16_t Elrs::getChannel(uint8_t channel) const
{
    if (channel == 0 || channel > CHANNEL_COUNT) return 0;

    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    uint16_t value = isOnline() ? channels_[channel - 1] : 0;
    __set_PRIMASK(primask);
    return value;
}

bool Elrs::getChannels(uint16_t (&channels)[CHANNEL_COUNT]) const
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    bool online = isOnline();
    if (online)
        std::memcpy(channels, channels_, sizeof(channels_));
    else
        std::memset(channels, 0, sizeof(channels_));
    __set_PRIMASK(primask);
    return online;
}

int channel_num = 0;
AirData Elrs::getAirData()
    {
		
        AirData_.stick_r_x =toPercent(getChannel(1));
        AirData_.stick_r_y =toPercent(getChannel(2));
        AirData_.stick_l_y =toPercent(getChannel(3));
        AirData_.stick_l_x =toPercent(getChannel(4));
        AirData_.SWA = getChannel(5) > 992? true:false;
        if( getChannel(6) <990)
		{
			AirData_.SWB=0x00;
		}else if(getChannel(6)<1000&&getChannel(6)>990)
		{
			AirData_.SWB = 0x01;
		}else
		{
			AirData_.SWB=0x02;
		}
		channel_num= getChannel(7);
        if( getChannel(7) <990)
		{
			AirData_.SWC=0x00;
		}else if(getChannel(7)<1000&&getChannel(7)>990)
		{
			AirData_.SWC = 0x01;
		}else
		{
			AirData_.SWC=0x02;
		}
        AirData_.SWD = getChannel(8) > 992? true:false;
        AirData_.SWE = getChannel(9) > 992? true:false;
        AirData_.roll =toPercent(getChannel(10));
        return AirData_;
    }
// 工程已有同名 HAL 回调时，定义 MODULE_ELRS_EXTERNAL_CALLBACKS 并在原回调中转发
#ifndef MODULE_ELRS_EXTERNAL_CALLBACKS
extern "C" void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef* huart, uint16_t size)
{
    Elrs::rxEventCallback(huart, size);
}

extern "C" void HAL_UART_ErrorCallback(UART_HandleTypeDef* huart)
{
    Elrs::errorCallback(huart);
}
#endif
