/**
 * @file Module_Elrs.h
 * @brief RadioMaster Pocket 遥控器接收模块，解析 ELRS 接收机输出的 CRSF 通道帧
 * @version 1.0
 */

#ifndef __MODULE_ELRS_H
#define __MODULE_ELRS_H

#ifdef __cplusplus
extern "C" {
#endif
#include "stm32f4xx_hal.h"
#include "stm32f4xx_hal_uart.h"

#ifdef __cplusplus
}
#endif // __cplusplus

#ifdef __cplusplus

#include <cstdint>

typedef struct{
    float stick_l_x; // 左摇杆横向
    float stick_l_y; // 左摇杆纵向
    float stick_r_x; // 右摇杆横向
    float stick_r_y; // 右摇杆纵向
    bool SWA;
    uint8_t SWB;
    uint8_t SWC;
    bool SWD;
    bool SWE;
    float roll;
}AirData;


class Elrs{
public:
    static constexpr uint8_t CHANNEL_COUNT = 16;
    static constexpr uint32_t TIMEOUT_MS = 100; // 有效通道帧超时时间，单位毫秒

    /**
     * @brief 获取唯一实例，首次传入非空句柄时绑定串口，后续调用不会切换串口
     * @param huart 接收机所接的串口句柄指针，例如 Elrs::getInstance(&huart1)
     */
    static Elrs& getInstance(UART_HandleTypeDef* huart);

    /**
     * @brief 在 MX_USARTx_UART_Init() 后启动接收，需开启该串口的全局中断
     * @return HAL_OK 表示接收已启动，串口应配置为 420000、8N1、非反相
     */
    HAL_StatusTypeDef init();

    /**
     * @brief 获取单个通道的 11 位原始值，中位为 992
     * @param channel 通道号 1~16，离线或通道号越界时返回 0
     */
    uint16_t getChannel(uint8_t channel) const;

    /**
     * @brief 一次读取同一帧的全部通道，channels[0] 对应 CH1
     * @return 未收到有效帧或已超时时返回 false，输出数组清零
     */
    bool getChannels(uint16_t (&channels)[CHANNEL_COUNT]) const;

    bool isOnline() const; // 判断近期是否收到有效通道帧

    static void rxEventCallback(UART_HandleTypeDef* huart, uint16_t size);
    static void errorCallback(UART_HandleTypeDef* huart);
	AirData getAirData();
   

static float toPercent(uint16_t raw)
{
    constexpr int MIN = 172;
    constexpr int MID = 992;
    constexpr int MAX = 1811;

    if (raw <= MIN) return -100.0f;
    if (raw >= MAX) return 100.0f;

    if (raw >= MID)
        return (raw - MID) * 100.0f / (MAX - MID);
    else
        return (raw - MID) * 100.0f / (MID - MIN);
}
private:
    // 保持单例
    explicit Elrs(UART_HandleTypeDef* huart);

    ~Elrs() = default;

    Elrs(const Elrs&) = delete;

    Elrs& operator = (const Elrs&) = delete;

    HAL_StatusTypeDef startReceive();
    void parseByte(uint8_t data);
    void decodeChannels();
    static uint8_t crc8(const uint8_t* data, uint8_t length);

    // CRSF 通道帧由地址、长度、类型、22 字节通道数据和 CRC 组成
    static constexpr uint8_t FRAME_SIZE = 26;
    static Elrs* s_instance_;              // 供串口中断回调使用
    UART_HandleTypeDef* huart_;            // 串口句柄
    uint8_t rx_buffer_[FRAME_SIZE] = {};   // 串口接收缓冲区
    uint8_t frame_[FRAME_SIZE] = {};       // 跨回调拼接的通道帧
    uint8_t frame_size_ = 0;
    uint32_t last_rx_ms_ = 0;              // 上次收到串口数据的时间

    uint16_t channels_[CHANNEL_COUNT] = {};
    volatile uint32_t last_frame_ms_ = 0;   // 上次通过校验的通道帧时间
    volatile bool has_frame_ = false;

    AirData AirData_ ;
	
};

#endif // __cplusplus

#endif // __MODULE_ELRS_H
