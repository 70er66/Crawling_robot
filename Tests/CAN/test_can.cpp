#include "BSP_CAN.h"
#include <algorithm>
#include <array>
#include <cstdlib>
#include <deque>
#include <iostream>
#include <vector>

#define CHECK(condition) do { if (!(condition)) { \
    std::cerr << "FAIL line " << __LINE__ << ": " #condition << '\n'; \
    std::exit(1); } } while (false)

CAN_TypeDef testCan1 = {};
CAN_TypeDef testCan2 = {};

namespace {
uint32_t primask = 0, basepri = 0, ipsr = 0;
bool failStart = false, failNotify = false, failFilter = false;
bool failTx = false, failRx = false, failStop = false;
uint32_t freeMailboxes = 3;
unsigned txCalls = 0;
CAN_TxHeaderTypeDef lastTx = {};
std::array<uint8_t, 8> lastTxData = {};
std::vector<CAN_FilterTypeDef> filters;
struct Message {
    CAN_RxHeaderTypeDef header;
    std::array<uint8_t, 8> data;
};
std::deque<Message> rx[2][2];
int index(const CAN_HandleTypeDef* h) { return h->Instance == CAN1 ? 0 : 1; }

void inject(CAN_HandleTypeDef& h, uint32_t id, uint32_t fifo = CAN_RX_FIFO0,
            uint32_t ide = CAN_ID_STD, uint32_t rtr = CAN_RTR_DATA, uint32_t dlc = 8)
{
    Message msg = {};
    msg.header.StdId = ide == CAN_ID_STD ? id : 0;
    msg.header.ExtId = ide == CAN_ID_EXT ? id : 0;
    msg.header.IDE = ide;
    msg.header.RTR = rtr;
    msg.header.DLC = dlc;
    msg.data.fill(0xA5);
    rx[index(&h)][fifo].push_back(msg);
}

void interrupt(CAN_HandleTypeDef& h, uint32_t fifo = CAN_RX_FIFO0)
{
    ipsr = 20;
    if (fifo == CAN_RX_FIFO0) { HAL_CAN_RxFifo0MsgPendingCallback(&h); }
    else { HAL_CAN_RxFifo1MsgPendingCallback(&h); }
    ipsr = 0;
    CHECK(primask == 0);
}

void callback(const bsp::CanFrame& frame, void* context)
{
    CHECK(ipsr == 0 && primask == 0);
    static_cast<std::vector<uint32_t>*>(context)->push_back(frame.id);
}

uint32_t filterId(const CAN_FilterTypeDef& f)
{ return (f.FilterIdHigh << 16) | f.FilterIdLow; }
uint32_t filterMask(const CAN_FilterTypeDef& f)
{ return (f.FilterMaskIdHigh << 16) | f.FilterMaskIdLow; }
} // namespace

extern "C" {
uint32_t __get_PRIMASK(void) { return primask; }
uint32_t __get_BASEPRI(void) { return basepri; }
uint32_t __get_IPSR(void) { return ipsr; }
void __disable_irq(void) { primask = 1; }
void __set_PRIMASK(uint32_t value) { primask = value; }
HAL_CAN_StateTypeDef HAL_CAN_GetState(const CAN_HandleTypeDef* h) { return h->State; }
uint32_t HAL_CAN_GetError(const CAN_HandleTypeDef* h) { return h->ErrorCode; }
HAL_StatusTypeDef HAL_CAN_ConfigFilter(CAN_HandleTypeDef*, const CAN_FilterTypeDef* f)
{
    CHECK(primask == 1);
    filters.push_back(*f);
    return failFilter ? HAL_ERROR : HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_Start(CAN_HandleTypeDef* h)
{
    CHECK(primask == 0 && basepri == 0 && ipsr == 0);
    if (failStart) { h->State = HAL_CAN_STATE_ERROR; return HAL_ERROR; }
    h->State = HAL_CAN_STATE_LISTENING;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_Stop(CAN_HandleTypeDef* h)
{
    CHECK(primask == 0 && basepri == 0 && ipsr == 0);
    if (failStop) { h->State = HAL_CAN_STATE_ERROR; return HAL_ERROR; }
    h->State = HAL_CAN_STATE_READY;
    return HAL_OK;
}
HAL_StatusTypeDef HAL_CAN_ActivateNotification(CAN_HandleTypeDef* h, uint32_t bits)
{
    h->Instance->IER |= bits; // Also exercise rollback after partial activation.
    return failNotify ? HAL_ERROR : HAL_OK;
}
uint32_t HAL_CAN_GetTxMailboxesFreeLevel(const CAN_HandleTypeDef*) { return freeMailboxes; }
HAL_StatusTypeDef HAL_CAN_AddTxMessage(CAN_HandleTypeDef*, const CAN_TxHeaderTypeDef* h,
                                     const uint8_t* data, uint32_t* mailbox)
{
    CHECK(primask == 1);
    ++txCalls;
    lastTx = *h;
    std::copy(data, data + 8, lastTxData.begin());
    *mailbox = 2;
    return failTx ? HAL_ERROR : HAL_OK;
}
uint32_t HAL_CAN_GetRxFifoFillLevel(const CAN_HandleTypeDef* h, uint32_t fifo)
{ return static_cast<uint32_t>(rx[index(h)][fifo].size()); }
HAL_StatusTypeDef HAL_CAN_GetRxMessage(CAN_HandleTypeDef* h, uint32_t fifo,
                                     CAN_RxHeaderTypeDef* header, uint8_t* data)
{
    if (failRx) { return HAL_ERROR; }
    auto& queue = rx[index(h)][fifo];
    CHECK(!queue.empty());
    *header = queue.front().header;
    std::copy(queue.front().data.begin(), queue.front().data.end(), data);
    queue.pop_front();
    return HAL_OK;
}
} // extern C

int main()
{
    using namespace bsp;
    CAN_HandleTypeDef h1 = {CAN1, HAL_CAN_STATE_READY, 0};
    CAN_HandleTypeDef h2 = {CAN2, HAL_CAN_STATE_READY, 0};
    CanBus bus1(h1), bus2(h2);
    CanFrame frame;
    frame.id = 0x201;
    frame.dlc = 2;
    frame.data[0] = 0x12;
    frame.data[1] = 0x34;
    CHECK(bus1.send(frame) == CanStatus::NotStarted);
    CHECK(bus1.stop() == CanStatus::NotStarted);
    CHECK(bus1.start(nullptr, 1) == CanStatus::InvalidArgument);
    CanFilter invalid;
    invalid.id = 0x800;
    CHECK(bus1.start(&invalid, 1) == CanStatus::InvalidArgument);
    ipsr = 20;
    CHECK(bus1.start() == CanStatus::InvalidContext);
    ipsr = 0;
    primask = 1;
    CHECK(bus1.start() == CanStatus::InvalidContext);
    primask = 0;
    basepri = 0x50;
    CHECK(bus1.start() == CanStatus::InvalidContext);
    basepri = 0;

    CHECK(bus1.start() == CanStatus::Ok);
    CHECK(filters.size() == 14);
    CHECK(filters[0].FilterActivation == ENABLE && filterMask(filters[0]) == 0);
    for (std::size_t i = 0; i < 14; ++i) {
        CHECK(filters[i].FilterBank == i && filters[i].SlaveStartFilterBank == 14);
        if (i != 0) { CHECK(filters[i].FilterActivation == DISABLE); }
    }
    CHECK(bus1.start() == CanStatus::InUse);
    CanBus duplicate(h1);
    CHECK(duplicate.start() == CanStatus::InUse);
    CanFilter selected[2];
    selected[0].id = 0x201;
    selected[0].mask = 0x7FF;
    selected[1].id = 0x1ABCDE;
    selected[1].mask = 0x1FFFFFFF;
    selected[1].idType = CanIdType::Extended;
    selected[1].frameType = CanFrameType::Remote;
    selected[1].fifo = CanFifo::Fifo1;
    filters.clear();
    CHECK(bus2.start(selected, 2) == CanStatus::Ok);
    CHECK(filters.size() == 14 && filters[0].FilterBank == 14);
    CHECK(filterId(filters[0]) == (0x201u << 21));
    CHECK(filterMask(filters[0]) == ((0x7FFu << 21) | 6u));
    CHECK(filterId(filters[1]) == ((0x1ABCDEu << 3) | 6u));
    CHECK(filterMask(filters[1]) == ((0x1FFFFFFFu << 3) | 6u));
    CHECK(filters[1].FilterFIFOAssignment == CAN_FILTER_FIFO1);

    uint32_t mailbox = 0;
    CHECK(bus1.send(frame, &mailbox) == CanStatus::Ok && mailbox == 2);
    CHECK(lastTx.StdId == 0x201 && lastTx.IDE == CAN_ID_STD && lastTx.DLC == 2);
    CHECK(lastTxData[0] == 0x12 && lastTxData[1] == 0x34);
    freeMailboxes = 0;
    unsigned previousCalls = txCalls;
    CHECK(bus1.send(frame) == CanStatus::Busy && txCalls == previousCalls);
    freeMailboxes = 3;
    frame.dlc = 9;
    CHECK(bus1.send(frame) == CanStatus::InvalidArgument);
    frame.dlc = 8;
    frame.id = 0x800;
    CHECK(bus1.send(frame) == CanStatus::InvalidArgument);
    frame.idType = CanIdType::Extended;
    frame.frameType = CanFrameType::Remote;
    frame.id = 0x1FFFFFFF;
    CHECK(bus1.send(frame) == CanStatus::Ok);
    CHECK(lastTx.ExtId == frame.id && lastTx.IDE == CAN_ID_EXT && lastTx.RTR == CAN_RTR_REMOTE);
    failTx = true;
    CHECK(bus1.send(frame) == CanStatus::HalError);
    failTx = false;
    CHECK(bus1.statistics().txAccepted == 2 && bus1.statistics().txBusy == 1);

    std::vector<uint32_t> received;
    bus1.setReceiveCallback(callback, &received);
    inject(h1, 0x201);
    inject(h1, 0x202);
    interrupt(h1);
    CHECK(received.empty() && bus1.pending() == 2 && bus2.pending() == 0);
    CHECK(bus1.process(1) == 1 && received[0] == 0x201 && bus1.pending() == 1);
    CHECK(bus1.process() == 1 && received[1] == 0x202);
    bus1.setReceiveCallback(nullptr);
    inject(h1, 0x123, CAN_RX_FIFO1, CAN_ID_EXT, CAN_RTR_REMOTE, 8);
    interrupt(h1, CAN_RX_FIFO1);
    CHECK(bus1.process() == 0 && bus1.pending() == 1);
    CHECK(bus1.receive(frame));
    CHECK(frame.id == 0x123 && frame.idType == CanIdType::Extended && frame.dlc == 8);
    CHECK(frame.frameType == CanFrameType::Remote);
    for (uint8_t b : frame.data) { CHECK(b == 0); }
    inject(h2, 0x456, CAN_RX_FIFO1, CAN_ID_STD, CAN_RTR_DATA, 2);
    interrupt(h2, CAN_RX_FIFO1);
    CHECK(bus1.pending() == 0 && bus2.receive(frame));
    CHECK(frame.data[0] == 0xA5 && frame.data[1] == 0xA5 && frame.data[2] == 0);

    inject(h1, 0x100, CAN_RX_FIFO0, CAN_ID_STD, CAN_RTR_DATA, 9);
    interrupt(h1);
    CHECK(bus1.pending() == 0 && bus1.statistics().rxInvalid == 1);
    for (uint32_t i = 0; i < CanBus::RxCapacity + 2; ++i) {
        inject(h1, i);
        interrupt(h1);
    }
    CHECK(bus1.pending() == CanBus::RxCapacity && bus1.statistics().rxDropped == 2);
    CHECK(rx[0][0].empty());
    for (uint32_t i = 0; i < CanBus::RxCapacity; ++i) {
        CHECK(bus1.receive(frame) && frame.id == i);
    }
    CHECK(!bus1.receive(frame));
    for (uint32_t i = 0; i < 4; ++i) { inject(h1, i); }
    interrupt(h1);
    CHECK(bus1.pending() == 3 && rx[0][0].size() == 1); // Bounded IRQ workload.
    interrupt(h1);
    CHECK(bus1.pending() == 4);
    while (bus1.receive(frame)) {}

    inject(h1, 0x111);
    failRx = true;
    interrupt(h1);
    CHECK(bus1.pending() == 0 && rx[0][0].size() == 1);
    failRx = false;
    interrupt(h1);
    h1.ErrorCode = HAL_CAN_ERROR_BOF | HAL_CAN_ERROR_RX_FOV0;
    HAL_CAN_ErrorCallback(&h1);
    CHECK(bus1.statistics().lastHalError == h1.ErrorCode);
    CHECK(bus1.stop() == CanStatus::Ok && !bus1.isStarted() && bus1.pending() == 0);
    CHECK(testCan1.IER == 0 && bus2.isStarted() && testCan2.IER != 0);

    failFilter = true;
    CHECK(bus1.start() == CanStatus::HalError);
    failFilter = false;
    failStart = true;
    CHECK(bus1.start() == CanStatus::HalError);
    failStart = false;
    h1.State = HAL_CAN_STATE_READY; // Emulate MX_CAN1_Init after timeout.
    failNotify = true;
    CHECK(bus1.start() == CanStatus::HalError && !bus1.isStarted() && testCan1.IER == 0);
    failNotify = false;
    selected[0].matchFrameType = false;
    filters.clear();
    CHECK(bus1.start(selected, 1) == CanStatus::Ok);
    CHECK((filterMask(filters[0]) & CAN_RTR_REMOTE) == 0);
    failStop = true;
    CHECK(bus1.stop() == CanStatus::HalError && !bus1.isStarted() && testCan1.IER == 0);
    failStop = false;
    h1.State = HAL_CAN_STATE_READY;
    CHECK(duplicate.start() == CanStatus::Ok); // Ownership released after every failure.
    CHECK(duplicate.stop() == CanStatus::Ok);
    CHECK(bus2.stop() == CanStatus::Ok);
    CHECK(primask == 0);
    std::cout << "PASS: CAN filters, TX validation/busy, deferred RX, FIFO routing, "
                 "overflow/order, errors, lifecycle rollback and IRQ mask restoration\n";
}
