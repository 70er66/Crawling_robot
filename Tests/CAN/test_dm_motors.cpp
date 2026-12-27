#include "Motor_DM.h"
#include <cassert>
#include <cstdio>

// 无需 HAL。按控制任务 1 ms 刷新、发送任务 2 ms 打包的顺序运行。
int main()
{
    DM_Motor left(J4310_Type, 1, 1, nullptr), right(J4310_Type, 2, 2, nullptr);
    DM_Motor wheel_l(M3519_Type, 3, 3, nullptr), wheel_r(M3519_Type, 4, 4, nullptr);
    DM_Motor support(J4340_Type, 5, 5, nullptr);
    DM_Motor* motors[] = {&left, &right, &wheel_l, &wheel_r, &support};
    const uint32_t tx_id[] = {1, 2, 0x203, 0x204, 5};
    const auto update = [&]() {
        left.setMIT(10, 0, 1, 0, 0);
        right.setMIT(-10, 0, 1, 0, 0);
        wheel_l.setTargetRPM(4);
        wheel_r.setTargetRPM(-4);
        support.setMIT(30, 0, 1, 0, 0);
    };
    for (auto motor : motors)
        motor->motorEnable();
    update();
    update();
    CanFrame frame = {};
    for (unsigned i = 0; i < 5; ++i)
    {
        assert(motors[i]->packCommand(&frame, 1) == 1);
        assert(frame.ID == tx_id[i] && !frame.isextended && frame.DLC == 8);
        for (unsigned j = 0; j < 7; ++j)
            assert(frame.data[j] == 0xff);
        assert(frame.data[7] == 0xfc);
        assert(motors[i]->packCommand(&frame, 1) == 0); // 等待反馈
    }

    const auto dispatch = [&](const CanFrame& rx, uint32_t tick) {
        unsigned matches = 0;
        for (auto motor : motors)
            matches += motor->receiveFeedback(rx, tick);
        return matches;
    };
    // ID、数据低四位、帧类型、DLC 任一不符均不能刷新在线时间。
    assert(dispatch({0, false, 8, {0x12}}, 1) == 0);
    assert(dispatch({2, false, 8, {0x15}}, 1) == 0);
    assert(dispatch({2, true, 8, {0x12}}, 1) == 0);
    assert(dispatch({2, false, 7, {0x12}}, 1) == 0);
    assert(right.getFeedbackCount() == 0 && !right.hasRecentFeedback(1, 100));
    assert(dispatch({2, false, 8, {0x02, 0x12, 0x34}}, 2) == 1);
    assert(right.getCurrentPos() == 0x1234 && right.getErrorNum() == 0);
    assert(support.getFeedbackCount() == 0 && right.packCommand(&frame, 1) == 0);
    right.motorEnable();
    update();
    assert(right.packCommand(&frame, 1) == 1 && frame.ID == 2 && frame.data[7] == 0xfc);

    const uint8_t ids[] = {5, 2, 4, 1, 3};
    for (auto id : ids)
    {
        const uint8_t tag = static_cast<uint8_t>(0x10U | id);
        assert(dispatch({id, false, 8, {tag, 0, id}}, 10) == 1);
    }
    for (unsigned i = 0; i < 5; ++i)
    {
        assert(motors[i]->getCurrentPos() == i + 1 && motors[i]->getErrorNum() == 1);
        assert(motors[i]->getFeedbackCount() == (i == 1 ? 2U : 1U));
        assert(motors[i]->hasRecentFeedback(109, 100) && !motors[i]->hasRecentFeedback(110, 100));
        assert(motors[i]->packCommand(&frame, 1) == 1 && frame.ID == tx_id[i]);
        assert(frame.DLC == ((i == 2 || i == 3) ? 4 : 8));
        assert(frame.data[0] != 0xff || frame.data[1] != 0xff);
    }
    right.motorEnable();
    assert(dispatch({2, false, 8, {0x82}}, 12) == 1);
    assert(right.packCommand(&frame, 1) == 0 && support.packCommand(&frame, 1) == 1);
    assert(dispatch({5, false, 8, {0x15}}, 0xfffffff0U) == 1);
    assert(support.hasRecentFeedback(5, 100) && !support.hasRecentFeedback(85, 100));
    std::puts("PASS: 5 DM motors, pending enable, ID routing, control frames, faults and timeout");
}
