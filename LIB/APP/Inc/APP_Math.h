/**
 * @file APP_Math.h
 * @author 70er66
 * @brief 通用数学函数，提供浮点取余、限幅、死区和角度换算
 * @version 1.0
 */

#ifndef APP_MATH_H
#define APP_MATH_H

#pragma once

#ifdef __cplusplus

namespace APP_Math
{
    constexpr float PI = 3.14159265358979323846f;
    constexpr float TWO_PI = 2.0f * PI;
    constexpr float DEG_TO_RAD = PI / 180.0f;
    constexpr float RAD_TO_DEG = 180.0f / PI;

    /**
     * @brief 浮点取余，结果与被除数 x 同号
     * @param x 被除数
     * @param y 除数，可以为正数或负数
     * @return 有效输入下，余数的绝对值小于除数的绝对值
     * @note fmod(-370.0f, 360.0f) 返回 -10.0f。
     *       除数为零、被除数为无穷大或任一参数为 NaN 时返回 NaN；
     *       有限数对无穷大取余时返回被除数；零结果保留被除数的符号。
     *       需要把角度转换到非负范围时，请使用 wrapAngleDeg()。
     */
    float fmod(float x, float y);

    /**
     * @brief 将 value 限制在闭区间 [min_value, max_value] 内
     * @note 上下限传反时自动交换；任一参数为 NaN 时返回 NaN。
     */
    float clamp(float value, float min_value, float max_value);

    /**
     * @brief 死区处理，绝对值不大于 threshold 时输出零，否则返回原值
     * @note threshold 按绝对值处理；任一参数为 NaN 时返回 NaN。
     */
    float deadband(float value, float threshold);

    /**
     * @brief 角度制转换为弧度制
     * @param degree 角度，单位为度
     * @return 弧度，单位为 rad
     */
    float degToRad(float degree);

    /**
     * @brief 弧度制转换为角度制
     * @param radian 弧度，单位为 rad
     * @return 角度，单位为度
     */
    float radToDeg(float radian);

    /**
     * @brief 将角度归一化到 [0, 360) 度
     * @note wrapAngleDeg(-10.0f) 返回 350.0f。
     *       输入为无穷大或 NaN 时返回 NaN。
     */
    float wrapAngleDeg(float degree);

    /**
     * @brief 将弧度归一化到 [-PI, PI)
     * @note 正 PI 归一化为负 PI；输入为无穷大或 NaN 时返回 NaN。
     */
    float wrapAngleRad(float radian);
}

#endif // __cplusplus

#endif // APP_MATH_H
