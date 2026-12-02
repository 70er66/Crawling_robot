/**
 * @file APP_Math.cpp
 * @brief 通用数学函数实现，不依赖 HAL 和 FreeRTOS
 */

#include "APP_Math.h"
#include <cmath>
#include <limits>

namespace APP_Math
{
    float fmod(float x, float y)
    {
        if (std::isnan(x) || std::isnan(y) || std::isinf(x) || y == 0.0f)
            return std::numeric_limits<float>::quiet_NaN();

        // 使用标准库的 float 重载，避免通过整型商计算余数时溢出。
        return std::fmod(x, y);
    }

    float clamp(float value, float min_value, float max_value)
    {
        if (std::isnan(value) || std::isnan(min_value) || std::isnan(max_value))
            return std::numeric_limits<float>::quiet_NaN();

        if (min_value > max_value)
        {
            const float temp = min_value;
            min_value = max_value;
            max_value = temp;
        }

        if (value < min_value)
            return min_value;
        if (value > max_value)
            return max_value;

        return value;
    }

    float deadband(float value, float threshold)
    {
        if (std::isnan(value) || std::isnan(threshold))
            return std::numeric_limits<float>::quiet_NaN();

        return std::fabs(value) <= std::fabs(threshold) ? 0.0f : value;
    }

    float degToRad(float degree)
    {
        return degree * DEG_TO_RAD;
    }

    float radToDeg(float radian)
    {
        return radian * RAD_TO_DEG;
    }

    float wrapAngleDeg(float degree)
    {
        float result = APP_Math::fmod(degree, 360.0f);

        if (result < 0.0f)
            result += 360.0f;

        // 很小的负角度加上 360 后可能被 float 舍入为 360，修正区间上界。
        if (result >= 360.0f)
            result = 0.0f;

        // 角度归一化后统一返回正零；fmod() 本身仍保留带符号的零。
        return result == 0.0f ? 0.0f : result;
    }

    float wrapAngleRad(float radian)
    {
        float result = APP_Math::fmod(radian, TWO_PI);

        if (result >= PI)
            result -= TWO_PI;
        else if (result < -PI)
            result += TWO_PI;

        return result == 0.0f ? 0.0f : result;
    }
}
