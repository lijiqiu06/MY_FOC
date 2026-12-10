#include "Universal.h"





int Constrain(int val, int max, int min)
{
    return val > max ? max : val < min ? min
                                       : val;
}

float ConstrainF(float val, float max, float min)
{
    return val > max ? max : val < min ? min
                                       : val;
}

/// @brief 相位卷绕
/// @param val 角度值
/// @param max 一圈对应的值
/// @return 卷绕后的角度值 例:AngleWrap(361, 360)=>1
float AngleWrapF(float val, float max)
{
    return val > max ? fmodf(val, max) : (val < 0 ? fmodf(val, max) + max : val);
}

/// @brief 计算两角之间的角度差a-b 返回劣弧
/// @param a    被减数
/// @param b    减数
/// @param max  一圈对应的值
/// @return a-b 劣弧
float AngleDiffF(float a, float b, float max)
{
    float err = AngleWrapF(a, max) - AngleWrapF(b, max);
    float halfMax = max / 2;
    if (err > halfMax)
        err -= max;
    else if (err < -halfMax)
        err += max;
    return err;
}

/**
 * @brief  角度解卷绕结构体初始化函数
 * @param  angleUnwrap: 角度解卷绕结构体指针
 * @param  value: 初始角度值
 * @param  circle: 一圈的数值（如360° / 2π / 65535等）
 * @retval 无
 */
void AngleUnwrap_Init(AngleUnwrap_t *angleUnwrap, float value, float circle)
{
    // 当前原始角度值赋值
    angleUnwrap->Value = value;
    // 解卷绕后的连续角度 = 初始值
    angleUnwrap->Unwraped = value;
    // 上一次的原始角度 = 初始值
    angleUnwrap->PrevVal = value;
    // 配置一圈代表的数值（一圈大小）
    angleUnwrap->Circle = circle;
}

/**
 * @brief  角度解卷绕更新函数（解决0点跳变问题，输出连续递增/递减角度）
 * @param  angleUnwrap: 角度解卷绕结构体指针
 * @param  value: 本次输入的原始角度
 * @retval 解卷绕后的连续角度值
 */
float AngleUnwrap_Update(AngleUnwrap_t *angleUnwrap, float value)
{
    // 更新当前原始角度
    angleUnwrap->Value = value;

    // 计算本次角度与上一次角度的差值
    float DeltaAngle = angleUnwrap->Value - angleUnwrap->PrevVal;

    // 更新上一次角度值，为下一次计算做准备
    angleUnwrap->PrevVal = value;

    // ===================== 核心：解决0点跳变 =====================
    // 半圈数值（用于判断是否跨过0点产生大跳变）
    float HalfCircle = angleUnwrap->Circle *0.5f ;

    // 如果差值 > 半圈，说明从最大值跨回0点（正向过零）
    if (DeltaAngle > HalfCircle)
        DeltaAngle -= angleUnwrap->Circle; // 修正差值，消除跳变
    // 如果差值 < -半圈，说明从0点跨回最大值（反向过零）
    else if (DeltaAngle < -HalfCircle)
        DeltaAngle += angleUnwrap->Circle; // 修正差值，消除跳变

    // 用修正后的差值，累计得到连续的、无跳变的角度值
    angleUnwrap->Unwraped += DeltaAngle;

    // 返回解卷绕完成的连续角度
    return angleUnwrap->Unwraped;
}

/**
 * @brief  将角度严格限定在 [0, 360°]或 [0,2PI] 区间
 * @param  angle: 待限定的Yaw目标值/反馈值
 * @param  system: 所属单位制 "DEG" 或 "RAD"
 * @return 限定后的角度
 */
float Angle_Normalize(float angle, char *system)
{
    if (strcmp(system, "RAD") == 0)
    {
        // 第一步：先取模2π，将角度压缩到 [-2π, 2π] 区间
        angle = fmodf(angle, 2.0f * M_PI);

        // 第二步：转换到 [0, 2π] 区间
        if (angle < 0.0f)
        {
            angle += 2.0f * M_PI;
        }

        // // 第三步：最终转换到 [-π, π] 区间
        // if (angle > M_PI)
        // {
        //     angle -= 2.0f * M_PI;
        // }
        return angle;
    }
    else if (strcmp(system, "DEG") == 0)
    {
        // 第一步：先取模360，将角度压缩到 [-360°, 360°] 区间
        angle = fmodf(angle, 360.0f);

        // 第二步：转换到 [0°, 360°] 区间
        if (angle < 0.0f)
        {
            angle += 360.0f;
        }

        // // 第三步：最终转换到 [-180°, 180°] 区间
        // if (angle > 180.0f)
        // {
        //     angle -= 360.0f;
        // }
    }
    return angle;
}

// 快速平方根倒数
float my_invSqrt(float x)
{
    float halfx = 0.5f * x;
    float y = x;
    long i = *(long *)&y;
    i = 0x5f375a86 - (i >> 1);
    y = *(float *)&i;
    y = y * (1.5f - (halfx * y * y));
    return y;
}

float mymapf(float x, float in_min, float in_max, float out_min, float out_max)
{
    return (x - in_min) * (out_max - out_min) / (in_max - in_min) + out_min;
}

void Ramp(int16_t input, int16_t *rev, int16_t step)
{
    if (input - *rev > 0)
    {
        if (input - *rev > step)
            *rev += step;
        else
            *rev = input;
    }
    else if (input - *rev < 0)
    {
        if (*rev - input > step)
            *rev -= step;
        else
            *rev = input;
    }
}

void RampF(float input, float *rev, float step)
{
    if (input - *rev > 0)
    {
        if (input - *rev > step)
            *rev += step;
        else
            *rev = input;
    }
    else if (input - *rev < 0)
    {
        if (*rev - input > step)
            *rev -= step;
        else
            *rev = input;
    }
}