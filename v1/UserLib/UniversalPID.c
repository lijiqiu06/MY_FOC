#include "UniversalPID.h"
#include "Universal.h"
#include <math.h>
/// @brief PID控制器结构体初始化
/// @param pid      要初始化的PID控制器
/// @param param    PID控制器参数
void PID_Init(PID_t *pid, PID_InitStruct_t *pidParam)
{
    pid->DeltaTime = pidParam->DeltaTime;
    pid->DifferentialFreqDiv = (pidParam->DifferentialFreqDiv == 0 || pidParam->DifferentialFreqDiv == NAN) ? 1 : pidParam->DifferentialFreqDiv;
    pid->DifferentialCounter = 0;

    pid->kP = pidParam->kP;
    pid->kI_mdt = pidParam->kI * pidParam->DeltaTime;
    pid->kD_ddt = pidParam->kD / (pid->DeltaTime * pid->DifferentialFreqDiv);

    pid->CircleResolution = pidParam->CircleResolution;

    pid->MaxError = pidParam->MaxError;
    pid->MaxOut = pidParam->MaxOutput;
    pid->I_Max = pidParam->I_Max;

    pid->DeadBand = pidParam->DeadBand;
    pid->IntegralBand = pidParam->IntegralBand;

    pid->P = 0;
    pid->I = 0;
    pid->D = 0;
    pid->Error[0] = 0;
    pid->Error[1] = 0;
    pid->Error[2] = 0; // 初始化上上次误差为0
    pid->Output = 0;
    pid->LastOutput = 0; // 初始化上一次输出为0（增量式PID专用）
}

/// @brief PID控制器更新计算
/// @param pid  PID控制器
/// @param real 被控量当前的真实值
/// @param set  目标值
void PID_Calc(PID_t *pid, float real, float set)
{
    pid->Error[0] = ConstrainF(set - real, pid->MaxError, -pid->MaxError);

    if (fabsf(pid->Error[0]) < pid->DeadBand)
    {
        pid->Error[1] = 0;
        pid->Output = 0;
        return;
    }

    if (pid->Error[0] > pid->DeadBand)
        pid->Error[0] -= pid->DeadBand;
    else if (pid->Error[0] < -pid->DeadBand)
        pid->Error[0] += pid->DeadBand;

    pid->P = pid->kP * pid->Error[0];
    if (fabsf(pid->Error[0]) <= pid->IntegralBand)
    {
        pid->I += pid->kI_mdt * pid->Error[0];
        pid->I = ConstrainF(pid->I, pid->I_Max, -pid->I_Max);
    }
    pid->DifferentialCounter += 1;
    if (pid->DifferentialCounter >= pid->DifferentialFreqDiv)
    {
        pid->D = pid->kD_ddt * (pid->Error[0] - pid->Error[1]);
        pid->Error[1] = pid->Error[0];
        pid->DifferentialCounter = 0;
    }

    pid->Output = pid->P + pid->I + pid->D;
    pid->Output = ConstrainF(pid->Output, pid->MaxOut, -pid->MaxOut);
}

/// @brief 增量式PID控制器更新计算
/// @param pid  PID控制器
/// @param real 被控量当前的真实值
/// @param set  目标值
void PID_Calc_Incremental(PID_t *pid, float real, float set)
{
    // 1. 计算当前误差，并做误差限幅（与位置式逻辑一致）
    pid->Error[0] = ConstrainF(set - real, pid->MaxError, -pid->MaxError);
    float current_error = pid->Error[0];

    // 2. 死区判断（与位置式逻辑一致，死区内直接输出0，重置误差）
    if (fabsf(current_error) < pid->DeadBand)
    {
        pid->Error[1] = 0.0f;
        pid->Error[2] = 0.0f;
        pid->Output = 0.0f;
        pid->LastOutput = 0.0f; // 重置上一次输出
        pid->P = 0.0f;
        pid->D = 0.0f;
        return;
    }

    // 3. 死区补偿（与位置式逻辑一致，消除死区对控制的影响）
    if (current_error > pid->DeadBand)
        current_error -= pid->DeadBand;
    else if (current_error < -pid->DeadBand)
        current_error += pid->DeadBand;
    // 更新补偿后的当前误差（覆盖Error[0]）
    pid->Error[0] = current_error;

    // 4. 增量式PID核心计算（无需积分累积，利用最近3次误差）
    // 4.1 比例项增量：Kp * [e(k) - e(k-1)]
    float delta_p = pid->kP * (pid->Error[0] - pid->Error[1]);

    // 4.2 积分项增量：Ki * e(k)（无累积，避免积分饱和，Ki为原始积分系数）
    // 注意：pid->kI_mdt 是位置式的（Ki*DeltaTime），这里要还原为原始Ki = kI_mdt / DeltaTime
    float kI_original = pid->kI_mdt / pid->DeltaTime;
    float delta_i = kI_original * pid->Error[0];

    // 4.3 微分项增量：Kd * [e(k) - 2e(k-1) + e(k-2)]（微分频率分频兼容）
    float delta_d = 0.0f;
    pid->DifferentialCounter += 1;
    if (pid->DifferentialCounter >= pid->DifferentialFreqDiv)
    {
        delta_d = pid->kD_ddt * pid->DeltaTime * (pid->Error[0] - 2 * pid->Error[1] + pid->Error[2]);
        // 微分分频计数器重置（与位置式逻辑一致）
        pid->DifferentialCounter = 0;
    }

    // 4.4 计算总控制增量（Delta_u）
    float delta_u = delta_p + delta_i + delta_d;

    // 5. 增量叠加：得到本次绝对输出量（本次输出 = 上一次输出 + 控制增量）
    pid->Output = pid->LastOutput + delta_u;

    // 6. 输出限幅（与位置式逻辑一致，防止执行器过载）
    pid->Output = ConstrainF(pid->Output, pid->MaxOut, -pid->MaxOut);

    // 7. 更新误差历史（准备下一次循环：误差向后移位）
    // 上上次误差 = 上一次误差
    pid->Error[2] = pid->Error[1];
    // 上一次误差 = 当前误差
    pid->Error[1] = pid->Error[0];

    // 8. 更新上一次输出（本次输出将作为下一次循环的"上一次输出"）
    pid->LastOutput = pid->Output;

    // 9. （可选）记录增量式PID的各项分量（方便调试）
    pid->P = delta_p;
    pid->I = delta_i;
    pid->D = delta_d;
}

/// @brief 角度量存在过零点问题时(存在卷绕时)使用优先转劣弧的PID控制器更新计算
/// @param pid  PID控制器
/// @param real 被控量当前的真实值
/// @param set  目标值
void PID_AngleCalc(PID_t *pid, float real, float set)
{
    // 过零点时优先转劣弧
    pid->Error[0] = ConstrainF(AngleDiffF(set, real, pid->CircleResolution), pid->MaxError, -pid->MaxError);

    if (fabsf(pid->Error[0]) < pid->DeadBand)
    {
        pid->Error[1] = 0;
        pid->Output = 0;
        return;
    }

    if (pid->Error[0] > pid->DeadBand)
        pid->Error[0] -= pid->DeadBand;
    else if (pid->Error[0] < -pid->DeadBand)
        pid->Error[0] += pid->DeadBand;

    pid->P = pid->kP * pid->Error[0];
    if (fabsf(pid->Error[0]) <= pid->IntegralBand)
    {
        pid->I += pid->kI_mdt * pid->Error[0];
        pid->I = ConstrainF(pid->I, pid->I_Max, -pid->I_Max);
    }
    pid->DifferentialCounter += 1;
    if (pid->DifferentialCounter >= pid->DifferentialFreqDiv)
    {
        pid->D = pid->kD_ddt * (pid->Error[0] - pid->Error[1]);
        pid->Error[1] = pid->Error[0];
        pid->DifferentialCounter = 0;
    }

    pid->Output = pid->P + pid->I + pid->D;
    pid->Output = ConstrainF(pid->Output, pid->MaxOut, -pid->MaxOut);
}

/// @brief 清除PID控制器运算过程中的时间相关参量
/// @param pid PID控制器结构体
void PID_Clear(PID_t *pid)
{
    pid->Error[0] = 0;
    pid->Error[1] = 0;
    pid->I = 0;
    pid->Output = 0;
}
