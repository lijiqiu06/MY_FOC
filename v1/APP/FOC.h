#ifndef __FOC_H_
#define __FOC_H_


#include "Universal.h"
#include "UniversalPID.h"
#include "UniversalFilter.h"
typedef struct
{
    float Uq;                     // q轴电压
    float Ud;                     // d轴电压
    float angle_M;              // 机械角度rad
    float angle_E;              // 电角度rad
    float angle_rel_E;          // 相对电角度，减去零点偏移后的电角度rad
    float angle_unwraped_Pre;   // 上一次机械角度解卷绕后连续值rad
    float angle_unwraped;       // 机械角度解卷绕后连续值rad
    float speed;                // 速度rad/s
    LPF_1stOrderIIR_t SpeedLPF; // 速度低通滤波器

    uint8_t is_getzero; // 是否获取过零点
} Motor_t;

extern float ZeroAngle;
extern AngleUnwrap_t angle_M_Unwraped;
extern Motor_t Motor;
extern float vbus;
extern float ia, ib, ic; // 计算得到的电流值

extern PID_t SpeedPID;
extern PID_t PositionPID;
extern PID_t Current_IQ_PID;
extern PID_t Current_ID_PID;
void FOC_Init(void);
void SetSVPWM_FOC(float Uq, float Ud, float elecAngle);
void Zero_Angle_Get(void);
void Angle_Update(void);
void Current_PID_Init(void);
void Speed_PID_Init(void);
float FOC_LimitIqTarget(float iqTarget);
void FOC_ControlReset(void);
float FOC_SoftStartUpdate(float targetSpeed);
#endif
