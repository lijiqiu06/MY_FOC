#include "FOC.h"
#include "bsp_tim.h"
#include "bsp_adc.h"
#include "bsp_gpio.h"
#include "AS5047P.h"
#include "MOTORCONFIG.h"
#include "qmath.h"
#include "systick.h"

extern BSP_GPIO_HandleTypeDef hPA6;
BSP_ADC_CurrentRawTypeDef ADC_Raw_Current = {0, 0};

float vbus = MOTOR_VCC;
float ia, ib, ic; // 计算得到的电流值

Motor_t Motor;
float ZeroAngle = 0;
AngleUnwrap_t angle_M_Unwraped;

PID_t SpeedPID;
PID_t PositionPID;
PID_t Current_IQ_PID;
PID_t Current_ID_PID;

static float speed_set_ramp = 0.0f;
static float soft_start_iq_limit = SOFT_START_IQ_LIMIT_MIN;
static uint8_t soft_start_active = 1;

// 电流adc校准
static uint8_t current_offset_ready = 0;
static uint16_t current_offset_count = 0;
static uint32_t ia_offset_sum = 0;
static uint32_t ib_offset_sum = 0;
float ia_offset_raw = 2040.0f;
float ib_offset_raw = 2040.0f;

void FOC_Init(void)
{
    Motor.is_getzero = 0;
    /*
     * 必须在ADC外部触发打开之前设置初始CCR。
     * 因为停止状态下SetDuty3会产生软件更新事件。
     */
    BSP_TIM_PWM_SetDuty3(&htim0, 500U, 500U, 500U);
    BSP_TIM_PWM_Start(&htim0);

    Current_PID_Init();
    Speed_PID_Init();
    FOC_ControlReset();
}

void Zero_Angle_Get(void)
{
    float align_u = 0.0f;
    float angle;
    Motor.is_getzero = 0;
    // 直接强制拉到电角度0度位置
    // 给定适量的 D轴电压，不给 Q轴电压
    // SetSVPWM_FOC(0, GET_ZERO_UQ, 0);
    while (align_u < GET_ZERO_UQ)
    {
        RampF(GET_ZERO_UQ, &align_u, ZERO_ALIGN_RAMP_STEP);
        SetSVPWM_FOC(0.0f, align_u, 0.0f);
        delay_1ms(1);
    }
    // 等待电机完全停稳 (时间看电机惯量，通常500ms足够)
    delay_1ms(ZERO_ALIGN_HOLD_MS);

    // 读取此时的绝对机械角度
    angle = AS5047_GetAngleF(0);

    // 计算并记录零点偏置
    ZeroAngle = angle * MOTOR_POLE_PAIRS;
    AngleUnwrap_Init(&angle_M_Unwraped, angle, _2PI);

    while (align_u > 0.0f)
    {
        RampF(0.0f, &align_u, ZERO_ALIGN_RELEASE_STEP);
        SetSVPWM_FOC(0.0f, align_u, 0.0f);
        delay_1ms(1);
    }
    // 关闭输出或恢复初始状态
    SetSVPWM_FOC(0, 0, 0);
    FOC_ControlReset();

    Motor.is_getzero = 1;
}

void Angle_Update(void)
{
    AngleUnwrap_Update(&angle_M_Unwraped, AS5047_GetAngleF(0));
}

void Speed_PID_Init(void)
{
    LPF_1stOrderIIR_Init(&Motor.SpeedLPF, SPEED_LOOP_UPDATE_TICK / 1000.f, 30.f); // 0.9

    PID_InitStruct_t PID_InitParam = {0};
    PID_InitParam.DeltaTime = SPEED_LOOP_UPDATE_TICK / 1000.f;

    PID_InitParam.kP = SPEED_PID_PARAM_KP;
    PID_InitParam.kI = SPEED_PID_PARAM_KI;
    PID_InitParam.kD = SPEED_PID_PARAM_KD;
    PID_InitParam.MaxError = SPEED_PID_PARAM_MaxError;
    PID_InitParam.MaxOutput = 12;
    PID_InitParam.I_Max = 8;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = SPEED_PID_PARAM_MaxError;
    PID_Init(&SpeedPID, &PID_InitParam);
}

void Current_PID_Init(void)
{
    PID_InitStruct_t PID_InitParam = {0};
    PID_InitParam.DeltaTime = 0.05 / 1000.f;
    PID_InitParam.kP = CURRENT_IQ_PID_PARAM_KP;
    PID_InitParam.kI = CURRENT_IQ_PID_PARAM_KI;
    PID_InitParam.kD = CURRENT_IQ_PID_PARAM_KD;
    PID_InitParam.MaxError = CURRENT_IQ_PID_PARAM_MaxError;
    PID_InitParam.MaxOutput = 12;
    PID_InitParam.I_Max = 8;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = CURRENT_IQ_PID_PARAM_MaxError;
    PID_Init(&Current_IQ_PID, &PID_InitParam);

    PID_InitParam.kP = CURRENT_ID_PID_PARAM_KP;
    PID_InitParam.kI = CURRENT_ID_PID_PARAM_KI;
    PID_InitParam.kD = CURRENT_ID_PID_PARAM_KD;
    PID_InitParam.MaxError = CURRENT_ID_PID_PARAM_MaxError;
    PID_InitParam.MaxOutput = 12;
    PID_InitParam.I_Max = 8;
    PID_InitParam.DeadBand = 0;
    PID_InitParam.IntegralBand = CURRENT_ID_PID_PARAM_MaxError;
    PID_Init(&Current_ID_PID, &PID_InitParam);
}

float FOC_SoftStartUpdate(float targetSpeed)
{
    RampF(targetSpeed, &speed_set_ramp, SPEED_SOFT_RAMP_STEP);
    RampF(SOFT_START_IQ_LIMIT_MAX, &soft_start_iq_limit, SOFT_START_IQ_LIMIT_STEP);

    if ((fabsf(targetSpeed - speed_set_ramp) <= SPEED_SOFT_RAMP_STEP) &&
        (fabsf(SOFT_START_IQ_LIMIT_MAX - soft_start_iq_limit) <= SOFT_START_IQ_LIMIT_STEP))
    {
        speed_set_ramp = targetSpeed;
        soft_start_iq_limit = SOFT_START_IQ_LIMIT_MAX;
        soft_start_active = 0;
    }
    else
    {
        soft_start_active = 1;
    }

    return speed_set_ramp;
}

uint8_t FOC_IsSoftStarting(void)
{
    return soft_start_active;
}

float FOC_LimitIqTarget(float iqTarget)
{
    float limit = FOC_IsSoftStarting() ? soft_start_iq_limit : CURRENT_IQ_PID_PARAM_MaxError;
    return ConstrainF(iqTarget, limit, -limit);
}

void FOC_ControlReset(void)
{
    PID_Clear(&SpeedPID);
    PID_Clear(&Current_IQ_PID);
    PID_Clear(&Current_ID_PID);

    Motor.Uq = 0.0f;
    Motor.Ud = 0.0f;
    Motor.speed = 0.0f;
    Motor.SpeedLPF.Output = 0.0f;
    Motor.angle_M = angle_M_Unwraped.Value;
    Motor.angle_E = Motor.angle_M * MOTOR_POLE_PAIRS;
    Motor.angle_rel_E = Motor.angle_E - ZeroAngle;
    Motor.angle_unwraped = angle_M_Unwraped.Unwraped;
    Motor.angle_unwraped_Pre = Motor.angle_unwraped;

    speed_set_ramp = 0.0f;
    soft_start_iq_limit = SOFT_START_IQ_LIMIT_MIN;
    soft_start_active = 1;
}

void SetSVPWM_FOC(float Uq, float Ud, float elecAngle)
{
    // 电角度归一化
    float angle_set = Angle_Normalize(elecAngle, "RAD");

    // 反Park变换

    float s, c;
    s = qsin_RAD(angle_set);
    c = qcos_RAD(angle_set);
    float Ualpha = Ud * c - Uq * s;
    float Ubeta = Ud * s + Uq * c;

    float Uref = sqrtf(Ualpha * Ualpha + Ubeta * Ubeta) / vbus; // 归一化电压值

    // 电压限幅到sqrt(3)/3
    Uref = ConstrainF(Uref, _SQRT3_DIV_3, -_SQRT3_DIV_3);

    // // 定子磁场必须始终领先 / 滞后转子磁场 90° 电角度。
    // if (Uq > 0)
    // {
    //     angle_set += _PI_DIV_2;
    // }
    // else
    // {
    //     angle_set -= _PI_DIV_2;
    // }
    // angle_set = Angle_Normalize(angle_set, "RAD");
    angle_set = qatan2_RAD(Ubeta, Ualpha);
    if (angle_set < 0.0f)
    {
        angle_set += _2PI;
    }

    // 选择扇区
    int sector = (int)(angle_set / _PI_DIV_3) + 1;
    float T0 = 0, T1 = 0, T2 = 0;
    float Ta = 0, Tb = 0, Tc = 0; // 三相占空比
    T1 = _SQRT3 * Uref * 1 * qsin_RAD(sector * _PI_DIV_3 - angle_set);
    T2 = _SQRT3 * Uref * 1 * qsin_RAD(angle_set - (sector - 1) * _PI_DIV_3);
    T0 = 1 - T1 - T2;
    switch (sector)
    {
    case 1:
        Ta = T0 * 0.5f;
        Tb = T1 + T0 * 0.5f;
        Tc = T1 + T2 + T0 * 0.5f;
        break;
    case 2:
        Ta = T2 + T0 * 0.5f;
        Tb = T0 * 0.5f;
        Tc = T1 + T2 + T0 * 0.5f;
        break;
    case 3:
        Ta = T1 + T2 + T0 * 0.5f;
        Tb = T0 * 0.5f;
        Tc = T1 + T0 * 0.5f;
        break;
    case 4:
        Ta = T1 + T2 + T0 * 0.5f;
        Tb = T2 + T0 * 0.5f;
        Tc = T0 * 0.5f;
        break;
    case 5:
        Ta = T1 + T0 * 0.5f;
        Tb = T1 + T2 + T0 * 0.5f;
        Tc = T0 * 0.5f;
        break;
    case 6:
        Ta = T0 * 0.5f;
        Tb = T1 + T2 + T0 * 0.5f;
        Tc = T2 + T0 * 0.5f;
        break;
    default:
        Ta = 0;
        Tb = 0;
        Tc = 0;
        break;
    }
    // 设置PWM占空比
    // U相对应channel 2
    // V相对应channel 1
    // W相对应channel 0
    BSP_TIM_PWM_SetDuty3(&htim0, (uint16_t)(Tc * 1000), (uint16_t)(Tb * 1000), (uint16_t)(Ta * 1000));
}

void BSP_ADC_CurrentConvCpltCallback(void)
{
    float iq_target;

    BSP_ADC_CurrentGetLatest(&ADC_Raw_Current);

    if(Motor.is_getzero == 0)// 还没有获取过零点,不进行控制
    {
        //下面进行过流保护
        
        return;
    }

    float va_raw = ADC_Raw_Current.IU;
    float vb_raw = ADC_Raw_Current.IV;

    if (current_offset_ready == 0)
    {
        ia_offset_sum += va_raw;
        ib_offset_sum += vb_raw;
        current_offset_count++;

        ia = 0.0f;
        ib = 0.0f;
        ic = 0.0f;
        SetSVPWM_FOC(0.0f, 0.0f, 0.0f);
        FOC_ControlReset();

        if (current_offset_count >= CURRENT_OFFSET_SAMPLE_COUNT)
        {
            ia_offset_raw = (float)ia_offset_sum / (float)current_offset_count;
            ib_offset_raw = (float)ib_offset_sum / (float)current_offset_count;
            current_offset_ready = 1;
            FOC_ControlReset();
        }
        return;
    }

    Angle_Update();
//    if (AS5047_AngleValid == 0U)
//    {
//        /* 等待有效角度，期间不给驱动电压；DMA会在后台继续刷新。 */
//        BSP_TIM_PWM_SetDuty3(&htim0, 500U, 500U, 500U);
//        return;
//    }
    Motor.angle_M = angle_M_Unwraped.Value;           // 机械角度
    Motor.angle_E = Motor.angle_M * MOTOR_POLE_PAIRS; // 电角度 = 机械角度 * 极对数
    Motor.angle_unwraped = angle_M_Unwraped.Unwraped; // 机械角度解卷绕后连续值
    Motor.angle_rel_E = Motor.angle_E - ZeroAngle;    // 相对电角度，减去零点偏移后的电角度

    // ina240a1
    ia = -(float)(va_raw - ia_offset_raw) * 0.0134310134f; // 3.3f / 4095.0f / 20.0f / 0.003f;
    ib = -(float)(vb_raw - ib_offset_raw) * 0.0134310134f; // 3.3f / 4095.0f / 20.0f / 0.003f;
    ic = -ia - ib;

    float I_alpha = ia;
    float I_beta = ia * _1_DIV_SQRT3 + ib * _2_DIV_SQRT3;

    float cos_temp = qcos_RAD(Motor.angle_rel_E);
    float sin_temp = qsin_RAD(Motor.angle_rel_E);
    float I_d = I_alpha * cos_temp + I_beta * sin_temp;
    float I_q = -I_alpha * sin_temp + I_beta * cos_temp;

    iq_target = FOC_LimitIqTarget(SpeedPID.Output);
    // iq_target = .3f;

    PID_Calc(&Current_IQ_PID, I_q, iq_target); // 速度环计算，目标速度为0，输出电压值
    PID_Calc(&Current_ID_PID, I_d, ID_SET);    // 速度环计算，目标速度为0，输出电压值
    Motor.Uq = Current_IQ_PID.Output;
    Motor.Ud = Current_ID_PID.Output;

#if CURRENT_UD_ENABLE
    SetSVPWM_FOC(Motor.Uq, Motor.Ud, Motor.angle_rel_E);
#else
    SetSVPWM_FOC(Motor.Uq, 0.0f, Motor.angle_rel_E);

#endif
    BSP_GPIO_TogglePin(&hPA6);
}
