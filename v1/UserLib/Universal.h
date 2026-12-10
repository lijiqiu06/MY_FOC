#ifndef __UNIVERSAL_H
#define __UNIVERSAL_H

#include <math.h>
#include <stdint.h>
#include <string.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846f
#endif

#define DEG_TO_RAD(x) ((x) * M_PI / 180.0) // 角度转换为弧度
#define RAD_TO_DEG(x) ((x) * 180.0 / M_PI) // 弧度转换为角度




typedef enum
{
    CW=1,
    CCW=-1
} Direction;

typedef struct
{
    float Value;
    float Unwraped;
    float PrevVal;
    float Circle; // 转一圈对应的值
} AngleUnwrap_t;

int Constrain(int val, int max, int min);
float ConstrainF(float val, float max, float min);

float AngleDiffF(float a, float b, float max);

float AngleWrapF(float val, float max);

void AngleUnwrap_Init(AngleUnwrap_t *angleUnwrap, float value, float circle);

float AngleUnwrap_Update(AngleUnwrap_t *angleUnwrap, float value);

float Angle_Normalize(float angle, char *system);

float my_invSqrt(float x);

float mymapf(float x, float in_min, float in_max, float out_min, float out_max);

void Ramp(int16_t input, int16_t *rev, int16_t step);

void RampF(float input, float *rev, float step);
#endif
