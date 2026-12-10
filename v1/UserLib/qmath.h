#include <math.h>
#define Q_STEP 0.1f
#define Q_PI 3.14159265358979323846f

#define STEP_ATAN 0.1f
#define TABLE_SIZE_ATAN 451
#define MAX_TAN 1.0f 

float normalize_angle_DEG(float angle_deg);
float normalize_rad(float rad);
float qsin_DEG(float angle_deg);
float qsin_RAD(float rad);
float qcos_DEG(float angle_deg);
float qcos_RAD(float rad);
float qtan_DEG(float angle_deg);
float qtan_RAD(float rad);
float qatan_DEG(float x);
float qatan_RAD(float x);
float qatan2_DEG(float y, float x);
float qatan2_RAD(float y, float x);
float rad_to_deg(float rad);
