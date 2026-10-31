#ifndef USER_MATH_H
#define USER_MATH_H


/************数学计算宏定义**********/
#ifndef PI
#define PI 3.14159265358979323846f
#endif
#define SQRT3 1.73205080756887729353f
#define rad2rpm (60.0f / (2.0f * PI)) // rad/s 转 RPM
#define deg2rad(a) ((a) * (PI / 180.0f))
#define rad2deg(a) ((a) * (180.0f / PI))


#define rad60 deg2rad(60)

#ifdef __cplusplus
extern "C" {
#endif

float loop_fp32_constrain(float Input, float minValue, float maxValue);
float user_val_limit(float val, float min, float max);

#ifdef __cplusplus
}
#endif

#endif 
