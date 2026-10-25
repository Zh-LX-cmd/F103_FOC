#ifndef USER_MATH_H
#define USER_MATH_H


/************数学计算宏定义**********/
#ifndef PI
#define PI 3.14159265358979
#endif
#define SQRT3 1.73205080756887729353
#define rad2rpm 60.0f / (2.0f * PI)    //弧度每秒转RPM
#define deg2rad(a) (PI * (a) / 180)
#define rad2deg(a) (180 * (a) / PI)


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
