#ifndef USER_MATH_H
#define USER_MATH_H


/************数学计算宏定义**********/
#ifndef PI
#define PI 3.14159265358979
#endif
#define SQRT3 1.73205080756887729353
#define deg2rad(a) (PI * (a) / 180)
#define rad2deg(a) (180 * (a) / PI)

#define rad60 deg2rad(60)

float loop_fp32_constrain(float Input, float minValue, float maxValue);
float user_val_limit(float val, float min, float max);

#endif 