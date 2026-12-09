#ifndef USER_MATH_H
#define USER_MATH_H


/************数学计算宏定义**********/
#ifndef PI
#define PI 3.14159265358979323846f
#endif
#define SQRT3 1.73205080756887729353f
#define INV_SQRT3 (1.0f / SQRT3) // 固定倒数在编译期计算，高频路径使用乘法
#define rad2rpm (60.0f / (2.0f * PI)) // rad/s 转 RPM
#define deg2rad(a) ((a) * (PI / 180.0f))
#define rad2deg(a) ((a) * (180.0f / PI))

#define USER_SIN_TABLE_SIZE 2048U // 11 位整周期正弦表，不插值



#ifdef __cplusplus
extern "C" {
#endif

float loop_fp32_constrain(float Input, float minValue, float maxValue);
float user_val_limit(float val, float min, float max);

// 与原 SMO 工程相同：截断为整数后按 2048 回绕。推荐先将 angle 回绕到 [0,2π)。
// angle 单位 rad，须有限且缩放后可由 int 表示；负角度采用向零截断，并非向下取整。
int rad_to_index(float angle);
// 索引转弧度，正常输入 0～2047；不额外回绕。
float index_to_rad(int index);
// 索引输入，不是弧度；返回无量纲 sin/cos，内部回绕保证访问表内。
float sin_table(int index);
float cos_table(int index);

#ifdef __cplusplus
}
#endif

#endif 
