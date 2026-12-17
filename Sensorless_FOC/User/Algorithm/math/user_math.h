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

// 循环限幅，保留上下端点；高频调用点可内联并优化固定边界。
//inline：允许在调用处直接展开计算  让函数被内联
//static	限制函数的链接范围，适合在头文件中定义
static inline float loop_fp32_constrain(float Input, float minValue, float maxValue)
{
    if (maxValue < minValue)
    {
        return Input;
    }

    if (Input > maxValue)
    {
        float len = maxValue - minValue;
        while (Input > maxValue)
        {
            Input -= len;
        }
    }
    else if (Input < minValue)
    {
        float len = maxValue - minValue;
        while (Input < minValue)
        {
            Input += len;
        }
    }
    return Input;
}
static inline float user_val_limit(float val, float min, float max)
{
    val = val < min ? min : val;
    val = val > max ? max : val;
    return val;
}

// 每次最多改变 max_step（非负），到达目标时直接返回目标，避免越过目标。
static inline float user_ramp(float current, float target, float max_step)
{
    return user_val_limit(target, current - max_step, current + max_step);
}

// 与原 SMO 工程相同：截断为整数后按 2048 回绕。推荐先将 angle 回绕到 [0,2π)。
// angle 单位 rad，须有限且缩放后可由 int 表示；负角度采用向零截断，并非向下取整。
static inline int rad_to_index(float angle)
{
    const float rad_to_index_scale = USER_SIN_TABLE_SIZE / (2.0f * PI);
    const int index = (int)(angle * rad_to_index_scale);
    return (int)((unsigned int)index & (USER_SIN_TABLE_SIZE - 1U));
}
// 索引转弧度，正常输入 0～2047；不额外回绕。
static inline float index_to_rad(int index)
{
    return index * ((2.0f * PI) / USER_SIN_TABLE_SIZE);
}
// 索引输入，不是弧度；返回无量纲 sin/cos，内部回绕保证访问表内。
extern const float g_sin_table[USER_SIN_TABLE_SIZE]; // 表只在 user_math.c 定义一份
static inline float sin_table(int index)
{
    return g_sin_table[(unsigned int)index & (USER_SIN_TABLE_SIZE - 1U)];
}
static inline float cos_table(int index)
{
    return g_sin_table[((unsigned int)index + USER_SIN_TABLE_SIZE / 4U) & (USER_SIN_TABLE_SIZE - 1U)];
}

#ifdef __cplusplus
}
#endif

#endif 
