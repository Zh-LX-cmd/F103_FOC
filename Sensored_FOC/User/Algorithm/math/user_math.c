/**
 * @file math.c
 * @brief 循环限幅
 * @note 该文件包含循环限幅函数，用于将输入值限制在指定的最小值和最大值之间。
 */
float loop_fp32_constrain(float Input, float minValue, float maxValue)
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

/**
 * @brief 限幅函数
 * @param val 输入值
 */
float user_val_limit(float val, float min, float max)
{
    (val) = (val) < (min) ? (min) : (val);
    (val) = (val) > (max) ? (max) : (val);
    return val;
}
