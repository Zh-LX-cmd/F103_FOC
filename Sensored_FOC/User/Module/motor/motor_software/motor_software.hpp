#ifndef MOTOR_SOFTWARE_HPP
#define MOTOR_SOFTWARE_HPP

#include "mt6701.hpp"


typedef struct duty
{
    float d_u;
    float d_v;
    float d_w;
} duty_t;


class Motor_c
{
    public:
        float angle = 0 ;       //±180度
        float speed = 0 ;       //速度RPM

        float filter_alpha = 0.5 ;  

        duty_t motor_duty = {0.0f, 0.0f, 0.0f}; //电机三相占空比
        MT6701_c* mt6701_ = nullptr;

        static Motor_c* GetInstance(); 
        void CalcSpeed();
        void Motor_Init();
        void Loop(float angle_deg);
    private:
        Motor_c();                 //私有化构造函数
        ~Motor_c();

        // 禁用拷贝构造和赋值运算符
        Motor_c(const Motor_c&) = delete;
        Motor_c& operator=(const Motor_c&) = delete;
};







#endif
