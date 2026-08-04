#include "pwm.h"

void servo_init()
{
    HAL_TIM_PWM_Start(&PWM1, servo_1);
    HAL_TIM_PWM_Start(&PWM1, servo_2);
    HAL_TIM_PWM_Start(&PWM1, servo_3);
    HAL_TIM_PWM_Start(&PWM2, servo_1);
    HAL_TIM_PWM_Start(&PWM2, servo_2);
    HAL_TIM_PWM_Start(&PWM2, servo_3);
}

void set_servo_angle(PWMX *PWM,servo_x servo,servo_type_t type,int angle)
{
    if(type == servo_180)
    {
        if(angle >= -90 && angle <= 90)
            __HAL_TIM_SET_COMPARE(PWM,servo,angle_to_ccr_180[angle+90]);
        else
            return;
    }else{
    
        if(angle >= -135 && angle <= 135)
            __HAL_TIM_SET_COMPARE(PWM,servo,angle_to_ccr_270[angle+135]);
        else
            return;
    }
}