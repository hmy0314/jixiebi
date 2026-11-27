#include"servo.h"
#include "stm32f1xx_hal_tim.h"

extern TIM_HandleTypeDef htim3;

void Servo_Init(void) {
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
}

void Servo_SetAngle(Part_t part, float angle) {
    uint16_t pulse = SERVO_MIN_PULSE + (uint16_t)((angle / 180.0f) * (SERVO_MAX_PULSE - SERVO_MIN_PULSE));

    switch (part) {
        case PART_BASE:
            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_1, pulse); 
            break;
        case PART_SHOULDER:
            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_2, pulse); 
            break;
        case PART_ELBOW:
            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_3, pulse); 
            break;
        case PART_GRIPPER:
            __HAL_TIM_SET_COMPARE(&htim3, TIM_CHANNEL_4, pulse); 
            break;
        default:
            break;
    }
}
