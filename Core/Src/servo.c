#include "servo.h"
#include "stm32f1xx_hal.h"
#include <stdbool.h>

extern TIM_HandleTypeDef htim3;

static bool enabled[4] = { true, true, true, true };

void Servo_Init(void)//启动
{
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_1);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_2);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_3);
    HAL_TIM_PWM_Start(&htim3, TIM_CHANNEL_4);
    for (int i = 0; i < 4; i++) enabled[i] = true;
}

/* 角度转化 */
uint16_t Servo_AngleToPulse(float angle_deg)
{
    if (angle_deg < 0.0f)   angle_deg = 0.0f;
    if (angle_deg > 180.0f) angle_deg = 180.0f;

    float span = (float)(SERVO_MAX_PULSE - SERVO_MIN_PULSE);

    uint16_t pulse = SERVO_MIN_PULSE+ (uint16_t)((angle_deg / 180.0f) * span / SERVO_TIMER_TICK_US);

    if (pulse < SERVO_MIN_PULSE_TICK) pulse = SERVO_MIN_PULSE_TICK;
    if (pulse > SERVO_MAX_PULSE_TICK) pulse = SERVO_MAX_PULSE_TICK;

    return pulse;
}
//修改ccr
static void write_ccr(uint8_t idx, uint16_t pulse)
{
    uint32_t ch = (idx == 0) ? TIM_CHANNEL_1 :
                  (idx == 1) ? TIM_CHANNEL_2 :
                  (idx == 2) ? TIM_CHANNEL_3 : TIM_CHANNEL_4;
    __HAL_TIM_SET_COMPARE(&htim3, ch, pulse);
}
//舵机角度输入
void Servo_SetAngle(Part_t part, float angle)
{
    uint8_t idx = (uint8_t)(part - 1);
    if (idx >= 4||!enabled[idx]) return;
    write_ccr(idx, Servo_AngleToPulse(angle));
}

/*  0.1° 上位机数据接收 */
void Servo_SetAngle_deg(int idx0, int16_t angle_deg)
{
    if (idx0 < 0 || idx0 >= 4) return;
    if (idx0==3) {
        Servo_SetAngle((Part_t)(idx0 + 1), angle_deg / 30.0f);
}else if (idx0==2) {
        Servo_SetAngle((Part_t)(idx0 + 1), 180-angle_deg / 10.0f);
}
else{

    Servo_SetAngle((Part_t)(idx0 + 1), angle_deg / 10.0f);
}
}

void Servo_DisableAll(void)
{
    for (int i = 0; i < 4; i++) {
        enabled[i] = false;
        write_ccr((uint8_t)i, 0);
    }
}

void Servo_EnableAll(void)
{
    for (int i = 0; i < 4; i++) enabled[i] = true;
}