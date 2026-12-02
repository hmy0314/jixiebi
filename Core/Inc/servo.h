#ifndef SERVO_H
#define SERVO_H

#include <stdint.h>
#include <stdbool.h>

/*1 tick = 1μs，ARR=20000 → 50Hz */
#define SERVO_TIMER_TICK_US     1u
#define SERVO_MIN_PULSE         500u
#define SERVO_MAX_PULSE         2500u
#define SERVO_MIN_PULSE_TICK    (SERVO_MIN_PULSE / SERVO_TIMER_TICK_US)
#define SERVO_MAX_PULSE_TICK    (SERVO_MAX_PULSE / SERVO_TIMER_TICK_US)

typedef enum {
    PART_BASE = 1,
    PART_SHOULDER,
    PART_ELBOW,
    PART_GRIPPER,
} Part_t;

void     Servo_Init(void);
void     Servo_SetAngle(Part_t part, float angle);
void     Servo_SetAngle_deg(int idx0, int16_t angle_deg);
void     Servo_DisableAll(void);
void     Servo_EnableAll(void);
uint16_t Servo_AngleToPulse(float angle_deg);

#endif