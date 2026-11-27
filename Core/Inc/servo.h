#ifndef SERVO_H
#define SERVO_H

#include"main.h"

#define SERVO_MIN_PULSE 500//0度
#define SERVO_MAX_PULSE 2500//180度

typedef enum {
    PART_BASE = 1,//底座
    PART_SHOULDER,//肩
    PART_ELBOW,//肘
    PART_GRIPPER//夹爪
}Part_t;

void Servo_Init(void);
void Servo_SetAngle(Part_t part,float angle);

#endif