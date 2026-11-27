#ifndef MOTION_H
#define MOTION_H

#include<stdint.h>
#include"servo.h"

typedef struct{
    float current_angle;//当前角度
    float target_angle;//目标角度
    float step;//步进角度
}Joint_t;

void Motion_Init(void);
void Motion_SetTargetPose(float base,float shoulder,float elbow,float gripper);
void Motion_Task_200Hz(void);

#endif