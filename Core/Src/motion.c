#include"motion.h"
#include "servo.h"
#include "stm32f1xx_hal_tim.h"

extern TIM_HandleTypeDef htim2;

Joint_t joint[4];

//初始化
void Motion_Init(){
    for(int i=0;i<4;i++){
        joint[i].current_angle=90.0f;
        joint[i].target_angle=90.0f;
        joint[i].step=0.0f;
        Servo_SetAngle((Part_t)(i+1),joint[i].current_angle);
    }
    HAL_TIM_Base_Start_IT(&htim2);//启动中断
}
//核心算法
void Motion_SetTargetPose(float base, float shoulder, float elbow, float gripper){
    float target[4]={base,shoulder,elbow,gripper};
    float max_diff=0.0f;//关节最大角度差
    for(int i=0;i<4;i++){
        //限位保护
        if(target[i]<0.0f)target[i]=0.0f;
        if(target[i]>180.0f)target[i]=180.0f;
        float diff=target[i]-joint[i].current_angle;
        if(diff<0)diff=-diff;
        if(diff>max_diff)max_diff=diff;
    }
    if(max_diff<0.01f)return;
    float total_tick=200.0f;//总耗时1s=200tick
    //关节步进量
    for(int i=0;i<4;i++){
        joint[i].target_angle=target[i];
        float diff=joint[i].target_angle-joint[i].current_angle;
        joint[i].step=diff/total_tick;
    }
}
//定时器中断
void Motion_Task_200Hz(){
    for(int i=0;i<4;i++){
        if(joint[i].current_angle!=joint[i].target_angle){
            if(joint[i].current_angle<joint[i].target_angle){
                joint[i].current_angle+=joint[i].step;
                if(joint[i].current_angle>joint[i].target_angle){
                   joint[i].current_angle=joint[i].target_angle; 
                }
            }else{
                joint[i].current_angle+=joint[i].step;
                if(joint[i].current_angle>joint[i].target_angle){
                   joint[i].current_angle=joint[i].target_angle; 
                }
            }
            Servo_SetAngle((Part_t)(i+1),joint[i].current_angle);
        }
    }
}


