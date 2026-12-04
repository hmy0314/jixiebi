#ifndef MOTION_APP_H
#define MOTION_APP_H

#include <stdint.h>

// 状态位定义
#define ST_BIT_AUTO             (1u << 0) //zidong  
#define ST_BIT_HOMING           (1u << 1)   //huiling
#define ST_BIT_FAULT            (1u << 2)   //guzhang
#define ST_BIT_MOVING           (1u << 3)   //yundong
#define ST_BIT_I2C_FAIL         (1u << 4)   
#define ST_BIT_CMD_TIMEOUT      (1u << 5)   

typedef struct {//关节状态
    int16_t  current_angle;          // 当前实际角度，0.1°
    int16_t  target_angle;          // 目标角度，0.1°
    int16_t  start;        // 运动起点
    int32_t  delta;        // 总行程
    uint32_t tick_total;   // 总步数
    uint32_t tick_cnt;     // 当前步数
} Joint_t;

typedef struct {//机械臂状态
    Joint_t  joint[4];         //关节
    uint8_t  mode;             // 0手动 1自动 2回零
    uint8_t  fault_latch;      // 故障锁存
    uint8_t  moving;           // 运动中标志
    uint32_t last_cmd_ms;      //上次时间
} Motion_t;

extern Motion_t g_motion;

// 运动接口
void Motion_Init(void);
void Motion_Task_200Hz(void);
void Motion_SetTarget(int16_t q1, int16_t q2, int16_t q3, int16_t q4, uint16_t dur, uint8_t prof);//duoji,shichang,yundongleixing
void Motion_SetMode(uint8_t m);
void Motion_EStop(void);
void Motion_ClearFault(void);
void Motion_NotifyCmdRx(void);//shuaxin lastcmdtime
void Motion_PackState(int16_t *q_current_angle, int16_t *q_target_angle, int16_t *pitch, uint8_t *status);//打包

// mpu传感器接口
void Sensor_Init(void);
void Sensor_Task_50Hz(void);//zhouqi duqu
int16_t Sensor_GetPitch_01deg(void);//jiesuan pitch 
void Sensor_SetTimeMs(uint32_t ms);//shijianchuo，用于计算角速度

// duoji
void Servo_SetAngle_01deg(int idx0, int16_t angle_01deg);
void Servo_DisableAll(void);
void Servo_EnableAll(void);
uint32_t Motion_GetMs(void);//to chaoshipanduan


#endif