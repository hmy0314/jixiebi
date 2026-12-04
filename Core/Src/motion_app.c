#include "motion_app.h"
#include "servo.h"
#include "mpu6050.h"
#include "math.h"
#include <stdint.h>

Motion_t g_motion;

static uint32_t s_now_ms = 0;
static float s_pitch = 0.0f;
static uint8_t s_sensor_fault;

void Sensor_SetTimeMs(uint32_t ms) { //外部读取时间
    s_now_ms = ms;
 }
int16_t Sensor_GetPitch_01deg(void) { 
    return (int16_t)(s_pitch * 10.0f);//返回0.1度
 }

void Sensor_Init(void) {
    if (MPU6050_Init() != 0) {//失败
        s_sensor_fault = 1;
        g_motion.fault_latch = 1;
        return;
    }
    s_sensor_fault = 0;
}

void Sensor_Task_50Hz(void) {
    if (s_sensor_fault) return;
    if (MPU6050_Read() != 0) {
        s_sensor_fault = 1;
        g_motion.fault_latch = 1; // 读失败直接停机
        Servo_DisableAll();
        return;
    }
    // 简单倾角解算
    float ax = MPU6050_Data.Ax;
    float ay = MPU6050_Data.Ay;
    float az = MPU6050_Data.Az;
    s_pitch = atan2f(ay, sqrtf(ax*ax + az*az)) * 57.29578f;
}

//运动控制 
static uint8_t s_prof = 1; // 默认梯形

static int16_t clamp_q(int16_t v) {//fangchao
    if (v < 0) return 0;
    if (v > 1800) return 1800;
    return v;
}

void Motion_Init(void) {
    for (int i = 0; i < 4; i++) {
        g_motion.joint[i].current_angle = 900;
        g_motion.joint[i].target_angle = 900;
        Servo_SetAngle_deg(i, 900);
    }
    g_motion.mode = 0;
    g_motion.fault_latch = 0;
    g_motion.moving = 0;
    g_motion.last_cmd_ms = Motion_GetMs();
}

// 曲线公式
static float get_ratio(float t) {
    if (t >= 1.0f) return 1.0f;
    if (t <= 0.0f) return 0.0f;
    if (s_prof == 2) {
        return 0.5f * (1.0f - cosf(3.14159265f * t)); // S曲线
    } else if (s_prof == 1) {
        // 极简梯形（近似加速度段）
        if (t < 0.2f) return 2.5f * t * t;
        if (t > 0.8f) return 1.0f - 2.5f * (1.0f - t) * (1.0f - t);
        return 0.5f + (t - 0.2f) * 1.25f;
    }
    return t; // 默认线性
}

void Motion_SetTarget(int16_t q1, int16_t q2, int16_t q3, int16_t q4, uint16_t dur, uint8_t prof) {//设置目标角度
    if (g_motion.fault_latch) return;
    Motion_NotifyCmdRx();//接收指令，刷新时间
    
    
    int16_t qs[4] = {q1, q2, q3, q4};
    uint32_t max_ticks = 1;

    if (dur > 0 && dur < 5) dur = 5;//最小时长保护
    s_prof = prof;

    for (int i = 0; i < 4; i++) {
        int16_t qc = clamp_q(qs[i]);
        g_motion.joint[i].start = g_motion.joint[i].current_angle;
        g_motion.joint[i].target_angle = qc;
        g_motion.joint[i].delta = qc - g_motion.joint[i].current_angle;
        g_motion.joint[i].tick_cnt = 0;
        
        uint32_t need = (dur == 0) ? 1 : (dur / 5);
        if (need == 0) need = 1;
        g_motion.joint[i].tick_total = need;
        if (need > max_ticks) max_ticks = need;
    }

    // 同步所有轴的时间，保证同时到达
    for (int i = 0; i < 4; i++) {
        g_motion.joint[i].tick_total = max_ticks;
    }

    // 阶跃直接到位
    if (prof == 0) {
        for (int i = 0; i < 4; i++) {
            g_motion.joint[i].current_angle = g_motion.joint[i].target_angle;
            g_motion.joint[i].tick_total = 0;
            Servo_SetAngle_deg(i, g_motion.joint[i].current_angle);
        }
        g_motion.moving = 0;
    }
}

void Motion_SetMode(uint8_t m) {
    g_motion.mode = m;
    if (m == 2) { // 回零
        Motion_SetTarget(900, 900, 900, 900, 1500, 1);
    }
}

void Motion_EStop(void) {
    for (int i = 0; i < 4; i++) {
        g_motion.joint[i].target_angle = g_motion.joint[i].current_angle;
        g_motion.joint[i].delta = 0;
        g_motion.joint[i].tick_total = 0;
    }
    g_motion.fault_latch = 1;
    g_motion.moving = 0;
    Servo_DisableAll();
    
}

void Motion_ClearFault(void) {
    if (MPU6050_Init() != 0) {
        return;
    }
    g_motion.fault_latch = 0;
    s_sensor_fault = 0;
    g_motion.mode = 0;
    for (int i = 0; i < 4; i++) {
        g_motion.joint[i].target_angle = g_motion.joint[i].current_angle;
        g_motion.joint[i].delta = 0;
    }
    Servo_EnableAll();
}

void Motion_NotifyCmdRx(void) {
    g_motion.last_cmd_ms = Motion_GetMs();
}

void Motion_Task_200Hz(void) {
    if (g_motion.fault_latch) return;
    
    uint8_t moving = 0;
    for (int i = 0; i < 4; i++) {
        Joint_t *j = &g_motion.joint[i];
        if (j->tick_total > 0 && j->tick_cnt < j->tick_total) {
            j->tick_cnt++;
            float t = (float)j->tick_cnt / (float)j->tick_total;
            float r = get_ratio(t);//运动系数
            int16_t new_act = j->start + (int16_t)(j->delta * r);//算出目标角度
            
            if (j->tick_cnt >= j->tick_total) new_act = j->target_angle;//强制目标角度
            
            if (new_act != j->current_angle) {
                j->current_angle = new_act;//更新当前角度
                Servo_SetAngle_deg(i, j->current_angle);
            }
        }
        if (j->current_angle != j->target_angle) moving = 1;
    }
    g_motion.moving = moving;
}

void Motion_PackState(int16_t *q_current_angle, int16_t *q_target_angle, int16_t *pitch, uint8_t *status) {
    for (int i = 0; i < 4; i++) {
        q_current_angle[i] = g_motion.joint[i].current_angle;
        q_target_angle[i] = g_motion.joint[i].target_angle;
    }
    *pitch = Sensor_GetPitch_01deg();
    
    uint8_t s = 0;
    if (g_motion.mode == 1) s |= ST_BIT_AUTO;
    if (g_motion.mode == 2) s |= ST_BIT_HOMING;
    if (g_motion.fault_latch) s |= ST_BIT_FAULT;
    if (g_motion.moving) s |= ST_BIT_MOVING;
    *status = s;
}