#include "app_proto.h"
#include "motion_app.h"
#include "usb.h"
#include <stdint.h>
#include <string.h>

#define FRAME_HEAD      0xA5//头帧
#define MAX_PAYLOAD     32 //最大有效

static uint8_t rx_buffer[3 + MAX_PAYLOAD + 1]; 
static uint8_t rx_state = 0;                   
static uint8_t rx_idx = 0;                     
static uint8_t rx_len = 0;                     

// CRC8计算
static uint8_t calc_crc8(const uint8_t *data, uint32_t len) {
    uint8_t crc = 0x00;
    for (uint32_t i = 0; i < len; i++) {
        crc ^= data[i];
        for (int j = 0; j < 8; j++) {
            crc = (crc & 0x80) ? (uint8_t)((crc << 1) ^0x07):(uint8_t)(crc << 1);
        }
    }
    return crc;
}

// 基础发包（供内部调用）
static void SendFrame(uint8_t type, uint8_t *payload, uint8_t len) {
    uint8_t tx[3 + MAX_PAYLOAD + 1];
    tx[0] = FRAME_HEAD;
    tx[1] = type;//状态、版本，控制指令
    tx[2] = len;
    if (len > 0)
     memcpy(&tx[3], payload, len);
    tx[3 + len] = calc_crc8(tx, 3 + len);
    BSP_USB_Tx(tx, 3 + len + 1);
}

void Protocol_Init(void) {
    rx_state = 0;
}

// 逐字节解析
void Protocol_FeedByte(uint8_t b) {
    switch (rx_state) {
        case 0: // 找帧头
            if (b == FRAME_HEAD) {
                rx_buffer[0] = b;
                rx_state = 1;
            }
            break;
        case 1: // 收类型
            rx_buffer[1] = b;
            rx_state = 2;
            break;
        case 2: // 收长度
            rx_len = b;
            if (rx_len > MAX_PAYLOAD) rx_state = 0; // 长度错误重来
            else {
                rx_buffer[2] = b;
                rx_idx = 0;
                if (rx_len == 0) rx_state = 4;//没有载荷
                else rx_state = 3;//有载荷，读取长度
            }
            break;
        case 3: // 收载荷
            rx_buffer[3 + rx_idx] = b;
            rx_idx++;
            if (rx_idx >= rx_len) rx_state = 4;
            break;
        case 4: // 校验
            rx_buffer[3 + rx_len] = b;
            if (calc_crc8(rx_buffer, 3 + rx_len) == b) {
                // 校验通过
                if (rx_buffer[1] == 0x20 && rx_len == 11) {//角度设置
                    int16_t q1 = (int16_t)(rx_buffer[3] | (rx_buffer[4] << 8));
                    int16_t q2 = (int16_t)(rx_buffer[5] | (rx_buffer[6] << 8));
                    int16_t q3 = (int16_t)(rx_buffer[7] | (rx_buffer[8] << 8));
                    int16_t q4 = (int16_t)(rx_buffer[9] | (rx_buffer[10] << 8));
                    uint16_t dur = (uint16_t)(rx_buffer[11] | (rx_buffer[12] << 8));
                    uint8_t prof = rx_buffer[13];
                    Motion_SetTarget(q1, q2, q3, q4, dur, prof);
                } 
                else if (rx_buffer[1] == 0x21 && rx_len == 1) {//设置模式
                    Motion_SetMode(rx_buffer[3]);
                }
                else if (rx_buffer[1] == 0x22 && rx_len == 1) {//急停
                    if (rx_buffer[3] == 1) Motion_EStop();
                }else if (rx_buffer[1] == 0x23 && rx_len == 1) {
                    // 收到心跳，原样发回给上位机
                    SendFrame(0x23, &rx_buffer[3], 1);
                }
                else if (rx_buffer[1] == 0x24 && rx_len == 2) {
                    // 收到版本查询，回复版本 1.0
                    Protocol_SendVersion();
                }
            }
            rx_state = 0; // 无论对错都重新找帧头
            break;
    }
}

void Protocol_SendVersion(void) {
    uint8_t ver[2] = {0x01, 0x00};
    SendFrame(0x24, ver, 2);
}

void Protocol_SendState(void) {
    int16_t q_act[4], q_tgt[4], pitch;
    uint8_t status;//状态
    Motion_PackState(q_act, q_tgt, &pitch, &status);

    uint8_t p[19];
    //实际角度
    for(int i=0; i<4; i++) {
        p[i*2]   = q_act[i] & 0xFF;
        p[i*2+1] = (q_act[i] >> 8) & 0xFF;
    }
    //目标角度
    for(int i=0; i<4; i++) {
        p[8+i*2]   = q_tgt[i] & 0xFF;
        p[8+i*2+1] = (q_tgt[i] >> 8) & 0xFF;
    }
    //俯仰角
    p[16] = pitch & 0xFF;
    p[17] = (pitch >> 8) & 0xFF;
    p[18] = status;
    //状态位
    SendFrame(0x10, p, 19);
}

void Protocol_Task_1ms(void) {
}