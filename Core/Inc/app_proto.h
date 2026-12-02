#ifndef APP_PROTO_H
#define APP_PROTO_H

#include <stdint.h>

void Protocol_Init(void);
void Protocol_Task_1ms(void);
void Protocol_SendState(void);//组帧发送
void Protocol_SendVersion(void);//发送版本号
void Protocol_FeedByte(uint8_t b);//解析帧

#endif