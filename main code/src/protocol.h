/*
 * protocol.h
 * 模块功能: PC姿态数据协议解析
 */

#ifndef PROTOCOL_H_
#define PROTOCOL_H_

#include "hal_data.h"

/* 函数声明 */
void protocol_init(void);
void protocol_process_byte(uint8_t byte);

#endif /* PROTOCOL_H_ */
