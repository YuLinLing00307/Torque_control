#ifndef __APP_NJ70_H
#define __APP_NJ70_H

#include "main.h"
#include "dev_nj70.h"
#include "com_filter.h"

#define MAX_TX_BUFFER_SIZE  50
#define MAX_RX_BUFFER_SIZE  256    /* 主动上传：DMA 目标缓冲，够 32 帧 */

extern uint8_t tx_buffer[MAX_TX_BUFFER_SIZE];
extern uint8_t rx_buffer[MAX_RX_BUFFER_SIZE];
extern _Bool   torque_first_flag;
extern float   torque;                  /* 力矩 N.m，已一阶低通（力控吃这个） */
extern float   torque_raw;              /* 滤波前的力矩 N.m，只做诊断（2026-11-20） */
extern float   torque_after_comp;       /* 扣掉重力矩后的外力矩 N.m */
extern float   torque_raw_after_comp;   /* 滤波前的外力矩 N.m，只做诊断（2026-11-20） */

void App_NJ70_Task(void);
uint8_t App_NJ70_WaitReady(uint32_t timeout_ms);   /* 等第一帧有效力矩，1=就绪 */
void App_NJ70_ComReport(void);   /* RS485 通信健康度：CRC 坏帧率 / 帧头重同步 / 环形溢出 */

extern uint32_t nj70_ok_cnt;
extern uint32_t nj70_crc_bad;
extern float    nj70_tq_pk;
extern uint32_t nj70_idle_evt;   /* Size=0 的空 IDLE 事件次数，不算坏帧 */

#endif
