#ifndef __APP_NJ70_H
#define __APP_NJ70_H

#include "main.h"
#include "dev_nj70.h"
#include "com_filter.h"

#define MAX_TX_BUFFER_SIZE  50
#define MAX_RX_BUFFER_SIZE  256    /* 主动上传：DMA 目标缓冲，够 36 帧 */

extern uint8_t tx_buffer[MAX_TX_BUFFER_SIZE];
extern uint8_t rx_buffer[MAX_RX_BUFFER_SIZE];
extern _Bool   torque_first_flag;
extern float   torque;                  /* 力矩 N.m，已一阶低通（力控吃这个） */
extern float   torque_raw;              /* 滤波前的力矩 N.m，只做诊断（2026-11-20） */
extern float   torque_after_comp;       /* 扣掉重力矩后的外力矩 N.m */
extern float   torque_raw_after_comp;   /* 滤波前的外力矩 N.m，只做诊断（2026-11-20） */

void App_NJ70_Task(void);
uint8_t App_NJ70_WaitReady(uint32_t timeout_ms);   /* 等第一帧有效力矩，1=就绪 */
void App_NJ70_ComReport(void);   /* RS485 通信健康度：帧长/帧头/校验/值域 坏帧率 */

/* =====================================================================
 *  NJ70 单独诊断模式（2026-11-21）
 *
 *  1 = 开机不进力控、不使能电机，只把 RS485 上的原始字节分阶段打出来。
 *      0.0 s  开循环 DMA 接收，什么都不发   -> 查"上电是否真静默"
 *      1.0 s  打印静默期字节数
 *      1.1 s  发 01 06 一问一答             -> 查波特率/接线/传感器在不在
 *      1.3 s  打印回帧 hex
 *      2.0 s  发 16x FF 停止主动上传
 *      2.5 s  打印停止后字节数
 *      3.0 s  发 01 10 01 9A..03.. 启动 1000 Hz
 *      3.5 s  打印启动回帧 hex
 *      4.0 s 起 每秒打印累计字节 / 20 4E 帧数 / 最近 64 字节 hex
 *
 *  0 = 正常（主动上传 1000 Hz + 力控）。
 *  排障用完必须改回 0。
 * ===================================================================== */
#ifndef APP_NJ70_PROBE
#define APP_NJ70_PROBE      0
#endif

#if (APP_NJ70_PROBE != 0u)
void App_NJ70_ProbeInit(void);
void App_NJ70_ProbeTask(void);
#endif

extern uint32_t nj70_ok_cnt;
extern uint32_t nj70_len_bad;
extern uint32_t nj70_hdr_bad;
extern uint32_t nj70_crc_bad;
extern uint32_t nj70_range_bad;
extern float    nj70_tq_pk;
extern uint32_t nj70_step_lim;   /* 单帧跳变被限幅次数（冲击/毛刺） */
extern uint32_t nj70_idle_evt;   /* Size=0 的空 IDLE 事件次数，不算坏帧 */

#endif
