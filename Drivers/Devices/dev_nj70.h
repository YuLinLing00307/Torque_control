#ifndef __DEV_NJ70_H
#define __DEV_NJ70_H

#include "main.h"
#include "bsp_rs485.h"

/* 启动 IDLE + DMA 接收，缓冲区由调用者提供（APP 层持有） */
void Dev_NJ70_Init(uint8_t *rx_buf, uint16_t len);

/* 组快捷读指令（01 06）并发出去，一问一答 */
void Dev_NJ70_Send_Quick_Cmd(uint8_t *tx_buffer);

/* 主动上传：hz_code 0=100Hz 1=250Hz 2=500Hz 3=1000Hz 4=2000Hz 5=4000Hz */
void Dev_NJ70_UploadStart(uint8_t *tx_buffer, uint8_t hz_code);
void Dev_NJ70_UploadStop(uint8_t *tx_buffer);

#endif
