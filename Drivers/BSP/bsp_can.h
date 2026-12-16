#ifndef __BSP_CAN_H
#define __BSP_CAN_H

#include "main.h"

void Bsp_Can_Init(void);

/* 返回：0 成功 / 4 无空邮箱（立即放弃，不等待） / 其他 HAL_CAN_AddTxMessage 错误码 */
uint8_t Bsp_Can_SendData(uint32_t type, uint32_t ID, uint8_t *msgData, uint8_t num);

#endif
