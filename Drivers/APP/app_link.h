#ifndef __APP_LINK_H
#define __APP_LINK_H

#include "main.h"

/* USART1 上行链路（921600 8N1，DMA TX/RX）
 *   TX：printf -> fputc -> App_Link_TxPutc 入 2 KB 环形缓冲，DMA 发；
 *   RX：ReceiveToIdle_DMA 收行，START / STOP 命令；
 *   遥测：RUN 中 25 Hz 发 23 B 帧；停机后主循环异步补发尾段 24 B 帧。
 * 详细帧格式和约束见 app_link.c 顶部。 */

void App_Link_Init(void);        /* main 的 USER CODE 2 里调一次：清状态 + 启动 RX DMA */
void App_Link_Task(void);        /* 主循环每圈调：TX 泵 + 命令 + 在线帧 + 尾段泵 */
void App_Link_TxPutc(int ch);    /* fputc 重定向入口（主循环上下文；中断里禁止调） */
void App_Link_RxEvent(UART_HandleTypeDef *huart, uint16_t size);  /* USART1 RxEvent 回调转发 */

#endif
