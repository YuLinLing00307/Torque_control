#include "dev_nj70.h"

extern DMA_HandleTypeDef hdma_usart2_rx;   /* CubeMX 只导出了 huart2 */

void Dev_NJ70_Init(uint8_t *rx_buf, uint16_t len)
{
	uint8_t tx[16];

	/* 顺序很关键：先把传感器打静默，再切主动上传，最后才开接收。
	 *
	 * 1) 发停止（16 x FF）。如果上次掉电前没停干净，传感器可能还在以
	 *    老频率推数据，不先静默一下，启动命令会排在数据流后面挤不进去。
	 * 2) 发启动 1000 Hz。这条命令的回帧（20 4E | 426.0 | crc）此刻还没开
	 *    接收，收不到，正好省得它被当成一帧 426 N.m 的力矩。
	 * 3) 最后开接收。这时候传感器已经在推了，从帧中间切入也无所谓，
	 *    帧头重同步会在几十帧内自己对齐。 */
	Dev_NJ70_UploadStop(tx);
	HAL_Delay(5u);

	Dev_NJ70_UploadStart(tx, 3u);      /* 3 = 1000 Hz */
	HAL_Delay(3u);

	/* DMA 改成循环模式。usart.c 里配的是 NORMAL（CubeMX 生成，不能改），
	 * 这里重新初始化一次。循环模式下 DMA 永不停止，主循环靠读 CNDTR
	 * 追进度，不需要"每次收完再重启接收"——那种写法只要 HAL 报一次
	 * BUSY 就永久停收了，1 kHz 连续流上赌不起。 */
	hdma_usart2_rx.Init.Mode = DMA_CIRCULAR;
	if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK)
	{
		Error_Handler();
	}

	HAL_UART_Receive_DMA(&huart2, rx_buf, len);
	__HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);   /* 不开半传输中断，反正轮询 */
}

void Dev_NJ70_Send_Quick_Cmd(uint8_t *tx_buffer)
{
	tx_buffer[0] = 0x01;    /* 节点号 */
	tx_buffer[1] = 0x06;    /* 功能码：快捷读传感器数据 */

	Bsp_rs485_tx(tx_buffer, 2);
}

/* =====================================================================
 *  主动上传开关（NJ 协议 V1.2 主动上传章节；本机回帧是第 5 节 CRC16 版）
 *  寄存器 0x019A 写 1 个字，值 = 频率档位：
 *      0x0000 = 100 Hz   0x0001 = 250 Hz   0x0002 = 500 Hz
 *      0x0003 = 1000 Hz  0x0004 = 2000 Hz  0x0005 = 4000 Hz
 *  传感器收到后回一帧 20 4E | float(频率) | CRC16（8 字节），然后开始自动上传。
 *
 *  停止命令是 16 个 0xFF，没有回复。手册特别提醒：
 *  主动上传占满总线时停止命令可能挤不进去，要发多次。
 * ===================================================================== */
void Dev_NJ70_UploadStart(uint8_t *tx_buffer, uint8_t hz_code)
{
	/* 01 10 01 9A 00 01 02 00 <code> <crc_lo> <crc_hi>
	 * CRC 是 Modbus CRC16，不是 Com_AddCheck 的 ADD8；
	 * 六档频率直接查表，和手册逐字节一致。 */
	static const uint8_t cmd[6][11] = {
		{0x01,0x10,0x01,0x9A,0x00,0x01,0x02,0x00,0x00,0xAB,0x6A},  /* 100 Hz */
		{0x01,0x10,0x01,0x9A,0x00,0x01,0x02,0x00,0x01,0x6A,0xAA},  /* 250 Hz */
		{0x01,0x10,0x01,0x9A,0x00,0x01,0x02,0x00,0x02,0x2A,0xAB},  /* 500 Hz */
		{0x01,0x10,0x01,0x9A,0x00,0x01,0x02,0x00,0x03,0xEB,0x6B},  /* 1000 Hz */
		{0x01,0x10,0x01,0x9A,0x00,0x01,0x02,0x00,0x04,0xAA,0xA9},  /* 2000 Hz */
		{0x01,0x10,0x01,0x9A,0x00,0x01,0x02,0x00,0x05,0x6B,0x69}   /* 4000 Hz */
	};
	uint8_t i;

	if (hz_code > 5u) hz_code = 3u;

	for (i = 0u; i < 11u; i++) tx_buffer[i] = cmd[hz_code][i];

	Bsp_rs485_tx(tx_buffer, 11u);
}

void Dev_NJ70_UploadStop(uint8_t *tx_buffer)
{
	uint8_t i;

	/* 连发 3 次，手册说一次可能挤不进主动上传的总线 */
	for (i = 0u; i < 16u; i++) tx_buffer[i] = 0xFFu;

	Bsp_rs485_tx(tx_buffer, 16u);
	HAL_Delay(2u);
	Bsp_rs485_tx(tx_buffer, 16u);
	HAL_Delay(2u);
	Bsp_rs485_tx(tx_buffer, 16u);
}
