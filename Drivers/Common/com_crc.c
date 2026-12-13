#include "com_crc.h"

/* ADD8 校验：逐字节累加，取低 8 位 */
uint8_t Com_AddCheck(uint8_t *buf, uint16_t len)
{
	uint8_t  sum = 0;

	for (uint16_t i = 0; i < len; i++)
	{
		sum += buf[i];
	}
	return sum;
}

/* Modbus CRC16：初值 0xFFFF，多项式 0xA001（反向），不取反直接输出。
 * 发送时低字节在前，所以帧里 [6]=crc&0xFF、[7]=crc>>8。
 * 手册样例 20 4E 43 D5 00 00 -> 6B 09 已用本函数验过。 */
uint16_t Com_Crc16Modbus(const uint8_t *buf, uint16_t len)
{
	uint16_t crc = 0xFFFFu;

	for (uint16_t i = 0; i < len; i++)
	{
		crc ^= (uint16_t)buf[i];
		for (uint8_t k = 0; k < 8u; k++)
		{
			if (crc & 0x0001u) { crc = (uint16_t)((crc >> 1) ^ 0xA001u); }
			else               { crc = (uint16_t)(crc >> 1); }
		}
	}
	return crc;
}
