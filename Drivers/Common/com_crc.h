#ifndef __COM_CRC_H
#define __COM_CRC_H

#include "main.h"
#include <stdint.h>

/* NJ70 力矩传感器一问一答（01 06）：7 字节帧，前 6 字节的 ADD8 和放在第 7 字节 */
uint8_t Com_AddCheck(uint8_t *buf, uint16_t len);

/* NJ70 主动上传：8 字节帧，前 6 字节的 Modbus CRC16 放在第 7、8 字节（低字节先）。
 * 手册第 5 节（CRC 版）和 7 节（ADD8 版）的主站命令字节完全相同，
 * 只有从站回帧不同。实测本机主动上传走的是 CRC16 版（2 N.m 量程的 NJ70），
 * 而 01 06 一问一答走的是 ADD8 版，两个要分开处理。 */
uint16_t Com_Crc16Modbus(const uint8_t *buf, uint16_t len);

#endif
