#include "app_nj70.h"
#include "app_joint.h"
#include "app_link.h"
#include "com_crc.h"
#include <stdio.h>
#include <math.h>

/* =====================================================================
 *  采样方式：主动上传（2026-11-21）
 *
 *  原来是 Modbus 快捷读 01 06 一问一答，10 ms 一轮 = 100 Hz，
 *  Nyquist 50 Hz。cP 把抖动搬到 54~59 Hz 之后力通道直接失明：
 *  54.0 Hz 混叠成 46.0 Hz、59.4 Hz 混叠成 40.6 Hz，全落进 15 Hz 高通带里，
 *  所以"力看着干净"是假象，频率标签也是假的。
 *
 *  NJ 协议 V1.2 第 5 节有主动上传模式：
 *      TX: 01 10 01 9A 00 01 02 00 03 EB 6B   -> 传感器以 1000 Hz 自动上传
 *      TX: FF x16                              -> 停止上传（无回复）
 *
 *  注意手册有两套校验，本机是混血（2026-11-21 实测确认）：
 *      - 01 06 一问一答   -> 第 6 节 ADD8 版，回帧 7 字节  20 4E|float[4]|ADD8
 *      - 主动上传         -> 第 5 节 CRC16 版，回帧 8 字节  20 4E|float[4]|CRC16(lo,hi)
 *  两节的主站命令字节完全一样，只有从站回帧不同，所以只能靠实测帧长分辨。
 *  实测：4000 字节 / 499 帧 = 8.0 B/帧，尾 2 字节与 Modbus CRC16 逐帧吻合。
 *
 *  USART2 已是 1 Mbps（usart.c:huart2 1000000），1000 Hz x 8 B = 8000 B/s，占 8%。
 *  1000 Hz -> Nyquist 500 Hz，论文 Table 3/4 那条 15 Hz 高通判据终于可用。
 * ===================================================================== */

#define NJ70_UPLOAD_HZ      1000u   /* 主动上传频率；1 Mbps 下 4000 Hz 也够带宽 */
#define NJ70_FRAME_SIZE     8u      /* 20 4E + float(4) + CRC16(2，低字节先) */
#define NJ70_HDR0           0x20u   /* 主动上传帧头第 1 字节 */
#define NJ70_HDR1           0x4Eu   /* 主动上传帧头第 2 字节 */

/* 一阶低通系数要跟着采样率一起改，否则截止频率漂 10 倍。
 *      tau = -T / ln(1-a)，fc = 1 / (2*pi*tau)
 *      100 Hz  / a = 0.7000 ->  tau 8.30 ms, fc 19.2 Hz   <- 旧配置
 *     1000 Hz  / a = 0.1135 ->  tau 8.30 ms, fc 19.2 Hz   <- 现在
 * 力控仍然只看 19 Hz 以下，噪声底和原来一样；提速换来的是诊断看得见
 * 50~500 Hz，不是把噪声放进力环。延迟顺带从 8.3 ms 降到 0.83 ms。 */
#define NJ70_LPF_ALPHA      0.1135f

/* 传感器量程 ±25 N.m（2026-12-16 确认）。原来的 ±5.5 值域门和 1.5 N.m/帧
 * 跳变限幅都是按 "±5 量程" 人为加的，实测把手推的真实 5.93 N.m 当超量程丢掉、
 * 42 帧真实冲击被钳住，两个都删了。
 * 只留 NaN/Inf 一道：非法浮点进低通会把整条力信号染成 NaN。 */

uint8_t tx_buffer[MAX_TX_BUFFER_SIZE];
uint8_t rx_buffer[MAX_RX_BUFFER_SIZE];
_Bool   torque_first_flag = 0;      /* 1 = 已收到第一帧有效力矩 */
float   torque = 0.0f;                  /* 已一阶低通，力控吃这个 */
float   torque_raw = 0.0f;              /* 滤波前原始读数，只做诊断 */
float   torque_after_comp = 0.0f;
float   torque_raw_after_comp = 0.0f;   /* 滤波前的外力矩，只做诊断 */

extern DMA_HandleTypeDef hdma_usart2_rx;   /* CubeMX 只导出了 huart2，DMA 句柄这里自己 extern */

static uint16_t s_dma_rd = 0u;      /* 上次从 DMA 缓冲读到的位置（0..255） */

/* ---- 主动上传：DMA 循环 + 主循环搬字节，按帧头重同步解析 ----
 * 传感器 1 ms 推一帧、每帧占 70 us，帧间空隙 930 us。
 * DMA CIRCULAR 永不停：主循环每圈读 CNDTR 算增量搬进 s_ring；
 * 被 printf 卡住最多晚搬几十 ms，丢的帧由滑动重同步自己找回来。 */
#define NJ70_RING_BYTES     256u                     /* 32 帧 ≈ 32 ms 缓冲 */
#define NJ70_RING_MASK      (NJ70_RING_BYTES - 1u)   /* 256 是 2 的幂，用与代替取模 */

static uint8_t           s_ring[NJ70_RING_BYTES];
static volatile uint16_t s_ring_wr = 0u;   /* 只增，主循环搬字节时累加 */
static uint16_t          s_ring_rd = 0u;   /* 只增，主循环里累加 */
static uint32_t nj70_ring_ovf  = 0u;       /* 主循环落后一整圈，丢过几段 */
static uint32_t nj70_sync_skip = 0u;       /* 帧头对不上，滑过几个字节 */

/* ---- 通信健康计数（2026-11-19）----
 * 目的：定位"自由空间里位置偶发停顿/回弹"到底是不是 RS485 坏帧造成的。
 * 四个错误计数全为 0 而位置仍然抽动 -> 问题不在这一环，回头查 TPDO / 主循环时序。
 * 由 App_NJ70_ComReport() 在停机时打印。 */
uint32_t nj70_ok_cnt    = 0u;   /* 通过帧头 + CRC 的帧数 */
uint32_t nj70_crc_bad   = 0u;   /* CRC16 校验不过（帧头对不上的字节记在 nj70_sync_skip） */
uint32_t nj70_nan_cnt  = 0u;   /* 单帧读数 NaN/Inf：传感器吐了非法浮点 */
float    nj70_tq_pk     = 0.0f;  /* 单帧原始读数 |tau| */
uint32_t nj70_idle_evt  = 0u;    /* Size=0 的空 IDLE 事件，不算坏帧 */

/* ---- 把环形缓冲里的完整帧全部解出来 ----
 * 主动上传帧固定 8 字节：帧头 20 4E + 大端 float + CRC16。
 * 只校验帧头和 CRC16，外加非法浮点（NaN/Inf）跳过；不设量程、不设跳变门限。
 * 帧头 / CRC 失败都只滑 1 字节，丢过字节也能靠滑动窗口重新对齐。 */
static void NJ70_ParseRing(void)
{
	int32_t pos = 0;

	while ((uint16_t)(s_ring_wr - s_ring_rd) >= NJ70_FRAME_SIZE)
	{
		uint16_t b   = (uint16_t)(s_ring_rd & NJ70_RING_MASK);
		uint8_t  f[NJ70_FRAME_SIZE];
		uint16_t k;
		uint32_t org;
		float    tq;

		/* 帧头。对不上就滑 1 字节重同步 */
		if ((s_ring[b] != NJ70_HDR0) ||
		    (s_ring[(b + 1u) & NJ70_RING_MASK] != NJ70_HDR1))
		{
			nj70_sync_skip++;
			s_ring_rd++;
			continue;
		}

		/* 整帧先拷到局部数组：环形缓冲会绕回，不能直接传给 CRC 函数 */
		for (k = 0u; k < NJ70_FRAME_SIZE; k++)
		{
			f[k] = s_ring[(b + k) & NJ70_RING_MASK];
		}

		/* CRC16 Modbus：前 6 字节 -> 低字节在第 7、高字节在第 8 */
		{
			uint16_t crc = Com_Crc16Modbus(f, 6u);

			if ((f[6] != (uint8_t)(crc & 0xFFu)) ||
			    (f[7] != (uint8_t)(crc >> 8)))
			{
				nj70_crc_bad++;
				s_ring_rd++;          /* 只滑 1 字节，不整帧丢 */
				continue;
			}
		}

		/* 力矩是 float 大端，落在第 3~6 字节 */
		org = ((uint32_t)f[2] << 24) | ((uint32_t)f[3] << 16) |
		      ((uint32_t)f[4] << 8)  | ((uint32_t)f[5]);
		tq = *(float *)&org;

		s_ring_rd += NJ70_FRAME_SIZE;
		nj70_ok_cnt++;

		/* NaN / Inf 跳过；量程和单帧跳变都不拦，真实读数原样进环。 */
		if (!(tq > -1.0e6f) || !(tq < 1.0e6f))
		{
			nj70_nan_cnt++;
			if (nj70_tq_pk < 1.0e6f) { nj70_tq_pk = 1.0e6f; }   /* 1e6 = 出现过非法浮点的记号 */
			continue;
		}
		{
			float ta = (tq < 0.0f) ? -tq : tq;
			if (ta > nj70_tq_pk) nj70_tq_pk = ta;
		}

		if (torque_first_flag == 1)
		{
			torque_raw = tq;
			torque     = Com_LowPass_Filter(NJ70_LPF_ALPHA, tq, torque);
		}
		else
		{
			torque     = tq;    /* 首帧直接覆盖，不跟 0 混 */
			torque_raw = tq;
			torque_first_flag = 1;
		}

		/* 扣重力矩，只作诊断：控制环里位置冻结后 s_pos_cache 不再更新，
		 * SFC 的力输入在 app_joint.c 用 torque_raw 减 500 Hz 现算的重力矩。 */
		if (Dev_Joint_ReadPos(&pos))
		{
			float grav = App_Joint_GetGravityTorque(pos);

			torque_after_comp     = torque     - grav;
			torque_raw_after_comp = torque_raw - grav;
		}
	}
}

/* 等第一帧有效力矩。
 * 主动上传是"发完启动命令就开始推"，传感器从收到命令到吐出第一帧有几十 ms
 * 的延迟。以前一问一答是阻塞等回帧，回来时 tau 已经有值；改成主动上传后
 * 若力控启动状态机在 20 ms 就检查 torque_first_flag，会稳稳地输掉这场竞争。
 * 这个函数把等待集中到一处，调用方不用自己数超时。
 * 返回 1 = 就绪，0 = 超时。 */
uint8_t App_NJ70_WaitReady(uint32_t timeout_ms)
{
	uint32_t t0 = HAL_GetTick();

	if (torque_first_flag != 0u) return 1u;

	while ((HAL_GetTick() - t0) < timeout_ms)
	{
		App_NJ70_Task();          /* 主循环的搬字节 + 解帧，这里手动跑一遍 */
		if (torque_first_flag != 0u) return 1u;
	}
	return 0u;
}

void App_NJ70_Task(void)
{
	/* 直接读 DMA 的剩余计数算写入位置，不依赖 HAL 的 IDLE 状态机。
	 * CIRCULAR 模式下 DMA 永不停止，主循环慢了最多晚一点搬，不存在
	 * "重启接收失败就永久停收"这种死锁。1 Mbps 下 256 字节缓冲
	 * 绕一圈 256 ms，主循环不可能落后那么久。 */
	uint16_t ndtr = (uint16_t)hdma_usart2_rx.Instance->CNDTR;
	uint16_t wr   = (uint16_t)((sizeof(rx_buffer) - ndtr) & (sizeof(rx_buffer) - 1u));

	/* wr 取模后落在 0..255。CNDTR 归零那一拍 wr_raw = 256 -> 0，
	 * 和 s_dma_rd = 255 不等，走下面的 else 分支搬最后 1 字节，正好接上。 */
	if (wr != s_dma_rd)
	{
		uint16_t n, i;

		if (wr > s_dma_rd) { n = (uint16_t)(wr - s_dma_rd); }
		else               { n = (uint16_t)(sizeof(rx_buffer) - s_dma_rd + wr); }

		for (i = 0u; i < n; i++)
		{
			s_ring[s_ring_wr & NJ70_RING_MASK] =
			    rx_buffer[(uint16_t)((s_dma_rd + i) & (sizeof(rx_buffer) - 1u))];
			s_ring_wr++;
		}

		s_dma_rd = wr;
	}

	/* 环形溢出：主循环落后一整圈，丢最旧的 */
	if ((uint16_t)(s_ring_wr - s_ring_rd) > NJ70_RING_BYTES)
	{
		nj70_ring_ovf++;
		s_ring_rd = (uint16_t)(s_ring_wr - NJ70_RING_BYTES);
	}

	NJ70_ParseRing();
}

/* CIRCULAR 模式下 DMA 每绕一圈（256 字节 = 256 ms）回调一次。
 * 数据由 App_NJ70_Task 读 CNDTR 搬，这里只记圈数，方便确认 DMA 在跑。 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
	(void)Size;

	if (huart->Instance == USART2)
	{
		nj70_idle_evt++;
	}
	else if (huart->Instance == USART1)
	{
		App_Link_RxEvent(huart, Size);   /* 上位机 START/STOP 行 */
	}
}

/* =====================================================================
 *  通信健康报告：停机调一次
 *  判读：坏帧率 0 而位置仍抽动 -> 不是 RS485 的锅，去查 TPDO / 主循环时序
 * ===================================================================== */
void App_NJ70_ComReport(void)
{
	uint32_t bad     = nj70_crc_bad;
	uint32_t tot     = nj70_ok_cnt + bad;
	uint32_t idle    = nj70_idle_evt;

	printf("[NJ70] 通信检查 总帧 %lu / 有效 %lu / 坏帧 %lu\r\n",
	       (unsigned long)tot, (unsigned long)nj70_ok_cnt, (unsigned long)bad);
	printf("[NJ70]   校验错 %lu   DMA 绕圈 %lu\r\n",
	       (unsigned long)bad, (unsigned long)idle);
	printf("[NJ70]   单帧读数峰值 |tau| = %.3f N.m（传感器量程 ±25，不做值域/跳变限幅）\r\n",
	       (double)nj70_tq_pk);
	printf("[NJ70]   NaN/Inf %lu 帧（跳过不进环；峰值里的 1e6 就是它）\r\n",
	       (unsigned long)nj70_nan_cnt);
	printf("[NJ70]   主动上传 %lu Hz：环形溢出 %lu 次，帧头重同步滑过 %lu 字节\r\n",
	       (unsigned long)NJ70_UPLOAD_HZ, (unsigned long)nj70_ring_ovf,
	       (unsigned long)nj70_sync_skip);
	printf("[NJ70]   判读：总帧数应 ≈ 1000×秒数；同步滑过只该在开机出现几十字节\r\n");

	if (tot == 0u)
	{
		printf("[NJ70]   一帧都没收到，RS485 没通\r\n");
	}
	else if (bad == 0u)
	{
		printf("[NJ70]   坏帧率 0.00%%  -> RS485 干净，位置抽动不在这一环\r\n");
	}
	else
	{
		printf("[NJ70]   坏帧率 %.2f%%  -> 有坏帧，力控抽动的嫌疑成立\r\n",
		       (double)(100.0f * (float)bad / (float)tot));
	}

	/* 打完清零：下次启动重新统计，避免像 s_pvfc_txok 那样跨轮累计 */
	nj70_ok_cnt    = 0u;
	nj70_crc_bad   = 0u;
	nj70_nan_cnt   = 0u;
	nj70_tq_pk     = 0.0f;
	nj70_idle_evt  = 0u;
	nj70_ring_ovf  = 0u;
	nj70_sync_skip = 0u;

}

