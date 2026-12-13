#include "app_nj70.h"
#include "app_joint.h"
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

/* 值域门 = 物理量程 +/-5 加 10%。原先写 20，等于放行 4 倍量程的读数：
 * 实测单帧 |tau| 到过 7.98 N.m，全部被放进了低通。 */
#define NJ70_TQ_ABS_MAX     5.5f

/* 单帧跳变上限 [N.m]。主动上传后是 1 ms 一帧，原来是 10 ms。
 * 门限仍取 1.5：挡的是 7~8 N.m 的撞块冲击和传感器毛刺，
 * 真实信号 1 ms 内变化在 1 N.m 量级，不会误钳。
 * 不钳就会让 500 Hz 纯积分器一拍退十几 counts，几拍就是 150~200 counts 的回弹。 */
#define NJ70_TQ_STEP_MAX    1.5f

/* ---- 诊断用的 15 Hz 高通系数（2026-11-21 随采样率重算）----
 * 论文 Mae & Kikuuwe 2024 的判据是力信号的 15 Hz 高通标准差。
 * 这一路绕过低通，直接对滤波前的读数做 15 Hz 高通，只统计、不参与控制。
 *
 * 采样率 1000 Hz：
 *     一阶高通 H(s) = s*tau/(1+s*tau)，tau = 1/(2*pi*15) = 10.61 ms
 *     后向差分离散 y[n] = tau*(y[n-1] + x[n] - x[n-1]) / (tau + T)
 *     a_hp = tau/(tau+T) = 0.010610/(0.010610+0.001) = 0.9139
 *
 * 现在覆盖 15~500 Hz 全带，Nyquist 500 Hz。
 * 旧配置 100 Hz 采样时只能看 15~50 Hz，89 Hz 抖振会折成 11 Hz 假频率。 */
#define NJ70_DIAG_HP_A      0.9139f

uint8_t tx_buffer[MAX_TX_BUFFER_SIZE];
uint8_t rx_buffer[MAX_RX_BUFFER_SIZE];
_Bool   torque_first_flag = 0;      /* 1 = 已收到第一帧有效力矩 */
float   torque = 0.0f;                  /* 已一阶低通，力控吃这个 */
float   torque_raw = 0.0f;              /* 滤波前（已过单帧跳变钳位），只做诊断 */
float   torque_after_comp = 0.0f;
float   torque_raw_after_comp = 0.0f;   /* 滤波前的外力矩，只做诊断 */

extern DMA_HandleTypeDef hdma_usart2_rx;   /* CubeMX 只导出了 huart2，DMA 句柄这里自己 extern */

static uint16_t s_dma_rd = 0u;      /* 上次从 DMA 缓冲读到的位置（0..255） */

/* ---- 主动上传：中断只管搬字节，主循环按帧头重同步解析 ----
 * 传感器 1 ms 推一帧、每帧占 70 us，帧间空隙 930 us。
 * 只要主循环能在这个空隙内重启接收就不丢字节；被 printf 卡住时丢几帧，
 * 由滑动重同步自己找回来，不需要知道丢在哪。 */
#define NJ70_RING_BYTES     256u                     /* 32 帧 ≈ 32 ms 缓冲 */
#define NJ70_RING_MASK      (NJ70_RING_BYTES - 1u)   /* 256 是 2 的幂，用与代替取模 */

static uint8_t           s_ring[NJ70_RING_BYTES];
static volatile uint16_t s_ring_wr = 0u;   /* 只增，中断里累加 */
static uint16_t          s_ring_rd = 0u;   /* 只增，主循环里累加 */
static uint32_t nj70_ring_ovf  = 0u;       /* 主循环落后一整圈，丢过几段 */
static uint32_t nj70_sync_skip = 0u;       /* 帧头对不上，滑过几个字节 */

/* ---- 通信健康计数（2026-11-19）----
 * 目的：定位"自由空间里位置偶发停顿/回弹"到底是不是 RS485 坏帧造成的。
 * 四个错误计数全为 0 而位置仍然抽动 -> 问题不在这一环，回头查 TPDO / 主循环时序。
 * 由 App_NJ70_ComReport() 在停机时打印。 */
uint32_t nj70_ok_cnt    = 0u;   /* 通过全部检查的帧数 */
uint32_t nj70_len_bad   = 0u;   /* 帧长 != 7：半帧 / 两帧拼接 / 噪声帧 */
uint32_t nj70_hdr_bad   = 0u;   /* 帧头不是 01 06 */
uint32_t nj70_crc_bad   = 0u;   /* 和校验不过 */
uint32_t nj70_range_bad = 0u;   /* 读数越界或 NaN */
uint32_t nj70_nan_cnt  = 0u;   /* 单帧读数 NaN：传感器吐了非法浮点 */
float    nj70_tq_pk     = 0.0f;  /* 单帧原始读数 |tau|，在值域判定之前记 */
uint32_t nj70_step_lim  = 0u;    /* 单帧跳变被限幅次数 */
uint32_t nj70_idle_evt  = 0u;    /* Size=0 的空 IDLE 事件，不算坏帧 */

/* ---- 滤波前力信号的 15 Hz 高通统计（2026-11-20）----
 * 见 NJ70_DIAG_HP_A 处注释。累加 y^2，报表时开方得 std。 */
static float    s_diag_hp_x1   = 0.0f;   /* 上一拍输入 */
static float    s_diag_hp_y1   = 0.0f;   /* 上一拍输出 */
static float    s_diag_hp_sum2 = 0.0f;   /* sum(y^2) */
static uint32_t s_diag_hp_n    = 0u;     /* 参与统计的拍数 */

/* ---- 把环形缓冲里的完整帧全部解出来 ----
 * 校验全部沿用原来的四道闸：帧头 / ADD8 / 值域 / 单帧跳变。
 * 区别是帧头从 01 06 换成 20 4E，长度固定 7，并且失败时只滑 1 字节，
 * 这样丢过字节也能靠滑动窗口重新对齐。 */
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

		/* 先记真实峰值，再判收不收。顺序不能反：门限 5.5 之后会挡住 7.98，
		 * 峰值记在门限后面就永远看不到真实冲击有多大了。
		 * 2026-11-21：原来这里把 ta 封在 NJ70_TQ_ABS_MAX*2 = 11.0，于是报表
		 * 永远打 "11.000" —— 那不是读数，是显示上限；真实冲击是 11 还是 1e5
		 * 看不出来，NaN 也和超量程混在一起。现在只防 Infinity 撑爆打印，
		 * NaN 单独计数。 */
		if (tq != tq)
		{
			nj70_nan_cnt++;
			if (nj70_tq_pk < 1.0e6f) { nj70_tq_pk = 1.0e6f; }   /* 1e6 = 出现过 NaN 的记号 */
		}
		else
		{
			float ta = (tq < 0.0f) ? -tq : tq;
			if (ta > 1.0e6f) ta = 1.0e6f;
			if (ta > nj70_tq_pk) nj70_tq_pk = ta;
		}

		/* 值域 / NaN */
		if (!(tq > -NJ70_TQ_ABS_MAX) || !(tq < NJ70_TQ_ABS_MAX))
		{
			nj70_range_bad++;
			continue;
		}

		if (torque_first_flag == 1)
		{
			/* 单帧跳变限幅。原来按 10 ms 一帧定的 1.5 N.m，
			 * 现在 1 ms 一帧仍然用 1.5：挡的是 8 N.m 级毛刺，
			 * 真实冲击 1 ms 内也就 1 N.m 量级，不会误钳。 */
			float d = tq - torque;

			if (d > NJ70_TQ_STEP_MAX)
			{
				tq = torque + NJ70_TQ_STEP_MAX;
				nj70_step_lim++;
			}
			if (d < -NJ70_TQ_STEP_MAX)
			{
				tq = torque - NJ70_TQ_STEP_MAX;
				nj70_step_lim++;
			}

			torque_raw = tq;    /* 钳位后、滤波前，诊断用 */
			torque     = Com_LowPass_Filter(NJ70_LPF_ALPHA, tq, torque);
		}
		else
		{
			torque     = tq;    /* 首帧直接覆盖，不跟 0 混 */
			torque_raw = tq;
			torque_first_flag = 1;
		}

		/* 扣重力矩 + 15 Hz 高通。每帧都要算：
		 * 高通系数是按 1000 Hz 推的，漏算几帧统计率就不对了。 */
		if (Dev_Joint_ReadPos(&pos))
		{
			float grav = App_Joint_GetGravityTorque(pos);
			float y;

			torque_after_comp     = torque     - grav;
			torque_raw_after_comp = torque_raw - grav;

			y = NJ70_DIAG_HP_A * (s_diag_hp_y1 + torque_raw_after_comp - s_diag_hp_x1);

			s_diag_hp_x1   = torque_raw_after_comp;
			s_diag_hp_y1   = y;
			s_diag_hp_sum2 += y * y;
			s_diag_hp_n++;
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
}

/* =====================================================================
 *  通信健康报告：停机调一次
 *  判读：坏帧率 0 而位置仍抽动 -> 不是 RS485 的锅，去查 TPDO / 主循环时序
 * ===================================================================== */
void App_NJ70_ComReport(void)
{
	uint32_t len_bad = nj70_len_bad;
	uint32_t crc_bad = nj70_crc_bad;
	uint32_t rng_bad = nj70_range_bad;
	uint32_t bad     = len_bad + crc_bad + rng_bad;
	uint32_t tot     = nj70_ok_cnt + bad;   /* hdr_bad 已并入 nj70_sync_skip */
	uint32_t idle    = nj70_idle_evt;

	printf("[NJ70] 通信检查 总帧 %lu / 有效 %lu / 坏帧 %lu\r\n",
	       (unsigned long)tot, (unsigned long)nj70_ok_cnt, (unsigned long)bad);
	printf("[NJ70]   帧长错 %lu   校验错 %lu   超量程 %lu   DMA 绕圈 %lu\r\n",
	       (unsigned long)len_bad,
	       (unsigned long)crc_bad, (unsigned long)rng_bad, (unsigned long)idle);
	printf("[NJ70]   单帧读数峰值 |tau| = %.3f N.m（量程 ±5，丢弃门 %.1f）\r\n",
	       (double)nj70_tq_pk, (double)NJ70_TQ_ABS_MAX);
	printf("[NJ70]   NaN %lu 帧（>0 = 传感器吐了非法浮点，不是超量程；峰值里的 1e6 就是它）\r\n",
	       (unsigned long)nj70_nan_cnt);
	printf("[NJ70]   单帧跳变限幅 %lu 次（门 %.1f N.m/帧，超出按门钳住不丢）\r\n",
	       (unsigned long)nj70_step_lim, (double)NJ70_TQ_STEP_MAX);
	printf("[NJ70]   主动上传 %lu Hz：环形溢出 %lu 次，帧头重同步滑过 %lu 字节\r\n",
	       (unsigned long)NJ70_UPLOAD_HZ, (unsigned long)nj70_ring_ovf,
	       (unsigned long)nj70_sync_skip);
	printf("[NJ70]   判读：总帧数应 ≈ 1000×秒数；同步滑过只该在开机出现几十字节\r\n");

	/* 滤波前力信号的 15 Hz 高通 std —— 直接对标论文 Table 3/4 的"力"那一项。
	 * 和 [CAP] 的 F_meas 行是同一个量的两个版本：
	 *   F_meas       = 滤波后（19 Hz 低通），力控真正吃的
	 *   这一行        = 滤波前（原始），论文判据要求的那一份 */
	if (s_diag_hp_n > 1u)
	{
		float var = s_diag_hp_sum2 / (float)s_diag_hp_n;

		printf("[NJ70] 滤波前力 15Hz 高通 std = %.4f N.m（样本 %lu，覆盖 15~500 Hz）\r\n",
		       (double)sqrtf(var), (unsigned long)s_diag_hp_n);
		printf("[NJ70]   论文同项 cN 7.21 / cP 0.81 N；上面 [CAP] 的 F_meas 是滤波后的，不能直接比\r\n");
	}
	else
	{
		printf("[NJ70] 滤波前力 15Hz 高通：样本不足，未统计\r\n");
	}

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
	nj70_len_bad   = 0u;
	nj70_hdr_bad   = 0u;
	nj70_crc_bad   = 0u;
	nj70_range_bad = 0u;
	nj70_nan_cnt   = 0u;
	nj70_tq_pk     = 0.0f;
	nj70_step_lim  = 0u;
	nj70_idle_evt  = 0u;
	nj70_ring_ovf  = 0u;
	nj70_sync_skip = 0u;

	s_diag_hp_x1   = 0.0f;
	s_diag_hp_y1   = 0.0f;
	s_diag_hp_sum2 = 0.0f;
	s_diag_hp_n    = 0u;
}


/* =====================================================================
 *  NJ70 单独诊断模式（APP_NJ70_PROBE = 1）
 *
 *  目的：主动上传改完之后一帧都收不到，先分清到底是
 *        (a) 一个字节都没来（DMA 没跑 / 接线 / 波特率）
 *        (b) 字节来了但帧头不对（协议不对）
 *        (c) 字节和帧头都对，是解析写错
 *  所以这里不解析、不滤波、不控制，只把原始字节原样打出来。
 *
 *  全程不需要按键，按时间自动跑完四个阶段。
 * ===================================================================== */
#if (APP_NJ70_PROBE != 0u)

#define PB_HIST_MAX     64u     /* 保留最近 64 字节，够 9 个完整帧 */
#define PB_DUMP_MAX     28u     /* 一次最多打 28 字节，115200 下约 8 ms */

static uint8_t  s_pb_hist[PB_HIST_MAX];
static uint16_t s_pb_hist_n  = 0u;
static uint16_t s_pb_dma_rd  = 0u;
static uint32_t s_pb_bytes   = 0u;   /* 本阶段收到多少字节 */
static uint32_t s_pb_frm     = 0u;   /* 本阶段见到多少个 20 4E */
static uint8_t  s_pb_prev    = 0u;   /* 上一个字节，用来找 20 4E */
static uint8_t  s_pb_stage   = 0u;
static uint8_t  s_pb_ok      = 0u;
static uint8_t  s_pb_hdr_ok  = 0u;   /* 本阶段是否收到过 01 06 回帧 */
static uint32_t s_pb_t0      = 0u;
static uint32_t s_pb_tlast   = 0u;

/* 从历史区里找第一个 20 4E，找不到就返回 0（从头打） */
static uint16_t PB_FindHdr(void)
{
	uint16_t i;

	for (i = 0u; (uint16_t)(i + 1u) < s_pb_hist_n; i++)
	{
		if ((s_pb_hist[i] == NJ70_HDR0) &&
		    (s_pb_hist[i + 1u] == NJ70_HDR1))
		{
			return i;
		}
	}
	return 0u;
}

/* 打 hex，前缀由调用者先打出去 */
static void PB_Dump(uint16_t from, uint16_t maxn)
{
	uint16_t i, n;

	if (s_pb_hist_n == 0u)
	{
		printf("（无）\r\n");
		return;
	}

	n = (uint16_t)(s_pb_hist_n - from);
	if (n > maxn) n = maxn;

	for (i = 0u; i < n; i++)
	{
		printf(" %02X", (unsigned)s_pb_hist[from + i]);
	}
	printf("\r\n");
}

static void PB_ResetStage(void)
{
	s_pb_bytes  = 0u;
	s_pb_frm    = 0u;
	s_pb_hist_n = 0u;
	s_pb_prev   = 0u;
	s_pb_hdr_ok = 0u;
}

void App_NJ70_ProbeInit(void)
{
	s_pb_hist_n = 0u;
	s_pb_dma_rd = 0u;
	s_pb_bytes  = 0u;
	s_pb_frm    = 0u;
	s_pb_prev   = 0u;
	s_pb_stage  = 0u;
	s_pb_ok     = 0u;
	s_pb_tlast  = 0u;

	printf("\r\n[PB] ============================================\r\n");
	printf("[PB] NJ70 单独诊断：不进力控、不使能电机\r\n");
	printf("[PB] ============================================\r\n");

	hdma_usart2_rx.Init.Mode = DMA_CIRCULAR;
	if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK)
	{
		printf("[PB] [FAIL] HAL_DMA_Init 返回错误，DMA 没配起来\r\n");
		return;
	}
	if (HAL_UART_Receive_DMA(&huart2, rx_buffer, (uint16_t)sizeof(rx_buffer)) != HAL_OK)
	{
		printf("[PB] [FAIL] HAL_UART_Receive_DMA 返回错误，接收没启动\r\n");
		return;
	}
	__HAL_DMA_DISABLE_IT(huart2.hdmarx, DMA_IT_HT);
	s_pb_ok = 1u;

	printf("[PB] USART2 %lu bps / DMA1_CH6 CIRCULAR / buf %u B\r\n",
	       (unsigned long)huart2.Init.BaudRate, (unsigned)sizeof(rx_buffer));
	printf("[PB] 启动后 CNDTR = %u（若一直是 256 说明 DMA 一个字节都没搬）\r\n",
	       (unsigned)hdma_usart2_rx.Instance->CNDTR);
	printf("[PB] 时序：1.0s 查静默 / 1.1s 发01 06 / 2.0s 发停止 / 3.0s 发启动1000Hz\r\n");

	s_pb_t0 = HAL_GetTick();
}

void App_NJ70_ProbeTask(void)
{
	uint32_t t;
	uint16_t ndtr, wr;

	if (s_pb_ok == 0u)
	{
		return;                 /* 初始化就失败了，别再空转 */
	}

	/* ---- 1. 把 DMA 里新到的字节搬进历史区 ---- */
	ndtr = (uint16_t)hdma_usart2_rx.Instance->CNDTR;
	wr   = (uint16_t)((sizeof(rx_buffer) - ndtr) & (sizeof(rx_buffer) - 1u));

	if (wr != s_pb_dma_rd)
	{
		uint16_t n, i;

		if (wr > s_pb_dma_rd) { n = (uint16_t)(wr - s_pb_dma_rd); }
		else                  { n = (uint16_t)(sizeof(rx_buffer) - s_pb_dma_rd + wr); }

		if (n > (uint16_t)sizeof(rx_buffer)) n = (uint16_t)sizeof(rx_buffer);

		for (i = 0u; i < n; i++)
		{
			uint8_t b = rx_buffer[(uint16_t)((s_pb_dma_rd + i) & (sizeof(rx_buffer) - 1u))];

			if ((s_pb_prev == NJ70_HDR0) && (b == NJ70_HDR1))
			{
				s_pb_frm++;
			}
			/* 一问一答的回帧：01 06 开头 */
			if ((s_pb_prev == 0x01u) && (b == 0x06u))
			{
				s_pb_hdr_ok = 1u;
			}
			s_pb_prev = b;

			if (s_pb_hist_n >= PB_HIST_MAX)
			{
				uint16_t k;

				for (k = 1u; k < PB_HIST_MAX; k++)
				{
					s_pb_hist[k - 1u] = s_pb_hist[k];
				}
				s_pb_hist[PB_HIST_MAX - 1u] = b;
			}
			else
			{
				s_pb_hist[s_pb_hist_n++] = b;
			}
		}

		s_pb_bytes += (uint32_t)n;
		s_pb_dma_rd = wr;
	}

	/* ---- 2. 按时间推进 ---- */
	t = HAL_GetTick() - s_pb_t0;

	switch (s_pb_stage)
	{
	case 0u:    /* 0 ~ 1.0 s：什么都不发，看会不会自己冒数据 */
		if (t >= 1000u)
		{
			printf("[PB] [1] t=%.1fs 静默期 %lu 字节 / CNDTR %u\r\n",
			       (double)t / 1000.0, (unsigned long)s_pb_bytes,
			       (unsigned)hdma_usart2_rx.Instance->CNDTR);
			if (s_pb_bytes == 0u)
			{
				printf("[PB]     上电静默正常（没数据是对的）\r\n");
			}
			else
			{
				printf("[PB]     上电就在推数据！上次的 1000Hz 没停掉，最近字节：");
				PB_Dump(PB_FindHdr(), PB_DUMP_MAX);
			}
			s_pb_stage = 1u;
		}
		break;

	case 1u:    /* 1.0 s：发 01 06 */
		{
			uint8_t q[2];

			q[0] = 0x01u;
			q[1] = 0x06u;

			PB_ResetStage();
			Bsp_rs485_tx(q, 2u);
			printf("[PB] [2] t=%.1fs 发 01 06 一问一答，等 200 ms...\r\n",
			       (double)t / 1000.0);
			s_pb_stage   = 2u;
			s_pb_tlast   = t;
		}
		break;

	case 2u:    /* 1.0 s + 200 ms：看回帧 */
		if ((t - s_pb_tlast) >= 200u)
		{
			printf("[PB] [3] t=%.1fs 01 06 回 %lu 字节：",
			       (double)t / 1000.0, (unsigned long)s_pb_bytes);
			PB_Dump(0u, PB_DUMP_MAX);

			if (s_pb_bytes == 0u)
			{
				printf("[PB]     >> 一问一答也没回帧：波特率不对 / A-B 接反 / 传感器没上电\r\n");
			}
			else if (s_pb_hdr_ok != 0u)
			{
				printf("[PB]     >> 见到 01 06 回帧：物理层正常，传感器在线\r\n");
			}
			else
			{
				printf("[PB]     >> 有字节但不是 01 06：波特率不匹配（收到的是噪声）\r\n");
			}

			s_pb_stage = 3u;
		}
		break;

	case 3u:    /* 2.0 s：发停止 */
		if (t >= 2000u)
		{
			uint8_t st[16];
			uint8_t k;

			for (k = 0u; k < 16u; k++)
			{
				st[k] = 0xFFu;
			}
			PB_ResetStage();
			Bsp_rs485_tx(st, 16u);
			printf("[PB] [4] t=%.1fs 发停止 16x FF\r\n", (double)t / 1000.0);
			s_pb_stage = 4u;
			s_pb_tlast = t;
		}
		break;

	case 4u:    /* 2.0 s + 500 ms：停止后应该没数据 */
		if ((t - s_pb_tlast) >= 500u)
		{
			printf("[PB] [5] t=%.1fs 停止后 %lu 字节\r\n",
			       (double)t / 1000.0, (unsigned long)s_pb_bytes);
			if (s_pb_bytes > 20u)
			{
				printf("[PB]     >> 还在推！停止命令没生效\r\n");
			}
			else
			{
				printf("[PB]     >> 已静默，停止命令生效\r\n");
			}
			s_pb_stage = 5u;
		}
		break;

	case 5u:    /* 3.0 s：发启动 1000 Hz */
		if (t >= 3000u)
		{
			PB_ResetStage();
			Dev_NJ70_UploadStart(tx_buffer, 3u);
			printf("[PB] [6] t=%.1fs 发启动 1000Hz：01 10 01 9A 00 01 02 00 03 EB 6B\r\n",
			       (double)t / 1000.0);
			s_pb_stage = 6u;
			s_pb_tlast = t;
		}
		break;

	case 6u:    /* 3.0 s + 500 ms：看启动回帧 */
		if ((t - s_pb_tlast) >= 500u)
		{
			printf("[PB] [7] t=%.1fs 启动后 %lu 字节 / 20 4E 帧 %lu：",
			       (double)t / 1000.0, (unsigned long)s_pb_bytes,
			       (unsigned long)s_pb_frm);
			PB_Dump(PB_FindHdr(), PB_DUMP_MAX);

			if (s_pb_frm == 0u)
			{
				printf("[PB]     >> 启动命令没回帧（20 4E）：传感器不认这条命令，或命令被截断\r\n");
			}
			else
			{
				printf("[PB]     >> 启动成功，20 4E 帧已经在来\r\n");
			}
			s_pb_stage = 7u;
			s_pb_tlast = t;
		}
		break;

	default:    /* 4.0 s 起：每秒报一次 */
		if ((t - s_pb_tlast) >= 1000u)
		{
			s_pb_tlast = t;
			printf("[PB] [8] t=%.1fs 累计 %lu 字节 / %lu 帧/s / CNDTR %u\r\n",
			       (double)t / 1000.0, (unsigned long)s_pb_bytes,
			       (unsigned long)s_pb_frm,
			       (unsigned)hdma_usart2_rx.Instance->CNDTR);
			printf("[PB]     最近：");
			PB_Dump(PB_FindHdr(), PB_DUMP_MAX);

			s_pb_frm   = 0u;   /* 每轮清零，得到"帧/秒" */
			s_pb_bytes = 0u;
		}
		break;
	}
}

#endif  /* APP_NJ70_PROBE */

