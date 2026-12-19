#include "app_joint.h"
#include "app_nj70.h"
#include <math.h>
#include <stdio.h>

/* htim3 在 Core/Src/tim.c，main.h 里没有 extern，这里自己声明 */
extern TIM_HandleTypeDef htim3;

/* =====================================================================
 *  导纳控制
 *
 *  500 Hz 递推在 TIM3 ISR 里做，算完速度指令直接发 RPDO：
 *      M*acc + B*vel + K*(pos - pos_ref) = tau_ext
 *
 *  主循环负责取 TPDO、跑启动状态机、看门狗和打印。PVFC = 0 时才由主循环
 *  40 ms 写一次 0x607A，三帧 SDO 换一个点：
 *      0x0F (bit4=0) -> 写 0x607A -> 0x3F (bit4 上升沿 = 采信新点)
 *
 *  两边只通过 volatile 变量通信。ISR 里不碰 SDO / printf / HAL_Delay。
 * ===================================================================== */

/* ---- 启动状态机 ---- */
#define ADM_STEP_IDLE    0u
#define ADM_STEP_RUN     30u

/* ---- 停机原因 ---- */
#define ADM_STOP_NONE      0u
#define ADM_STOP_KEY       1u    /* 按键主动停 */
#define ADM_STOP_TAU       2u    /* 外力矩超限 */
#define ADM_STOP_ERR       3u    /* 跟随误差超限 */
#define ADM_STOP_PP        4u    /* PP 换点连续失败 */
#define ADM_STOP_FDB_LOST  5u    /* TPDO 不来帧 */
#define ADM_STOP_STEP      6u    /* 启动流程失败 */
#define ADM_STOP_DRV_FAULT 7u    /* 驱动器自身故障（0x6041 bit3）*/
#define ADM_STOP_NOCT      8u    /* 力控：走了很远还没读到力，挡块不在范围内 */
#define ADM_STOP_SWEEP     9u    /* 扫频：位置或电流超安全线 */
#define ADM_STOP_DONE      10u   /* 扫频：全部频点跑完 */

/* ---- 扫角自检参数（重拟合重力矩时用，日常不跑）---- */
#define TEST_STEP_MS       300u
#define MOVE_TIMEOUT_MS   8000u
#define PROFILE_VEL      20000u     /* 0x6081 轮廓速度 counts/s */
#define PROFILE_ACC      50000u     /* 0x6083/0x6084 加减速度 */
#define SCAN_POINTS        8        /* 采集点数 */
#define SCAN_START_DEG    (-35.0f)  /* 起始角度，相对 pos0 */
#define SCAN_STEP_DEG      10.0f    /* 点间隔 */
#define SCAN_SETTLE_MS    1500u     /* 到位后稳定时间 */
#define SCAN_SAMPLE_MS      50u     /* 力矩采样间隔 */

/* =====================================================================
 *  状态变量
 * ===================================================================== */

/* ---- 递推状态（ISR 写，主循环读）---- */
static volatile uint8_t  s_adm_run       = 0u;
static volatile uint32_t s_adm_beat      = 0u;
static volatile float    s_adm_delta_pos = 0.0f;
static volatile float    s_adm_delta_vel = 0.0f;
static volatile float    s_adm_pos_cmd   = 0.0f;  /* 导纳模型算出的位置 */
static volatile float    s_adm_pos_tgt   = 0.0f;  /* 位置目标（PP 写 0x607A，PV 只用于 err 看门狗） */
static volatile float    s_adm_tau_grav  = 0.0f;  /* 当前姿态重力矩 */

/* ---- 力控状态（ISR 写，主循环读）----
 * 命名统一 s_fc_ 前缀 = force control，后缀表明物理量：
 *   _tau_cmd / _tau_meas 力矩 [N.m]，_delta_pos 位置偏移 [counts]，_gear 档位。
 * 第 0 档必须是 0：启动后不加力，靠 KEY1 一档一档加上去。 */
static const float      s_fc_cmd_tab[FC_CMD_NUM] = { 0.0f, 0.3f, 0.5f, 1.0f, 2.0f };
static volatile uint8_t s_fc_gear      = 0u;      /* 当前档位索引 0..FC_CMD_NUM-1 */
static volatile float   s_fc_tau_cmd   = 0.0f;    /* 期望力矩 [N.m] */
static volatile float   s_fc_tau_meas  = 0.0f;    /* 臂实际输出力矩 [N.m] = torque - tau_grav */
static volatile float   s_fc_delta_pos = 0.0f;    /* 位置偏移（积分器状态）：相对 pos_ref [counts] */
static float            s_fc_delta_prev = 0.0f;   /* 上上拍的偏移，二阶导纳的 d2 */

#if (APP_JOINT_JERKLIM != 0u)
/* jerk 限幅器的三个历史点（相对 pos_ref [counts]），式 (28) 的状态就是这三个数。
 * d1 = q_{k-1}，d2 = q_{k-2}，d3 = q_{k-3}。 */
static float    s_jk_d1    = 0.0f;
static float    s_jk_d2    = 0.0f;
static float    s_jk_d3    = 0.0f;
static float    s_jk_j     = 0.0f;               /* 本拍实际用的 jerk [counts/s^3] */
static float    s_jk_a     = 0.0f;               /* 本拍加速度 [counts/s^2]，纯测量 */
static float    s_jk_v     = 0.0f;               /* 本拍速度 [counts/s]，纯测量 */
static float    s_jk_jpk   = 0.0f;               /* |jerk| 峰值 */
static float    s_jk_apk   = 0.0f;               /* |加速度| 峰值 */
static float    s_jk_spk   = 0.0f;               /* |j*| 峰值：不限幅时会用的 jerk */
static float    s_jk_himin = 0.0f;               /* 见过的最小上界 hi */
static float    s_jk_lomax = 0.0f;               /* 见过的最大下界 lo（几乎是负数，只作参考） */
static float    s_jk_band  = -1.0f;              /* 限幅带最窄宽度 hi-lo，-1 = 还没记 */
static float    s_jk_thi   = 0.0f;               /* 带最窄那一拍的 hi */
static float    s_jk_tlo   = 0.0f;               /* 带最窄那一拍的 lo */
static uint32_t s_jk_hi    = 0u;                 /* 被上限砍掉的拍数 */
static uint32_t s_jk_lo    = 0u;                 /* 被下限砍掉的拍数 */
/* ---- 2026-12-09：j* 峰值定位（只在停机回放，运行期只写 RAM） ----
 * 起因：日志 |j*| 峰 9e8 = J 的 36 倍，但按 1.9 Hz / 1800 counts 的物理运动
 * 算 A*w^3 只有 3e6 = J 的 0.12 倍，两个数差 300 倍 -> j* 里混进了非物理的
 * 阶跃。这里把峰值那一拍连同前 9 拍的 (travel, a1, err_tau) 抄一份，停机
 * 看是哪一拍跳的、跳之前 err_tau 有没有台阶。
 * 换算：|j*| * T^3 就是三阶差分折成 counts。J*T^3 = 0.2 counts，也就是说
 * 任何 1 count 的三阶差分都已经超限 5 倍，所以这一列必须看 counts 别看 e8。 */
#define JK_TR_N     (10u)
static float    s_jk_tr_d[JK_TR_N];          /* 最近 10 拍实际落下的 travel */
static float    s_jk_tr_a[JK_TR_N];          /* 最近 10 拍的 a1 */
static float    s_jk_tr_e[JK_TR_N];          /* 最近 10 拍的 err_tau */
static uint8_t  s_jk_tr_w    = 0u;
static uint8_t  s_jk_tr_n    = 0u;
static float    s_jk_ebuf    = 0.0f;         /* 调用者本拍塞进来的 err_tau */
static float    s_jk_pkj     = 0.0f;         /* 峰值 |j*| */
static float    s_jk_pkd     = 0.0f;         /* 峰值那拍的 dstar */
static float    s_jk_pka     = 0.0f;         /* 峰值那拍的 a1 */
static float    s_jk_pke     = 0.0f;         /* 峰值那拍的 err_tau */
static uint32_t s_jk_pkt     = 0u;           /* 峰值发生在第几拍（s_adm_beat） */
static uint8_t  s_jk_pkf     = 0u;           /* 峰值那拍 0 = 没撞 1 = 上界 2 = 下界 */
static float    s_jk_snap_d[JK_TR_N];        /* 峰值时刻的历史快照 */
static float    s_jk_snap_a[JK_TR_N];
static float    s_jk_snap_e[JK_TR_N];
#endif

/* 500 Hz 环形缓存：停机后统一算振动指标，运行期不打印。
 * 存电流是学论文用电机电流当"力"看（NJ70 力通道只有 19 Hz 一阶低通，
 * 耳朵听到的高频抖动在传感器力数据里基本没有）。
 * 2026-11-19：从 jerk 块里搬出来 —— APP_JOINT_JERKLIM = 0 也要采，
 * 因为 =0 是基线，没有它就没法回答"限幅到底有没有用"。 */
static float    s_cap_cur[JK_BUF_N];
static float    s_cap_vel[JK_BUF_N];
static float    s_cap_tau[JK_BUF_N];
/* 2026-11-20：论文 Table 3/4 的判据是位置 / 速度 / 加速度 / jerk / 力五项
 * 的 15 Hz 高通标准差。原来只采了电流、F_meas、vel_cmd 三项，位置和加速度一
 * 直没测过，而论文恰恰就报这两项。
 * 位置用实际反馈 s_adm_pos_fdb，加速度用指令二阶差分 s_jk_a，稳态下指令和
 * 实际只差 60 counts，可以近似。 */
static float    s_cap_pos[JK_BUF_N];              /* 实际位置 [counts] */
#if (APP_JOINT_JERKLIM != 0u)
static float    s_cap_acc[JK_BUF_N];              /* 位置指令加速度 [counts/s^2] */
#endif
static uint16_t s_cap_n    = 0u;                 /* 已填拍数，饱和在 JK_BUF_N */
static uint16_t s_cap_w    = 0u;                 /* 下一个写位置 */

/* ---- Experiment 2: pd ramp state (Mae 2024 Sec. 4.3) ---- */
static float    s_fc_ramp_ref  = 0.0f;   /* float mirror of pos_ref */
static uint16_t s_fc_ramp_tick = 0u;     /* delay counter, one per 2 ms */

/* ---- [FC] 波形缓存 ----
 * 运行期只往 RAM 写，停机由 Adm_FcDump() 一次吐。
 * 2026-12-11 起在 Adm_Solve100 里按拍写（500 Hz 或抽点），窗口见 FC_LOG_MODE。
 * 一行 16 字节，900 行 = 14.4 KB。原 256 行 5 Hz 版量不出 1.7 Hz。 */
#define FC_LOG_N        (900u)

/* t2 的时间单位 [ms]：抽点稀时用 10 ms，900 点的时间戳才不溢出 int16。
 * DIV<5 时保持 2 ms，量延迟要这个分辨率。 */
#if (FC_LOG_DIV >= 5u)
#define FC_LOG_TU       (10)
#else
#define FC_LOG_TU       (2)
#endif
#define FC_LIVE_MS      (1000u)     /* 运行期每秒一行摘要，给人看 */

static struct
{
    int32_t  fdb;        /* 实测位置 [counts]，判臂到底动没动 */
    int32_t  travel;     /* pos_cmd - pos_ref [counts]。软限位可达 ±65536，
                          * int16 装不下（+65536/2 = 32768 翻成 -32768），必须 int32 */
    int16_t  t2;         /* 相对触发点（未触发则相对启动），单位 FC_LOG_TU 毫秒 */
    int16_t  fmeas_m;    /* 实测力 [毫牛米] */
    int16_t  err4;       /* (pos_cmd - fdb)/4，分辨率 4 counts，防 int16 溢出 */
    int16_t  vel4;       /* vel/4，分辨率 4 counts/s */
} s_fc_log[FC_LOG_N];

static uint16_t s_fc_log_n    = 0u;
static uint16_t s_fc_log_w    = 0u;
static uint8_t  s_fc_log_div  = 0u;    /* 抽点计数 */
static uint8_t  s_fc_log_frz  = 0u;    /* 1 = 窗口满了，不再写 */
static uint16_t s_fc_log_hold = 0u;    /* 触发后还要写几拍，0 = 未触发 */
static uint16_t s_fc_log_ct   = 0u;    /* 连续超阈值拍数 */
static int32_t  s_fc_log_velp = 0;     /* 上一拍 vel，判过零 */
static uint32_t s_fc_log_t0   = 0u;    /* 启动 tick */
static uint32_t s_fc_log_tt   = 0u;    /* 触发 tick，0 = 未触发 */
static uint32_t s_adm_live_t  = 0u;

/* ---- travel 倒退事件（位置回弹）----
 * 200 ms 回放看不到这件事：自由段每 200 ms 前进 800 counts，
 * 中间退 200 再进 1000，净增还是 800，采样点正好抹平。
 * 这里每拍比一次，只要退就记账，停机统一打出来。
 * 判据：倒退段的总退量跟 F_meas 一起看——
 *   自由段退 + F_meas 一直是 0 -> 传感器坏读数或撞击冲击，不是粘滑
 *   接触段退 + F 和 travel 反相  -> 粘滑
 */
static float    s_back_prev  = 0.0f;   /* 上一拍 travel [counts] */
static uint32_t s_back_beat  = 0u;     /* 倒退拍数 */
static uint32_t s_back_evt   = 0u;     /* 倒退段数 */
static int32_t  s_back_run   = 0;      /* 当前这段累计退了多少 [counts] */
static int32_t  s_back_max   = 0;      /* 单段最大退量 [counts] */
static uint32_t s_back_max_t = 0u;     /* 最大那段出现在第几 ms */
static float    s_back_max_f = 0.0f;   /* 最大那段时的 F_meas [N.m] */
static uint32_t s_back_big   = 0u;     /* 单段 >= 100 counts */
static uint32_t s_back_mid   = 0u;     /* 单段 20 ~ 100 counts */
static uint32_t s_back_sml   = 0u;     /* 单段 3 ~ 20 counts */

/* ---- PV 速度接口：ISR 算完直接发 ----
 * Adm_Solve100 每拍算一次 vel，TIM3 中断紧接着发一帧 RPDO，不再经过主循环。
 * 500 Hz 下主循环一圈跟不上 2 ms 节拍（printf 一行就要 5.2 ms）。
 * Bsp_Can_SendData 已经没有 20000 次忙等，没空 mailbox 时立刻返回。 */
static volatile float    s_pvfc_vel    = 0.0f;    /* 速度指令 [counts/s]，ISR 写 */
static volatile uint32_t s_pvfc_seq    = 0u;      /* ISR 每拍 ++，仅作发帧计数 */
static          uint32_t s_pvfc_txok   = 0u;
static          uint32_t s_pvfc_txbad  = 0u;
static volatile float    s_pvfc_vel_pk = 0.0f;    /* 速度指令幅值峰值 */
static          float    s_pvfc_cmd_prev = 0.0f;  /* 上一拍 pos_cmd，PVFC_VEL_SRC=1 用 */

/* ---- 位置反馈 ---- */
static volatile int32_t s_adm_pos_ref   = 0;      /* 平衡位置，启动时定 */
static int32_t          s_adm_pos_home  = 0;      /* 软限位基准 */
static int32_t          s_adm_pos_fdb   = 0;
static uint32_t         s_adm_pos_t     = 0u;     /* 上次收到位置帧的时刻 */
static uint32_t         s_adm_tpdo_lc   = 0u;     /* 上一帧 TPDO 计数，判新帧 */
static uint16_t         s_adm_sw        = 0xFFFFu;  /* 0x6041，来自 TPDO */
static uint16_t         s_adm_sw_last   = 0xFFFFu;

/* ---- 状态机与节拍 ---- */
static uint8_t  s_adm_step     = ADM_STEP_IDLE;
static uint32_t s_adm_step_t   = 0u;
static uint32_t s_adm_mon_t    = 0u;              /* 40 ms 主节拍 */
static uint32_t s_adm_run_t0   = 0u;
static uint8_t  s_adm_stop_rsn = ADM_STOP_NONE;
static uint8_t  s_adm_tau_cnt  = 0u;              /* 外力矩连续超限计数 */
static uint8_t  s_adm_err_cnt  = 0u;              /* 跟随误差连续超限计数 */
static uint8_t  s_adm_mode_old = 8u;
static uint32_t s_adm_drv_err  = 0u;              /* 0x603F */

/* ---- PP 换点 ---- */
static int32_t  s_adm_pp_sent = 0;                /* 上次被采信的 0x607A */
static uint32_t s_adm_pp_ok   = 0u;
static uint32_t s_adm_pp_bad  = 0u;
static uint8_t  s_adm_pp_fail = 0u;               /* 连续失败计数 */

/* ---- 静态保持自检 ---- */
static uint8_t  s_adm_hold   = 0u;
static uint32_t s_adm_hold_t = 0u;

/* ---- 峰值统计（停机汇总）---- */
static volatile int32_t s_adm_tgt_prev = 0;
static volatile int32_t s_adm_jump_pk  = 0;
static volatile int32_t s_adm_err_pk   = 0;   /* max|tgt-fdb|，顶力的正比量 */
static volatile int32_t s_adm_vel_at_pk = 0;  /* err_pk 出现时的递推速度 */

/* ---- 扫角自检 ---- */
static int32_t  s_pos0     = 0;
static int32_t  s_target   = 0;
static uint32_t s_move_t   = 0;
static uint8_t  s_scan_i   = 0;
static uint32_t s_settle_t = 0;
static float    s_sum_tau  = 0.0f;
static uint16_t s_cnt_tau  = 0;
static uint32_t s_t0       = 0;

/* =====================================================================
 *  一、底层 IO（阻塞，只在主循环里调）
 * ===================================================================== */

/* =====================================================================
 *  导纳控制 · SDO 薄封装（阻塞，只在主循环里用）
 * ===================================================================== */
static uint8_t Adm_Wr(uint16_t index, uint8_t sub, uint32_t value, uint8_t width)
{
    return Dev_Joint_SdoWriteBlock(index, sub, value, width);
}

static uint8_t Adm_Rd(uint16_t index, uint8_t sub, uint32_t *value)
{
    return Dev_Joint_SdoReadBlock(index, sub, value, 60u);
}

/* =====================================================================
 *  导纳控制 · 启动流程
 *  20 ms 一步的非阻塞状态机，任何一步失败都走 Adm_Fail 收尾。
 * ===================================================================== */
static void Adm_Fail(const char *why)
{
    printf("[FAIL] %s\r\n", why);
    s_adm_stop_rsn = ADM_STOP_STEP;
    s_adm_step     = ADM_STEP_IDLE;
    s_adm_run      = 0u;
    Dev_Joint_SetPosFreeze(0u);
}

/* 把 0x603F 故障码翻成人话 */
static const char *Adm_DrvFaultName(uint32_t code)
{
    switch (code & 0xFFFFu)
    {
    case 0x0000u: return "无故障";
    case 0x2310u: return "过流";
    case 0x2311u: return "过流(2)";
    case 0x3210u: return "过压";
    case 0x3220u: return "欠压";
    case 0x3230u: return "功率级/母线异常";
    case 0x4210u: return "过热";
    case 0x7305u: return "编码器故障";
    case 0x7500u: return "通信/存储故障";
    case 0x8110u: return "CAN 接收溢出";
    case 0x8120u: return "CAN 被动错误";
    case 0x8130u: return "心跳丢失";
    case 0x8400u: return "速度环错误";
    case 0x8611u: return "跟随误差过大";
    case 0x8612u: return "指令超限/参考点";
    case 0xFF00u: return "厂商自定义故障";
    default:      return "其他(查手册)";
    }
}
/* =====================================================================
 *  二、位置反馈
 * ===================================================================== */

/* ---------------------------------------------------------------------
 *  从 TPDO 取位置与状态字。没有新帧时什么都不做 ——
 *  一帧都没来过时绝不能把 0 当位置。
 *  CAN 帧自带 CRC 且 DLC 固定，读数原样采用，不再设幅值 / 变化率门槛。
 * ------------------------------------------------------------------- */
static void Adm_PollTpdo(void)
{
    uint32_t c = Dev_Joint_TpdoPosCount();

    if (c != s_adm_tpdo_lc)
    {
        s_adm_tpdo_lc = c;
        s_adm_pos_fdb = Dev_Joint_TpdoGetPos();
        s_adm_pos_t   = uwTick;
        s_adm_sw      = Dev_Joint_Status();
    }
}
/* ---------------------------------------------------------------------
 *  PP 换点：0x0F(bit4=0) -> 写 0x607A -> 0x3F(bit4 上升沿 = 采信新点)。
 *  两条写之间各留 1 ms 给驱动器清 bit12，实测连跑上千点零失败。
 *  注：IP / CSP / CSV 三种模式都实测过，这台驱动器跑不了；PP 和 PV 可用。
 * ------------------------------------------------------------------- */
static uint8_t Adm_PpSend(int32_t tgt)
{
    if (!Adm_Wr(OD_CONTROLWORD, 0u, CW_ENABLE_OPERATION, 2u)) return 0u;
    HAL_Delay(1u);                       /* 给驱动器清 bit12 的时间，实测 400 点无失败 */
    if (!Adm_Wr(OD_TARGET_POSITION, 0u, (uint32_t)tgt, 4u))   return 0u;
    HAL_Delay(1u);
    if (!Adm_Wr(OD_CONTROLWORD, 0u, CW_CSP_RUN, 2u))          return 0u;

    s_adm_pp_sent = tgt;
    return 1u;
}
/* =====================================================================
 *  三、控制核心：500 Hz 递推 + TIM3 中断
 * ===================================================================== */

#if (APP_JOINT_JERKLIM != 0u)
/* ---------------------------------------------------------------------
 *  jerk 限幅：论文式 (28) 少掉线性部分的版本
 *
 *  输入 dstar = q*_k - pos_ref（积分器想去的地方），返回真正给出去的
 *  d_k = q_k - pos_ref，同时把 d1/d2/d3 往前推一格。
 *
 *  M = K = 0 时式 (28a) 化简成 q*_k = q_{k-1} + (T/B)*f_k，也就是调用者
 *  算好的 dstar，所以这里只剩下式 (28b)(28e)~(28m)。
 *
 *  式 (28k) 的区间 L_k = [max(下界们), min(上界们)]：
 *      速度项  V      把 |v + P*a| 压回 [-V, V]
 *      加速度项 A     把 |a| 压回 [-A, A]
 *      jerk项  J(a)   把 jerk 压回一个随 a 移动的区间（cP 的自适应部分）
 *  j_k = proj_L(j*_k)，然后 q_k = 3q_{k-1} - 3q_{k-2} + q_{k-3} + T^3*j_k。
 *
 *  没触发限幅时 j_k = j*_k，q_k 和"直接令 q_k = q*_k"完全等价 —— 也就是
 *  说 APP_JOINT_JERKLIM = 0 和 = 1 只在限幅真的咬住时才有区别。
 * ------------------------------------------------------------------- */
static float Adm_JerkLimit(float dstar)
{
    const float T  = ADM_DT;
    const float T2 = ADM_DT * ADM_DT;
    float v1, a1, jstar, vb, vt, ab, at, jb, jt, lo, hi, j, dk;
    uint8_t hitf;

    /* 上一拍的运动状态（式 28c 28d） */
    v1 = (s_jk_d1 - s_jk_d2) / T;
    a1 = (s_jk_d1 - 2.0f * s_jk_d2 + s_jk_d3) / T2;

    /* 期望 jerk（式 28b） */
    jstar = (dstar - 3.0f * s_jk_d1 + 3.0f * s_jk_d2 - s_jk_d3) / (T2 * T);

    /* 速度上限（式 28e 28f）：分母 T^2 + P*T 就是"软逼近"的实现 */
    vb = (-JK_V - v1 - (T + JK_P) * a1) / (T2 + JK_P * T);
    vt = ( JK_V - v1 - (T + JK_P) * a1) / (T2 + JK_P * T);

    /* 加速度上限（式 28g 28h） */
    ab = (-JK_A - a1) / T;
    at = ( JK_A - a1) / T;

#if (APP_JOINT_JERKLIM == 1)
    /* cP：jerk 上限随加速度移动（式 7c / 28i / 28j）
     * 加速度为正（冲出去）-> 正 jerk 收紧到 +JK_JY 一侧、负 jerk 放开到 -JK_J；
     * 加速度为负则相反。就是论文 Fig.3(c) 那两个被"切掉角"的象限。 */
    jb = (-JK_H * a1 - JK_JS) / (1.0f + JK_H * T);
    if (jb > -JK_JY) jb = -JK_JY;
    if (jb < -JK_J)  jb = -JK_J;

    jt = (-JK_H * a1 + JK_JS) / (1.0f + JK_H * T);
    if (jt <  JK_JY) jt =  JK_JY;
    if (jt >  JK_J)  jt =  JK_J;
#else
    /* cN：固定 [-J, J]，论文里专门用来对比的那个简化版 */
    jb = -JK_J;
    jt =  JK_J;
#endif

    lo = vb;  if (ab > lo) lo = ab;  if (jb > lo) lo = jb;
    hi = vt;  if (at < hi) hi = at;  if (jt < hi) hi = jt;

    /* 参数不满足式 (32) 时 L_k 会是空集（下界高于上界），这时把 j 钉在 hi，
     * 免得空区间里乱跳。正常参数不会走到这里。 */
    if (lo > hi) lo = hi;

    /* j* 和 lo/hi 都记一笔，停机后看：
     * j* 长期落在 [lo,hi] 里 = 限幅器白装；j* 经常被夹 = 真在起作用。 */
    if (jstar < 0.0f) { if (-jstar > s_jk_spk) s_jk_spk = -jstar; }
    else              { if ( jstar > s_jk_spk) s_jk_spk =  jstar; }
    if ((s_jk_himin == 0.0f) || (hi < s_jk_himin)) s_jk_himin = hi;
    /* s_jk_lomax 初值是 0，而 lo 几乎永远是负数，所以它长期停在 0 ——
     * 上一版报表里那个 "lo = +0" 就是它，不是限幅器真把下界抬到 0 了。
     * hi 和 lo 分别取 min/max 时来自不同拍，配对解读没有意义，所以另记一组
     * "带最窄那一拍"的 (hi, lo)。 */
    if (lo > s_jk_lomax) s_jk_lomax = lo;
    if ((s_jk_band < 0.0f) || ((hi - lo) < s_jk_band))
    {
        s_jk_band = hi - lo;
        s_jk_thi  = hi;
        s_jk_tlo  = lo;
    }

    j = jstar;
    hitf = 0u;
    if (j > hi) { j = hi; s_jk_hi++; hitf = 1u; }
    if (j < lo) { j = lo; s_jk_lo++; hitf = 2u; }

    /* ---- 换新峰就抄一份前 JK_TR_N 拍；不每拍都抄，ISR 里只多几次判断 ---- */
    {
        float jabs = (jstar < 0.0f) ? -jstar : jstar;

        if (jabs > s_jk_pkj)
        {
            uint8_t k;

            s_jk_pkj = jabs;
            s_jk_pkd = dstar;
            s_jk_pka = a1;
            s_jk_pke = s_jk_ebuf;
            s_jk_pkt = s_adm_beat;
            s_jk_pkf = hitf;

            for (k = 0u; k < (uint8_t)JK_TR_N; k++)
            {
                uint8_t idx = (uint8_t)((s_jk_tr_w + k) % (uint8_t)JK_TR_N);

                s_jk_snap_d[k] = s_jk_tr_d[idx];
                s_jk_snap_a[k] = s_jk_tr_a[idx];
                s_jk_snap_e[k] = s_jk_tr_e[idx];
            }
        }
    }

    /* 式 (28m) */
    dk = 3.0f * s_jk_d1 - 3.0f * s_jk_d2 + s_jk_d3 + T2 * T * j;

    /* 位置上限只在后面的软限位（±ADM_LIMIT_CNT = ±45 deg）里钳一道：
     * 钳住时那里会把 s_jk_d1/d2/d3 一起对齐到钳位值（抗饱和）。
     * 不要在这里再钳一次：硬钳位不配状态对齐会把三阶差分打出假加速度，
     * L_k 变空集，单拍指令弹出几千 counts（2026-12-16 实测 4114）。 */
    s_jk_d3 = s_jk_d2;
    s_jk_d2 = s_jk_d1;
    s_jk_d1 = dk;

    s_jk_j = j;
    s_jk_v = (s_jk_d1 - s_jk_d2) / T;
    s_jk_a = (s_jk_d1 - 2.0f * s_jk_d2 + s_jk_d3) / T2;

    if (s_jk_j < 0.0f) { if (-s_jk_j > s_jk_jpk) s_jk_jpk = -s_jk_j; }
    else               { if ( s_jk_j > s_jk_jpk) s_jk_jpk =  s_jk_j; }
    if (s_jk_a < 0.0f) { if (-s_jk_a > s_jk_apk) s_jk_apk = -s_jk_a; }
    else               { if ( s_jk_a > s_jk_apk) s_jk_apk =  s_jk_a; }

    /* 环推一格：存这一拍实际落下的 dk，下一拍它就是 d1 */
    s_jk_tr_d[s_jk_tr_w] = dk;
    s_jk_tr_a[s_jk_tr_w] = a1;
    s_jk_tr_e[s_jk_tr_w] = s_jk_ebuf;
    s_jk_tr_w = (uint8_t)((s_jk_tr_w + 1u) % (uint8_t)JK_TR_N);
    if (s_jk_tr_n < (uint8_t)JK_TR_N) s_jk_tr_n++;


    return dk;
}
#endif   /* APP_JOINT_JERKLIM != 0 */

/* ---------------------------------------------------------------------
 *  采样：ISR 每拍（500 Hz）调一次，把五路采样写进 RAM（JERKLIM=0 时少 acc 一路）。
 *  运行期一律不 printf —— 串口一帧 40 字节要 3.5 ms @115200，比整拍还长，
 *  打一次就把节拍拖歪一次。
 * ------------------------------------------------------------------- */
static void Adm_Capture(void)
{
    s_cap_cur[s_cap_w] = (float)Dev_Joint_TpdoGetCur();
    s_cap_vel[s_cap_w] = s_pvfc_vel;
    s_cap_tau[s_cap_w] = s_fc_tau_meas;
    s_cap_pos[s_cap_w] = (float)s_adm_pos_fdb;
#if (APP_JOINT_JERKLIM != 0u)
    s_cap_acc[s_cap_w] = s_jk_a;      /* 本拍刚在 Adm_JerkLimit 里算完 */
#endif

    s_cap_w++;
    if (s_cap_w >= (uint16_t)JK_BUF_N) s_cap_w = 0u;
    if (s_cap_n < (uint16_t)JK_BUF_N)  s_cap_n++;
}

/* ---------------------------------------------------------------------
 *  统计：均值 / 峰峰 / 高通 15 Hz 标准差 / 过零频率
 *  高通是论文 Table 3/4 的判据（原文 std of f_c high-pass filtered at 15 Hz）：
 *      y_k = ALPHA * (y_{k-1} + x_k - x_{k-1})，ALPHA = 1/(1 + 2*pi*fc*T)
 *  15 Hz @500 Hz -> ALPHA = 0.8414。系数由 ADM_DT 现算，换频率不用手改。
 * ------------------------------------------------------------------- */
#define CAP_SETTLE_N   100u   /* 高通收敛期 = 100 拍 200 ms @500 Hz，约 19 个 tau(10.6 ms)，只推进状态不计统计 */
static void Adm_CapStat(const char *name, const float *x, float k, const char *unit, float lp_a)
{
    const float alpha = 1.0f / (1.0f + 6.28319f * 15.0f * ADM_DT);   /* 15 Hz 一阶高通 */
    uint16_t i, n = s_cap_n, m = 0u, skip;
    uint16_t start;
    float xp = 0.0f, y = 0.0f, yl = 0.0f;
    float sum = 0.0f, sum2 = 0.0f, mn = 0.0f, mx = 0.0f;
    uint16_t zc = 0u;
    int8_t   sp = 0;

    if (n < 20u)
    {
        printf("[CAP] %s: 样本只有 %u 拍，不算\r\n", name, (unsigned)n);
        return;
    }

    start = (s_cap_n < (uint16_t)JK_BUF_N) ? 0u : s_cap_w;

    /* skip：窗口够长才丢收敛段 */
    skip = (n > (uint16_t)(CAP_SETTLE_N + 100u)) ? (uint16_t)CAP_SETTLE_N : 0u;

    for (i = 0u; i < n; i++)
    {
        uint16_t idx = (uint16_t)((start + i) % (uint16_t)JK_BUF_N);
        float v = x[idx] * k;

        if (i == 0u) { y = 0.0f; xp = v; yl = 0.0f; }   /* xp 用首点，不用 0：否则 y1=alpha*v1 是个大瞬态 */

        y = alpha * (y + v - xp);
        /* 2026-11-21 20:00：可选低通，lp_a = 0 表示不滤，与旧行为逐位一致。
         * 只给电流通道用。驱动器电流环纹波在 90~108 Hz，15 Hz 一阶高通在 100 Hz
         * 增益约 1，原样放行，实测四轮电流主频全落在这儿，cN/cP 比值 0.64，
         * 论文 8.9，方向是反的。串一级 20 Hz 一阶低通（a=0.2008 @2 ms）：
         * 7 Hz 保留 94%，100 Hz 衰减到 20%。其它通道还是纯高通，不动。 */
        yl = (lp_a > 0.0f) ? (yl + lp_a * (y - yl)) : y;
        xp = v;

        if (i < skip) continue;             /* 收敛期只推进状态，不进统计 */

        m++;
        if (m == 1u) { mn = v; mx = v; }
        if (v < mn) mn = v;
        if (v > mx) mx = v;

        /* 2026-11-21 修正：原来累加的是 (y - y0)^2，也就是高通输出相邻差分的方差，
         * 不是高通输出本身的方差。论文 Table 3/4 要的是 std(y)。
         * 症状是位置那行能打出"峰峰 35 / 标准差 1540"这种自相矛盾的数。
         * 白噪声为主的通道（电流/力）差分 std ≈ sqrt(2)*std(y)，偏大 41%；
         * 带斜坡的通道（位置/速度）完全失真。 */
        sum  += v;
        sum2 += yl * yl;

        if (m > 1u)
        {
            int8_t sg = (yl > 0.0f) ? (int8_t)1 : ((yl < 0.0f) ? (int8_t)-1 : (int8_t)0);
            if ((sg != 0) && (sp != 0) && (sg != sp)) zc++;
            if (sg != 0) sp = sg;
        }
    }

    {
        float mean = (m > 0u) ? (sum / (float)m) : 0.0f;
        float std  = (m > 0u) ? sqrtf(sum2 / (float)m) : 0.0f;   /* yl 已是零均值 */
        float dur  = (float)m * ADM_DT;
        float freq = ((float)zc * 0.5f) / dur;

        if (lp_a > 0.0f)
            printf("[CAP] %-7s 均值 %+8.2f  峰峰 %8.2f  带通15-20Hz标准差 %7.3f  (%s)\r\n",
                   name, (double)mean, (double)(mx - mn), (double)std, unit);
        else
            printf("[CAP] %-7s 均值 %+8.2f  峰峰 %8.2f  高通15Hz标准差 %7.3f  (%s)\r\n",
                   name, (double)mean, (double)(mx - mn), (double)std, unit);
        printf("[CAP]         f_osc ≈ %5.1f Hz（过零 %u 次 / %.1f s）\r\n",
               (double)freq, (unsigned)zc, (double)dur);
    }
}

#if (APP_JOINT_JERKLIM != 0u)
static void Adm_JerkReport(void);      /* 定义在下面 */
static void Adm_JerkPeakReport(void);  /* 定义在下面 */
#endif

static void Adm_CapReport(void)
{
    printf("[CAP] 振动指标（窗口 %u 拍 = %.1f s @%u Hz）\r\n",
           (unsigned)s_cap_n, (double)((float)s_cap_n * ADM_DT),
           (unsigned)(ADM_ISR_HZ / ADM_SUB));

    if (Dev_Joint_TpdoCurCount() == 0u)
        printf("[CAP]   !! 0x6078 电流帧一帧都没收到，下面电流那行全是 0,别信\r\n");

    /* 顺序按论文 Table 3/4：这里打 位置 / 速度 / 加速度 / F_meas / 电流，
     * jerk 那项由 Adm_JerkReport 单独打。
     * 力那项只能当参考：NJ70 到 19 Hz 就截止，15 Hz 高通之后只剩 15~19 Hz
     * 一条缝，数值比论文小 600 多倍。 */
    {
        /* 窗口内臂到底动了多少：末段 2.8 s 若正好落在静止段，
         * 力/振动标准差会低得离谱，跟另一轮不可比。这一行用来防误判。 */
        uint16_t st = (s_cap_n < (uint16_t)JK_BUF_N) ? 0u : s_cap_w;
        uint16_t i0 = st;
        uint16_t i1 = (uint16_t)((st + s_cap_n + (uint16_t)JK_BUF_N - 1u) % (uint16_t)JK_BUF_N);
        float dpos = s_cap_pos[i1] - s_cap_pos[i0];

        printf("[CAP]   窗口内臂实际位移 %+.0f counts (%+.2f deg)：%s\r\n",
               (double)dpos, (double)(dpos / 1456.36f),
               (fabsf(dpos) > 3000.0f) ? "在动，各通道受推法影响，只能同节奏比"
                                       : "基本静止，可直接当噪声底用");
    }
    Adm_CapStat("位置",   s_cap_pos, 1.0f, "counts",    0.0f);
    Adm_CapStat("速度",   s_cap_vel, 1.0f, "counts/s",  0.0f);
#if (APP_JOINT_JERKLIM != 0u)
    Adm_CapStat("加速度", s_cap_acc, 1.0f, "counts/s^2", 0.0f);
#endif
    Adm_CapStat("F_meas", s_cap_tau, 1.0f, "N.m",      0.0f);
    Adm_CapStat("电流",   s_cap_cur, 1.0f, "‰ 额定",  0.2008f);
    printf("[CAP]   1 rad = 83447 counts；论文 Table 3/4 是这五项 @15 Hz 高通\r\n");
    printf("[CAP]   例外：电流那行额外串了 20 Hz 低通，标签写成「带通15-20Hz」\r\n");
#if (APP_JOINT_JERKLIM != 0u)
    Adm_JerkReport();
    Adm_JerkPeakReport();
#else
    printf("[CAP] jerk 限幅 = 关（APP_JOINT_JERKLIM=0，纯积分 + FC_DELTA_STEP 限斜率）\r\n");
    printf("[CAP]   这一轮是基线：和 =1/=2 比 F_meas / vel_cmd 的高通标准差\r\n");
#endif
}

/* ---------------------------------------------------------------------
 *  [FC] 按拍采样（在 Adm_Solve100 里调，500 Hz）
 *  存的是"力、位置、指令让开量、速度指令"四路同一拍的值，用来量三件事：
 *    1. F_meas 是一条光滑斜坡还是台阶      -> 判粘滑
 *    2. F 变化到 fdb 真正动之间隔多少 ms    -> 真延迟，不用反推
 *    3. 让开量 travel 有没有走完 45 deg     -> 判饱和
 *  抽点与窗口见 app_joint.h 的 FC_LOG_MODE / FC_LOG_DIV。
 * ------------------------------------------------------------------- */
static void Adm_FcLog(float f, int32_t fdb, int32_t err, int32_t tr, int32_t vel)
{
    uint32_t now;
    int32_t  tt;
    uint16_t w;

    if (s_fc_log_frz != 0u) return;

    if (++s_fc_log_div < (uint8_t)FC_LOG_DIV) return;
    s_fc_log_div = 0u;

    now = uwTick;

    if (s_fc_log_tt == 0u)
    {
#if (FC_LOG_MODE == 1u)
        {
            float a = (f < 0.0f) ? -f : f;
            if (a > FC_LOG_TRIG_F)
            {
                uint16_t need = (uint16_t)(FC_LOG_TRIG_MS / (2u * (uint16_t)FC_LOG_DIV));
                if (need == 0u) need = 1u;
                if (++s_fc_log_ct >= need)
                {
                    s_fc_log_tt   = now;
                    s_fc_log_hold = (uint16_t)(1000u / (2u * (uint16_t)FC_LOG_DIV));
                }
            }
            else
            {
                s_fc_log_ct = 0u;
            }
        }
#elif (FC_LOG_MODE == 2u)
        if (((s_fc_log_velp < 0) && (vel >= 0)) ||
            ((s_fc_log_velp > 0) && (vel <= 0)))
        {
            int32_t a = (s_fc_log_velp < 0) ? -s_fc_log_velp : s_fc_log_velp;
            if (a >= (int32_t)FC_LOG_ZC_MIN)
            {
                s_fc_log_tt   = now;
                s_fc_log_hold = (uint16_t)(800u / (2u * (uint16_t)FC_LOG_DIV));
            }
        }
#endif
    }

    s_fc_log_velp = vel;

    tt = (int32_t)(now - s_fc_log_t0);   /* 一律相对启动，回放时再减触发点 */
    tt /= FC_LOG_TU;
    if (tt >  32000) tt =  32000;
    if (tt < -32000) tt = -32000;

    w = s_fc_log_w;
    s_fc_log[w].fdb     = fdb;
    s_fc_log[w].t2      = (int16_t)tt;
    s_fc_log[w].fmeas_m = (int16_t)(f * 1000.0f);
    s_fc_log[w].err4    = (int16_t)(err / 4);
    s_fc_log[w].travel  = tr;
    s_fc_log[w].vel4    = (int16_t)(vel / 4);

    s_fc_log_w = (uint16_t)((w + 1u) % (uint16_t)FC_LOG_N);
    if (s_fc_log_n < (uint16_t)FC_LOG_N) s_fc_log_n++;

    if (s_fc_log_hold != 0u)
    {
        if (--s_fc_log_hold == 0u) s_fc_log_frz = 1u;
    }
}

/* ---------------------------------------------------------------------
 *  [FC] 采样回放
 *  停机一次性打印。一行约 55 字符 @115200 = 4.8 ms，900 行全吐约 4.3 s，
 *  停机后驱动器已失能，这段时间无所谓。列顺序即 Excel 列顺序。
 * ------------------------------------------------------------------- */
static void Adm_FcDump(void)
{
    uint16_t i, n = s_fc_log_n, start;
    int32_t  base;

    if (n == 0u)
    {
        printf("[FC] 采样缓存是空的（力控没跑起来？）\r\n");
        return;
    }

    start = (s_fc_log_n < (uint16_t)FC_LOG_N) ? 0u : s_fc_log_w;
    base  = (s_fc_log_tt != 0u)
            ? (int32_t)(s_fc_log_tt - s_fc_log_t0) / FC_LOG_TU : 0;

    printf("\r\n[FC] ---- 采样回放 %u 行，模式 %u，抽点 1/%u（%u ms 一行）----\r\n",
           (unsigned)n, (unsigned)FC_LOG_MODE, (unsigned)FC_LOG_DIV,
           (unsigned)(2u * (uint16_t)FC_LOG_DIV));
    printf("[FC]  触发后 t_ms 为正、触发前为负；未触发则相对启动\r\n");
    printf("[FC]    t_ms  F_mNm    err      fdb  travel      vel\r\n");

    for (i = 0u; i < n; i++)
    {
        uint16_t idx = (uint16_t)(((uint32_t)start + (uint32_t)i) % (uint32_t)FC_LOG_N);

        printf("[FC] %7ld  %+6.3f  %7ld  %8ld  %6ld  %7ld\r\n",
               (long)(((int32_t)s_fc_log[idx].t2 - base) * FC_LOG_TU),
               (double)((float)s_fc_log[idx].fmeas_m / 1000.0f),
               (long)((int32_t)s_fc_log[idx].err4 * 4),
               (long)s_fc_log[idx].fdb,
               (long)s_fc_log[idx].travel,
               (long)((int32_t)s_fc_log[idx].vel4 * 4));
    }
}


#if (APP_JOINT_JERKLIM != 0u)
/* jerk 限幅自己的统计，单独一个函数 —— 这样 =0 时整块不编译，
 * Adm_CapReport 的振动指标照样能出。 */
static void Adm_JerkReport(void)
{
    printf("[CAP] jerk 限幅：|j|峰 %.0f  |j*|峰 %.0f  |a|峰 %.0f counts/s^2 (上限 %.0f)\r\n",
           (double)s_jk_jpk, (double)s_jk_spk, (double)s_jk_apk, (double)JK_A);
    printf("[CAP] 最紧上界 hi = %+.0f   最宽下界 lo = %+.0f counts/s^3 (Jy %.0f / J %.0f)\r\n",
           (double)s_jk_himin, (double)s_jk_lomax, (double)JK_JY, (double)JK_J);
    if (s_jk_band >= 0.0f)
    {
        printf("[CAP] 带最窄那拍：hi = %+.0f  lo = %+.0f  带宽 %.0f counts/s^3\r\n",
               (double)s_jk_thi, (double)s_jk_tlo, (double)s_jk_band);
        if ((s_jk_thi <= (JK_JY + 1.0f)) && (s_jk_tlo >= (-JK_JY - 1.0f)))
            printf("[CAP] !! 斜线贴在 +-Jy 上 -> cP 的自适应部分没起作用，只剩固定钳位\r\n");
    }
    if (s_jk_spk <= s_jk_himin)
        printf("[CAP] !! |j*| 全程没超过上界 -> 限幅器原样放行，装等于没装\r\n");
    else
        printf("[CAP] 撞上限 %lu 拍 / 撞下限 %lu 拍，共 %lu 拍（%.1f%% 在限幅）\r\n",
               (unsigned long)s_jk_hi, (unsigned long)s_jk_lo, (unsigned long)s_adm_beat,
               (double)(100.0f * (float)(s_jk_hi + s_jk_lo) / (float)((s_adm_beat != 0u) ? s_adm_beat : 1u)));
}

/* j* 峰值定位报表：只在停机后打。 */
static void Adm_JerkPeakReport(void)
{
    const float t3 = ADM_DT * ADM_DT * ADM_DT;
    uint8_t     k;

    printf("\r\n[JKPK] |j*| 峰 %.0f counts/s^3 @ %lu ms（第 %lu 拍）  = J 的 %.1f 倍\r\n",
           (double)s_jk_pkj,
           (unsigned long)(s_jk_pkt * 2u), (unsigned long)s_jk_pkt,
           (double)(s_jk_pkj / ((JK_J > 0.0f) ? JK_J : 1.0f)));
    printf("[JKPK]   环缓冲 %u/%u 拍    折成三阶差分 %.3f counts    J*T^3 = %.3f counts\r\n",
           (unsigned)s_jk_tr_n, (unsigned)JK_TR_N,
           (double)(s_jk_pkj * t3), (double)(JK_J * t3));
    printf("[JKPK]   那一拍：a1 = %+.0f counts/s^2   d* = %+.2f   err_tau = %+.4f N.m   撞%s\r\n",
           (double)s_jk_pka, (double)s_jk_pkd, (double)s_jk_pke,
           (s_jk_pkf == 1u) ? "上界" : ((s_jk_pkf == 2u) ? "下界" : "没撞"));
    printf("[JKPK]    k   travel[counts]      a1[counts/s^2]   err_tau[N.m]   d3(travel)\r\n");
    printf("[JKPK]    k = 0 是峰值本拍；那一行的 d3 就等于 j*T^3，跟上一行报的数字一致\r\n");

    for (k = 0u; k < (uint8_t)JK_TR_N; k++)
    {
        float d3 = 0.0f;

        if (k >= 3u)
        {
            d3 = s_jk_snap_d[k] - 3.0f * s_jk_snap_d[k - 1u]
               + 3.0f * s_jk_snap_d[k - 2u] - s_jk_snap_d[k - 3u];
        }
        printf("[JKPK] %+4d %15.2f %18.0f %+14.4f %13.3f\r\n",
               (int)k - (int)((uint8_t)JK_TR_N),
               (double)s_jk_snap_d[k], (double)s_jk_snap_a[k],
               (double)s_jk_snap_e[k], (double)d3);
    }

    printf("[JKPK] %+4d %15.2f %18.0f %+14.4f %13.3f\r\n",
           0,
           (double)s_jk_pkd, (double)s_jk_pka, (double)s_jk_pke,
           (double)(s_jk_pkd
                    - 3.0f * s_jk_snap_d[(uint8_t)JK_TR_N - 1u]
                    + 3.0f * s_jk_snap_d[(uint8_t)JK_TR_N - 2u]
                    - s_jk_snap_d[(uint8_t)JK_TR_N - 3u]));

    if (s_jk_pkj <= (JK_J * 0.5f))
    {
        printf("[JKPK] 判读：|j*| 峰不到 J 的一半 -> 限幅器全程透明，cN/cP 本来就该没差别\r\n");
    }
    else if ((s_jk_pkj * t3) < 1.0f)
    {
        printf("[JKPK] 判读：三阶差分 < 1 count -> 是物理运动本身超界，真实的接触颤振\r\n");
    }
    else
    {
        printf("[JKPK] 判读：三阶差分 >= 1 count，而 1.9 Hz / 1800 counts 的正弦只要 0.024 counts\r\n");
        printf("[JKPK]       -> j* 被环路里的阶跃污染了，看 err_tau 那一列在哪一拍跳\r\n");
    }
}

#endif   /* APP_JOINT_JERKLIM != 0 */

/* ---------------------------------------------------------------------
 *  500 Hz：导纳递推（TIM3 每 1 ms 进来，第 2 次做一次）
 *  只算"这一拍应该在哪"，不碰 CAN、不碰 SDO。
 * ------------------------------------------------------------------- */
static void Adm_Solve100(void)
{
    float   tau_ext;
    float   delta_vel;
    float   delta_pos;
    float   pos_cmd;
    float   pos_lo;
    float   pos_hi;
    int32_t target;

    s_adm_beat++;

    /* 重力矩在本拍现算，不能读主循环留下的旧值。
     * 一是它只取决于真实姿态，所以用 pos_fdb 不用 pos_cmd，用指令算会把
     * "指令与实际不一致"变成虚假外力灌进环里；
     * 二是以前这行在 40 ms 主节拍里，ISR 500 Hz 读到的值最多滞后 40 ms，
     * 臂快速运动时那段重力矩差就当成外力了。现在每拍自己算。
     * 代价是 cosf + sinf 各一次软件浮点，Cortex-M3 几 us，500 Hz 下 1~2% CPU。 */
    s_adm_tau_grav = App_Joint_GetGravityTorque(s_adm_pos_fdb);

    /* 外力矩 = 传感器读数 - 该姿态下的重力矩，静止时应≈0 */
    tau_ext = (torque - s_adm_tau_grav) * ADM_TAU_SIGN;

    /* 静态保持自检：把外力矩强行当 0，delta 恒 0，目标完全静止 */
    if (s_adm_hold != 0u)
    {
        s_adm_delta_vel = 0.0f;
        s_adm_delta_pos = 0.0f;
        tau_ext = 0.0f;
    }

    /* ---- 力控：力误差 -> 二阶导纳递推（M/B/K 见头文件第四节）----
     * 稳态 tau_out = F_cmd，与挡块装在哪儿无关（推导见头文件第四节）。
     * 顶住挡块时 tau_ext 就是关节输出力矩，指令 1 N.m 就代表真的出 1 N.m。 */
    if (s_adm_hold != 0u)
    {
        /* 静态自检：积分器必须冻在 0，否则 F_cmd 一非零目标就跑了，
         * "钉死看驱动器报不报错"这条自检就废了。KEY1 那边也拦了一道。 */
        s_fc_delta_pos  = 0.0f;
        s_fc_delta_prev = 0.0f;
#if (APP_JOINT_JERKLIM != 0u)
        /* 式(28) 的状态是上三拍的 q-pd，初值取当前 d，不能写 0：
         * 写 0 等于宣称"前三拍指令都停在 pos_ref"，第一拍就成了一次阶跃。
         * 这里 d 刚被清 0，数值上仍是 0，写法上保证三点与积分器同源。 */
        s_jk_d1 = s_fc_delta_pos;
        s_jk_d2 = s_fc_delta_pos;
        s_jk_d3 = s_fc_delta_pos;
#endif
        s_fc_tau_meas  = 0.0f;
        delta_vel      = 0.0f;
        delta_pos      = 0.0f;
        pos_cmd        = (float)s_adm_pos_ref;
    }
    else
    {
        float tau_out;      /* 臂实际输出力矩 [N.m] = -tau_ext */
        float err_tau;      /* 力误差 = 期望输出 - 实际输出 [N.m] */
        float delta_next;   /* 累加后的位置偏移 [counts] */
#if (FC_RAMP_EN != 0u)
        float pd_step;      /* 本拍 pos_ref 的增量 [counts]，导纳递推要用 */
#endif
#if (APP_JOINT_JERKLIM == 0u)
        float jump;         /* 本拍指令变化量，限斜率用 [counts] */
#endif

        /* tau_ext 是外界施加在关节上的力矩。臂往 +dir 顶挡块时，挡块反推回来
         * 方向相反，tau_ext 和臂出力符号相反。力控要控的是臂出了多大力，先翻回来：
         *     臂输出 tau_out = -tau_ext
         * 自由空间 tau_out ≈ 0，F_cmd=+1 -> err=+1 -> 往正方向走；
         * 顶住挡块 tau_out = +1 -> err=0 -> 停在该力上。
         * 拿 tau_ext 直接做误差就是正反馈，越顶力越大，一直到保护停机。
         * 11-07 日志：F_cmd=+1.0，tau_ext 从 -0.04 一路掉到 -3.27。 */
        tau_out = -tau_ext;

        /* 期望出力直接进误差，不做钳位：
         *     err_tau = F_cmd - tau_out
         * KEY1 设多少就是多少，挡块出不了 F_cmd 时 err 恒正、指令一直往前攒。
         * 兜底靠两道：FC_TAU_MAX(8.0 N.m) 实测停机线、FC_NO_CT_CNT(41.2 deg)
         * 位移保护。 */
        err_tau = s_fc_tau_cmd - tau_out;

        /* ---- 零漂门控：既没指令、也没外力时冻结积分 ----
         * 重力模型是八点拟合出来的，残余误差实测本工况 +0.015 N.m
         * （模型 tau_grav=+0.0269，传感器只有 +0.0120）。
         * 这点残差让 e_F 恒正，积分器就一直往前爬：
         * 2026-11-19 实测 F_cmd=0 时 22 s 涨 116 counts（0.08 deg），
         * 轮 2 是 26 s 涨 72 counts。PP 下看不出来，PV 下臂会真的跟着走。
         * 门限 0.05 N.m 比残差大一个量级，正常受力 / 有人推臂时都不触发。 */
        /* 2026-11-21：真实残余要在死区之前记下来。
         * s_fc_tau_meas 喂 [CAP] 的 F_meas 通道、[FC] 回放和倒退统计；
         * 放到死区后面会被一起削成 0，[CAP] 的 F_meas 15 Hz std 就永远贴着 0，
         * 本轮 cP 0.004 / cN 0.006 就是这么来的假象，NJ70 滤波前是 0.0136 / 0.0269。
         * 这一列没了，Table 3/4 的力判据也就失效了。 */
        s_fc_tau_meas = tau_out;

        if ((s_fc_tau_cmd < 0.05f) && (s_fc_tau_cmd > -0.05f))
        {
            /* 减法死区：只把超出 FC_TAU_DZ 的那部分送进积分器。
             * 旧版是 |tau|<0.05 才清 0，门限上一抖就从 0 跳到
             * 0.05/B = 7143 counts/s，松手后是一顿一顿地窜。
             * 2026-11-21 19:47：FC_TAU_DZ = 0，下面三个分支退化 —— tau_out 非 0
             * 就原样进积分器，只有恰好 0 才走最后的 else。18:00 那版 0.25 的
             * 理由（"臂一运动就出 0.14~0.25 偏置"）已被实测否定：实验二匀速
             * 800 counts/s 时 F_meas 只有 -0.01。详见 app_joint.h 同宏注释。 */
            if (tau_out >  FC_TAU_DZ)
            {
                tau_out -= FC_TAU_DZ;
            }
            else if (tau_out < -FC_TAU_DZ)
            {
                tau_out += FC_TAU_DZ;
            }
            else
            {
                /* 只有 tau_out 恰好 == 0 才进得来（FC_TAU_DZ=0 时形同虚设，
                 * 保留以备重新启用死区）。作用：令 d2 = d1，速度当拍归零。
                 * 二阶递推在 f=0 时仍按 ~1.984*d1 - 0.984*d2 走，时间常数
                 * M/B = 0.125 s，v=20000 counts/s 时滑约 2500 counts(1.7 deg)。 */
                tau_out = 0.0f;
                s_fc_delta_prev = s_fc_delta_pos;
            }
            err_tau = s_fc_tau_cmd - tau_out;
        }

        /* ---- 二阶导纳，后向欧拉离散（K 非零的通式，K = 0 时退化成纯积分）
         *     q*_k = [(2M + BT)*d1 - M*d2 + T^2*f] / (M + BT + K*T^2)
         * d1/d2 取上两拍实际发出去的偏移，也就是限幅之后的值，f = err_tau。
         * K=0 时稳态速度 v = f/B；这一支只是把 M/B/K 换成论文值，
         * 不是另起一套控制。M 把"速度 = f/B"改成"加速度 = (f - B*速度 - K*位移)/M"：
         * 力噪声不再直接变成速度噪声，jerk 从 8.5e7 掉到 8.4e5。 */
#if (FC_RAMP_EN != 0u)
        /* ---- 实验二：pd 斜坡 ----
         * FC_RAMP_DELAY_MS 之后 pos_ref 以 0.573 deg/s 往前走。
         * pd_step 必须是这一拍 pos_ref 实际挪的量：下面的递推把它当 pd 的导数用，
         * 差一拍就等于每拍灌一个假冲量。 */
        pd_step = 0.0f;
        if (s_fc_ramp_tick < (uint16_t)(FC_RAMP_DELAY_MS / 2u))
        {
            s_fc_ramp_tick++;
            s_fc_ramp_ref = (float)s_adm_pos_ref;   /* hold while waiting */
        }
        else
        {
            s_fc_ramp_ref += (float)FC_RAMP_DIR * FC_RAMP_STEP;
            s_adm_pos_ref  = (int32_t)s_fc_ramp_ref;
            pd_step        = (float)FC_RAMP_DIR * FC_RAMP_STEP;
        }
#endif

        {
            /* K 进式 (3.2) 的分母。把论文的
             *     M q'' + B q' + K(q - pd) = f
             * 按 d = q - pd 离散，阻尼项用后向差分：
             *     d_k = [(2M+BT)*d1 - M*d2 - B*T*s + T^2*f] / (M + BT + K*T^2)
             * s = pd_k - pd_{k-1}，单位 counts/拍。
             *
             * -B*T*s 这一项不能省。它的稳态是
             *     K*d = f - B*v            (v = s / T)
             * 正好就是论文的 B*qdot + K(q-pd) = f。省了以后 pd 冻在 t = 0，
             * 斜坡只顾自己走 pos_ref，没东西拖着指令一起动。11-21 日志：39 s 里
             * travel 跑到 -31816，cmd 只动了 -886，力一直是 0，实验二压根没开始。
             * s = 0 时这个式子退化成 K = 0 那一支。 */
            float den = FC_MASS_M + FC_MASS_B * ADM_DT + FC_K_STIFF * ADM_DT * ADM_DT;
            float acc;

            acc = (2.0f * FC_MASS_M + FC_MASS_B * ADM_DT) * s_fc_delta_pos
                  - FC_MASS_M * s_fc_delta_prev;
#if (FC_RAMP_EN != 0u)
            acc -= FC_MASS_B * ADM_DT * pd_step;
#endif
            delta_next = (acc + ADM_DT * ADM_DT * err_tau) / den;
        }

        /* 递推已经用完 d1/d2，先把历史滚动一格；s_fc_delta_pos 在下面才更新 */
        s_fc_delta_prev = s_fc_delta_pos;

#if (APP_JOINT_JERKLIM != 0u)
        /* ---- 论文式 (28)：积分结果先当"想去的地方"，再被 jerk 投影拦一道 ----
         * 没咬住时和上一行完全等价（q_k = q*_k），咬住时 q 走在投影边界上。
         * 这一道管的是指令平滑度，不是力的大小，力环增益一点没变。 */
        s_jk_ebuf = err_tau;      /* 诊断：err_tau 的阶跃就是 j* 的炸药 */
        delta_next = Adm_JerkLimit(delta_next);
        s_fc_delta_pos = delta_next;
#else
        /* ---- 限斜率：F_cmd 换挡、二阶递推都不能变成单拍大跳 ----
         * PP 模式每拍给一个绝对目标点，跳太远驱动器要重新规划，实测会顶出
         * 超调（原设计上限 26 counts，这里取 24 留 8% 余量）。 */
        jump = delta_next - s_fc_delta_pos;
        if (jump >  FC_DELTA_STEP) delta_next = s_fc_delta_pos + FC_DELTA_STEP;
        if (jump < -FC_DELTA_STEP) delta_next = s_fc_delta_pos - FC_DELTA_STEP;

        s_fc_delta_pos = delta_next;
#endif

        delta_vel = 0.0f;
        delta_pos = delta_next;
        pos_cmd   = (float)s_adm_pos_ref + delta_next;
    }

    /* 软限位相对启动位置，纯粹钳位 */
    pos_lo = (float)(s_adm_pos_home - ADM_LIMIT_CNT);
    pos_hi = (float)(s_adm_pos_home + ADM_LIMIT_CNT);
    if (pos_cmd > pos_hi)
    {
        pos_cmd   = pos_hi;
        delta_pos = pos_hi - (float)s_adm_pos_ref;
        if (delta_vel > 0.0f) delta_vel = 0.0f;
    }
    if (pos_cmd < pos_lo)
    {
        pos_cmd   = pos_lo;
        delta_pos = pos_lo - (float)s_adm_pos_ref;
        if (delta_vel < 0.0f) delta_vel = 0.0f;
    }

    /* 软限位上面对 pos_cmd 钳过位之后，积分器状态也要跟着回退，
     * 否则 s_fc_delta_pos 会继续累加(windup)，反向时要先"还债"才动。
     * 正常拍 delta_pos 就等于 s_fc_delta_pos，这一步是幂等的。 */
    if (s_adm_hold == 0u)
    {
#if (APP_JOINT_JERKLIM != 0u)
        /* 软限位钳了 pos_cmd 之后，限幅器的三个历史点也得跟着落回同一点，
         * 否则下一拍拿钳位前的旧值算 v/a/j，会立刻顶出一个反向大 jerk。 */
        if (s_jk_d1 != delta_pos)
        {
            s_jk_d1 = delta_pos;
            s_jk_d2 = delta_pos;
            s_jk_d3 = delta_pos;
        }
#endif
        s_fc_delta_pos = delta_pos;
    }

    s_adm_delta_pos = delta_pos;
    s_adm_delta_vel = delta_vel;
    s_adm_pos_cmd   = pos_cmd;

    /* 目标就是 pos_cmd。超前补偿 tgt = cmd + v*LEAD 实测在 PP 下无效：
     * 驱动器拿到新点从当前位置重新规划，超前的部分兑现不了，只会 1:1 加进
     * err 变成顶力，整块删掉了。 */
    s_adm_pos_tgt = pos_cmd;
    target = (int32_t)pos_cmd;

#if (APP_JOINT_PVFC != 0u)
    /* ---- PV：把位置目标翻译成速度指令，两种来源见 PVFC_VEL_SRC ----
     * 0：vel = KP * (pos_cmd - pos_fdb)，推导见 app_joint.h 四之二。
     *    顶死时 pos_cmd 领先 pos_fdb -> 速度非零 -> 速度环出力 -> 力维持；
     *    力超了 err 变负 -> 速度减小。负反馈闭合在我们的力环上。
     *    代价：err 会累积，12-09 实验二实测从 1.67 涨到 967 counts。
     * 1：vel = d(pos_cmd)/dt，论文用法。顶死时增量由力定，不累积。
     *    2026-11-21 试过差分不可用，那是 FC_RAMP_EN=0 的老代码：pd 不涨，
     *    delta 被 K 拉平，差分确实接近 0。补了 -B*T*pd_step 之后 pd 拖着 q
     *    走，顶死时 q 每拍涨 6 counts，这条理由已经不成立。
     * hold（静态自检）期强制 0：PV 下 vel=0 就没有保持力矩，自检前提不成立。 */
    {
        float dv;
        float vv;

#if (PVFC_VEL_SRC == 0u)
        /* 老法：位置误差当速度指令。顶死时 err 会累积，是 windup 的来源。 */
        dv = pos_cmd - (float)s_adm_pos_fdb;
        if (s_adm_hold != 0u) dv = 0.0f;
        vv = dv * PVFC_KP_SERVO;
#else
        /* 新法：论文结构，对限幅后的 pos_cmd 求导，实测位置不参与。
         * 顶死时增量由力定，不随 err 累积。prev 无论 hold 与否都要更新，
         * 否则退出 hold 那一拍会拿旧值算出一个大跳。 */
        dv = pos_cmd - s_pvfc_cmd_prev;
        s_pvfc_cmd_prev = pos_cmd;
        if (s_adm_hold != 0u) dv = 0.0f;
        vv = dv * (1.0f / ADM_DT);
#endif
        if (vv >  PVFC_VEL_MAX) vv =  PVFC_VEL_MAX;
        if (vv < -PVFC_VEL_MAX) vv = -PVFC_VEL_MAX;

        s_pvfc_vel = vv;
        if (vv < 0.0f) { if (-vv > s_pvfc_vel_pk) s_pvfc_vel_pk = -vv; }
        else           { if ( vv > s_pvfc_vel_pk) s_pvfc_vel_pk =  vv; }

        s_pvfc_seq++;          /* 发帧计数，ISR 紧跟其后发 RPDO */
    }
#endif

    Adm_Capture();             /* 500 Hz 存 RAM，停机统一算，运行期不打印 */

    /* ---- 波形缓存也在这里存（2026-12-11）----
     * 原来在 App_Joint_Adm_Task 里存，被 ADM_STR_MS=40 ms 的节流卡成 25 Hz：
     * 1.7 Hz 一周期只有 2.9 个点，周期量不准。
     * 这里每拍都是刚算完的值，pos_cmd / vel / F_meas 同一时刻。 */
    Adm_FcLog(s_fc_tau_meas,
              s_adm_pos_fdb,
              (int32_t)pos_cmd - s_adm_pos_fdb,
              (int32_t)pos_cmd - s_adm_pos_ref,
              (int32_t)s_pvfc_vel);

    /* 峰值，纯测量。单拍跳变上限见 App_Joint_Adm_Stop() 的打印 */
    {
        int32_t j = target - s_adm_tgt_prev;
        int32_t e = target - s_adm_pos_fdb;
        if (j < 0) j = -j;
        if (e < 0) e = -e;
        if (j > s_adm_jump_pk) s_adm_jump_pk = j;
        if (e > s_adm_err_pk)
        {
            s_adm_err_pk = e;
#if (APP_JOINT_PVFC != 0u)
            s_adm_vel_at_pk = (int32_t)s_pvfc_vel;
#else
            s_adm_vel_at_pk = (int32_t)delta_vel;
#endif
        }
        s_adm_tgt_prev = target;
    }

    /* ---- travel 倒退检测 ----
     * tr 用 pos_cmd - pos_ref，跟回放表 travel 列是同一个量。
     * 注意：手推往返时 tr 本来就会双向走，反向那半程都计入"倒退"；
     * 顶到 ±45 deg 软限位（±65536 counts）后松手/反向，tr 从 65536 掉下来
     * 也会被记成一整段（可达 13 万 counts），那是限位钳位不是粘滑。 */
    {
        float tr = pos_cmd - (float)s_adm_pos_ref;
        float d  = tr - s_back_prev;

        if ((s_adm_run != 0u) && (s_adm_hold == 0u))
        {
            if (d < -0.5f)
            {
                s_back_beat++;
                s_back_run += (int32_t)(-d);
            }
            else if (s_back_run > 0)
            {
                /* 这一段倒退结束（这一拍开始往前走或站住了） */
                s_back_evt++;
                if (s_back_run > s_back_max)
                {
                    s_back_max   = s_back_run;
                    s_back_max_t = (uint32_t)(uwTick - s_adm_run_t0);
                    s_back_max_f = s_fc_tau_meas;
                }
                if      (s_back_run >= 100) s_back_big++;
                else if (s_back_run >= 20)  s_back_mid++;
                else if (s_back_run >= 3)   s_back_sml++;
                s_back_run = 0;
            }
        }
        s_back_prev = tr;
    }
}

/* =====================================================================
 *  四之四、响应延迟测试（APP_JOINT_LAT = 1）
 *
 *  启动流程跑完（使能、PV、0x60FF=0、TPDO/RPDO 通）后不进递推，
 *  由 1 kHz 拍号自己走时序：静置 -> 0x60FF 阶跃 -> 回 0 -> 反向。
 *
 *  起点是发帧那一拍：这一拍里改 s_pvfc_vel，紧跟着 RPDO 发出去。
 *  终点是 0x6078 电流首次偏离基线、0x6064 位置首次偏离 LAT_POS_THR。
 *  拍号就是 ms；反馈本身 2 ms 一帧，测出来的分辨率也就 2 ms。
 * ===================================================================== */
#if (APP_JOINT_LAT != 0u)

static volatile struct
{
    int32_t fdb;
    int16_t cur;
    int16_t pad;
    int32_t cmd;                     /* 这一拍的 0x60FF 指令 counts/s */
} s_lat_log[LAT_WIN_POST + 1u];      /* 最后一轮的逐拍窗口 */

static uint16_t s_lat_tick   = 0u;   /* 进 RUN 后的拍号 [ms] */
static uint8_t  s_lat_round  = 0u;   /* 当前轮 */
static uint8_t  s_lat_inj    = 0u;   /* 本轮已注入 */
static volatile uint8_t s_lat_done = 0u;
static uint8_t  s_lat_rep    = 0u;
static uint16_t s_lat_tstep  = 0u;   /* 注入拍号 */
static int32_t  s_lat_pbase  = 0;    /* 注入时的位置 */
static int16_t  s_lat_cbase  = 0;    /* 电流基线 [permil] */
static int16_t  s_lat_cthr   = 0;    /* 电流阈值 +- [permil] */
static float    s_lat_csum   = 0.0f;
static float    s_lat_csum2  = 0.0f;
static uint16_t s_lat_bn     = 0u;
static volatile int16_t s_lat_tcur[LAT_ROUNDS];
static volatile int16_t s_lat_tpos[LAT_ROUNDS];
static volatile int16_t s_lat_rbase[LAT_ROUNDS];
static volatile int16_t s_lat_rthr[LAT_ROUNDS];
static int16_t s_lat_cbuf[LAT_BASE_N];

/* 小数组取中位数，n <= LAT_BASE_N；用拷贝排序，不改原缓冲 */
static float Adm_Lat_Med(const int16_t *a, uint16_t n)
{
    int16_t  v[LAT_BASE_N];
    uint16_t i;
    uint16_t j;
    int16_t  k;

    if (n == 0u) return 0.0f;
    for (i = 0u; i < n; i++) v[i] = a[i];
    for (i = 1u; i < n; i++)
    {
        k = v[i];
        j = i;
        while ((j > 0u) && (v[j - 1u] > k))
        {
            v[j] = v[j - 1u];
            j--;
        }
        v[j] = k;
    }
    if ((n & 1u) != 0u) return (float)v[n / 2u];
    return 0.5f * ((float)v[n / 2u - 1u] + (float)v[n / 2u]);
}

static void Adm_Lat_Reset(void)
{
    uint8_t i;

    s_lat_tick  = 0u;
    s_lat_round = 0u;
    s_lat_inj   = 0u;
    s_lat_done  = 0u;
    s_lat_rep   = 0u;
    s_lat_tstep = 0u;
    s_lat_pbase = 0;
    s_lat_cbase = 0;
    s_lat_cthr  = 0;
    s_lat_csum  = 0.0f;
    s_lat_csum2 = 0.0f;
    s_lat_bn    = 0u;
    for (i = 0u; i < LAT_ROUNDS; i++)
    {
        s_lat_tcur[i]  = -1;
        s_lat_tpos[i]  = -1;
        s_lat_rbase[i] = 0;
        s_lat_rthr[i]  = 0;
    }
}

/* 每 1 kHz 进一次。beat = 1 表示这一拍同时是 500 Hz 的发帧拍 */
static void Adm_Lat_Tick(uint8_t beat)
{
    uint16_t t;
    uint16_t local;
    int32_t  cur;
    uint8_t  r;

    if (s_lat_done != 0u) return;

    t = s_lat_tick;
    s_lat_tick = (uint16_t)(t + 1u);

    /* 过了一轮的边界就进下一轮，基线重新攒 */
    while ((s_lat_round < LAT_ROUNDS) &&
           (t >= (uint32_t)LAT_SETTLE_MS +
                 ((uint32_t)s_lat_round + 1u) * (uint32_t)LAT_RD_MS))
    {
        s_lat_round++;
        s_lat_inj   = 0u;
        s_lat_csum  = 0.0f;
        s_lat_csum2 = 0.0f;
        s_lat_bn    = 0u;
    }
    if (s_lat_round >= LAT_ROUNDS)
    {
        s_lat_done = 1u;
        if (beat != 0u) s_pvfc_vel = 0.0f;
        return;
    }

    if (t < LAT_SETTLE_MS)
    {
        if (beat != 0u) s_pvfc_vel = 0.0f;
        return;
    }

    r = s_lat_round;
    local = (uint16_t)(t - ((uint32_t)LAT_SETTLE_MS + (uint32_t)r * (uint32_t)LAT_RD_MS));
    cur = (int32_t)Dev_Joint_TpdoGetCur();

    if (s_lat_inj == 0u)
    {
        if (local < LAT_PRE_MS)
        {
            /* 静止段，末尾 LAT_BASE_N 拍采电流基线（只采发帧拍，
             * 0x6078 本来就是 2 ms 一帧，采 1 ms 只是重复同一个值） */
            if (beat != 0u) s_pvfc_vel = 0.0f;
            if (local >= (uint16_t)(LAT_PRE_MS - LAT_BASE_N))
            {
                if (beat != 0u)
                {
                    if (s_lat_bn < LAT_BASE_N) s_lat_cbuf[s_lat_bn] = (int16_t)cur;
                    s_lat_bn++;
                }
            }
            return;
        }

        /* 注入只在发帧拍做，拍号才跟帧对齐 */
        if (beat == 0u) return;
        {
            float mean;
            float sig;
            int32_t thr;
            int16_t dev[LAT_BASE_N];
            uint16_t n;
            uint16_t i;
            int32_t  d1;

            /* 基线用中位数 + MAD：均值/方差被一个尖峰污染，阈值就会被顶到
             * 比阶跃本身还高，整轮永远不触发（12-16 第 7 轮 105 ms 就是这个） */
            n = (s_lat_bn <= LAT_BASE_N) ? s_lat_bn : LAT_BASE_N;
            mean = Adm_Lat_Med(s_lat_cbuf, n);
            for (i = 0u; i < n; i++)
            {
                d1 = (int32_t)s_lat_cbuf[i] - (int32_t)mean;
                if (d1 < 0) d1 = -d1;
                dev[i] = (int16_t)d1;
            }
            sig = 1.4826f * Adm_Lat_Med(dev, n);
            thr = (int32_t)(4.0f * sig + 2.0f);
            if (thr < 20)  thr = 20;
            if (thr > 250) thr = 250;

            s_lat_cbase = (int16_t)mean;
            s_lat_cthr  = (int16_t)thr;
            s_lat_rbase[r] = (int16_t)mean;
            s_lat_rthr[r]  = (int16_t)thr;
            s_lat_pbase = s_adm_pos_fdb;
            s_lat_tstep = t;
            s_lat_inj   = 1u;
            s_pvfc_vel  = ((r & 1u) != 0u) ? (-LAT_VEL) : (LAT_VEL);

            s_lat_log[0].fdb = s_adm_pos_fdb;
            s_lat_log[0].cur = (int16_t)cur;
            s_lat_log[0].cmd = (int32_t)s_pvfc_vel;
        }
        return;
    }

    {
        int16_t d = (int16_t)(t - s_lat_tstep);
        int32_t dc;
        int32_t df;

        if ((beat != 0u) && (d >= (int16_t)LAT_STEP_MS)) s_pvfc_vel = 0.0f;

        if ((d >= 0) && (d <= (int16_t)LAT_WIN_POST))
        {
            s_lat_log[d].fdb = s_adm_pos_fdb;
            s_lat_log[d].cur = (int16_t)cur;
            s_lat_log[d].cmd = (int32_t)s_pvfc_vel;
        }

        if (d <= 0) return;

        if (s_lat_tcur[r] < 0)
        {
            dc = cur - (int32_t)s_lat_cbase;
            if (dc < 0) dc = -dc;
            if (dc >= (int32_t)s_lat_cthr) s_lat_tcur[r] = d;
        }
        if (s_lat_tpos[r] < 0)
        {
            df = s_adm_pos_fdb - s_lat_pbase;
            if (df < 0) df = -df;
            if (df >= (int32_t)LAT_POS_THR) s_lat_tpos[r] = d;
        }
    }
}

static void Adm_Lat_Report(void)
{
    uint8_t i;
    float   sc = 0.0f;
    float   sp = 0.0f;
    uint8_t nc = 0u;
    uint8_t np = 0u;

    printf("\r\n[LAT] ---- 响应延迟：0x60FF 阶跃 %.0f counts/s (%.1f deg/s)，%u 轮 ----\r\n",
           (double)LAT_VEL, (double)COUNT_TO_DEG((int32_t)LAT_VEL), (unsigned)LAT_ROUNDS);
    printf("[LAT]   t_cur = 0x6078 电流首次偏离基线（阈值 4*sigma+2，限 20~250 permil）\r\n");
    printf("[LAT]   t_pos = 0x6064 位置首次偏离 %d counts\r\n", (int)LAT_POS_THR);
    printf("[LAT]   轮  方向   t_cur(ms)   t_pos(ms)   base   thr\r\n");
    for (i = 0u; i < LAT_ROUNDS; i++)
    {
        printf("[LAT]   %u    %s     %6d      %6d   %5d  %4d\r\n",
               (unsigned)(i + 1u), ((i & 1u) != 0u) ? "-" : "+",
               (int)s_lat_tcur[i], (int)s_lat_tpos[i],
               (int)s_lat_rbase[i], (int)s_lat_rthr[i]);
        if (s_lat_tcur[i] >= 0) nc++;
        if (s_lat_tpos[i] >= 0) np++;
    }
    {
        int16_t sc2[LAT_ROUNDS];
        int16_t sp2[LAT_ROUNDS];
        uint8_t j;
        uint8_t a = 0u;
        uint8_t b = 0u;
        for (j = 0u; j < LAT_ROUNDS; j++)
        {
            if (s_lat_tcur[j] >= 0) sc2[a++] = s_lat_tcur[j];
            if (s_lat_tpos[j] >= 0) sp2[b++] = s_lat_tpos[j];
        }
        sc = Adm_Lat_Med(sc2, a);
        sp = Adm_Lat_Med(sp2, b);
    }
    printf("[LAT]   有效轮中位数：t_cur %.1f ms（%u 轮），t_pos %.1f ms（%u 轮）\r\n",
           (double)sc, (unsigned)nc, (double)sp, (unsigned)np);
    printf("[LAT]   末轮电流基线 %+d permil，阈值 +-%d permil\r\n",
           (int)s_lat_cbase, (int)s_lat_cthr);
    printf("[LAT]   末轮逐拍：d=注入后 ms；dpos 相对注入时位置\r\n");
    printf("[LAT]     d      fdb    dpos    cur\r\n");
    for (i = 0u; i <= LAT_WIN_POST; i++)
    {
        printf("[LAT]   %3u  %8ld  %+6ld  %5d\r\n",
               (unsigned)i, (long)s_lat_log[i].fdb,
               (long)(s_lat_log[i].fdb - s_lat_pbase),
               (int)s_lat_log[i].cur);
    }
    printf("[LAT] 末轮 CSV（1 ms 原始行，重复值是 TPDO 2 ms 一帧的保持）：\r\n");
    printf("LATCSV,d,cmd,fdb,cur\r\n");
    for (i = 0u; i <= LAT_WIN_POST; i++)
    {
        printf("LATCSV,%u,%ld,%ld,%d\r\n",
               (unsigned)i, (long)s_lat_log[i].cmd,
               (long)s_lat_log[i].fdb, (int)s_lat_log[i].cur);
    }
    printf("[LAT] 测完按 KEY0 停机\r\n");
}

static void Adm_Lat_Task(void)
{
    if ((s_lat_done != 0u) && (s_lat_rep == 0u))
    {
        s_lat_rep = 1u;
        Adm_Lat_Report();
    }
}

#endif   /* APP_JOINT_LAT != 0 */

/* =====================================================================
 *  四之五、扫频测试（APP_JOINT_SWEEP = 1，通道由 SWEEP_CH_PT 选）
 *
 *  不走力环递推。启动流程跑完（使能 / 模式 / TPDO + RPDO 通）后，按频点表
 *  开正弦，绕过 Kp=60、导纳递推、jerk 限幅和软限位：
 *    SWEEP_CH_PT = 0（PV）：s_pvfc_vel -> RPDO 0x60FF 速度指令
 *        输入 0x60FF 速度指令 -> 输出 0x6064 位置、0x6078 电流
 *    SWEEP_CH_PT = 1（PT）：s_sw_tau -> RPDO 0x6071 力矩指令（模式 4）
 *        输入 0x6071 力矩指令 -> 输出 0x6078 电流、0x6064 位置
 *        ±30 permil ≈ ±0.94 N.m < 减速器静摩擦 3.1~3.2 N.m，臂不动；
 *        NJ70 在减速器后读不到被静摩擦吃掉的力矩，所以输出看 0x6078。
 *
 *  每个频点：先静置 SWEEP_REST_MS，再采 SWEEP_CAP_MS。采样窗里 500 Hz
 *  每拍发 A*sin(2*pi*f*j*T)，同一拍把位置、电流与 sin/cos 相乘累加，
 *  窗末结算基波幅值、相位（相对速度正弦，+ = 超前）、窗内直流和电流
 *  三次谐波（摩擦是方波，三次谐波/基波约 1/3；惯性主导时接近 0）。
 *
 *  时间轴（拍号 @500 Hz，从 RUN 起）：
 *      [0, SWEEP_WAIT_N)      等待，速度 0，顺便取电流基线
 *      之后每 (REST_N+CAP_N) 拍一个频点：前 REST_N 拍速度 0，后 CAP_N 拍正弦
 *      idx >= SWEEP_NF        跑完，速度 0，等主循环收尾（Task 看到 fin==NF 停）
 *
 *  相位基准：用发出去的 sin(2*pi*f*j*T) 本身，不用 uwTick；位置取的是
 *  该拍 TPDO 缓存的最新帧，TPDO 帧与 500 Hz 拍不同步这件事本身也计入相位。
 * ===================================================================== */
#if (APP_JOINT_SWEEP != 0u)

static const float s_sw_f[SWEEP_NF] = SWEEP_FREQ_LIST;
#if (SWEEP_CH_PT != 0u)
static const float s_sw_a[SWEEP_NF] = SWEEP_TAU_LIST;   /* PT: 力矩幅值 [permil] */
#else
static const float s_sw_a[SWEEP_NF] = SWEEP_VEL_LIST;   /* PV: 速度幅值 [counts/s] */
#endif

static uint32_t s_sw_t      = 0u;    /* RUN 之后过了几拍 @500 Hz */
static uint8_t  s_sw_fin    = 0u;    /* 已采完的频点数 0..SWEEP_NF */
static uint8_t  s_sw_fault  = 0u;    /* 0 无 / 1 位置越限 / 2 电流越限 */
static int32_t  s_sw_pkpos  = 0;     /* |pos - pos_ref| 峰值 [counts] */
static int16_t  s_sw_pkcur  = 0;     /* |cur - 电流基线| 峰值 [permil] */
static int32_t  s_sw_b0sum  = 0;     /* 等待段电流累加，算基线 */
static uint16_t s_sw_b0n    = 0u;
static float    s_sw_cur0   = 0.0f;  /* 电流基线 [permil] = 等待段平均 */
static uint32_t s_sw_live_t = 0u;    /* 进度打印计时 */
#if (SWEEP_CH_PT != 0u)
static volatile int16_t s_sw_tau = 0; /* PT：当前拍力矩指令 [permil]，ISR 写主循环读 */
static volatile int16_t s_sw_tpk = 0; /* PT：力矩指令 |峰值| [permil] */
#endif

/* 一个采样窗的正交和：j==0 清 0，j==SWEEP_CAP_N-1 结算 */
static float s_sw_ps, s_sw_pc;       /* 位置: sum(p*sin), sum(p*cos) */
static float s_sw_is, s_sw_ic;       /* 电流: sum(i*sin), sum(i*cos) */
static float s_sw_i3s, s_sw_i3c;     /* 电流三次谐波: sum(i*sin3), sum(i*cos3) */
static float s_sw_p0, s_sw_i0;       /* sum(p), sum(i) -> 窗内直流均值 */

/* 每频点结算结果，停机打表 */
static float s_sw_pa[SWEEP_NF];      /* 位置基波幅值 [counts] */
static float s_sw_pp[SWEEP_NF];      /* 位置相位 [deg]，相对速度正弦，+ = 超前 */
static float s_sw_pm[SWEEP_NF];      /* 位置直流 [counts] */
static float s_sw_ca[SWEEP_NF];      /* 电流基波幅值 [permil] */
static float s_sw_cp[SWEEP_NF];      /* 电流相位 [deg]，相对速度正弦 */
static float s_sw_c3[SWEEP_NF];      /* 电流三次谐波幅值 [permil] */
static float s_sw_cm[SWEEP_NF];      /* 电流直流 [permil] */
static int32_t s_sw_plim[SWEEP_NF];  /* 每点位置限值 [counts] = 2*theta + 5 deg = A/(pi*f) + margin */
static int16_t s_sw_cpk[SWEEP_NF];   /* 每点 |cur - 基线| 峰值 [permil] */

/* 原始反馈波形（PC 端画图用）：采样窗里每 SWEEP_RAW_DIV 拍存 1 点（250 Hz），
 * 4 s 窗 1000 点；6 KB RAM。j 不存，索引 i 对应拍号 j = i*SWEEP_RAW_DIV。
 * 每完成一点，Task 在下一频点的静置段里整段吐成 RAWCSV 行；中途越限停机则
 * Stop 里把当前这半截也吐出来。 */
static int32_t  s_sw_rp[SWEEP_RAW_N]; /* 位置偏差 [counts]，相对 pos_ref */
static int16_t  s_sw_rc[SWEEP_RAW_N]; /* 电流 [permil] */
static uint16_t s_sw_rn = 0u;         /* 当前窗已存点数 */
static uint8_t  s_sw_ri = 0xFFu;      /* 当前（或最近）窗的频点号 */
static uint8_t  s_sw_rdone = 0u;      /* 已 dump 的频点数 */

/* 越限现场（只在第一次越限时记）和进度打印用的当前点 */
static uint8_t  s_sw_ovr    = 0u;    /* 电流连续越限拍数 */
static uint8_t  s_sw_fi     = 0xFFu; /* 越限发生频点号，0xFF = 等待/静置段 */
static uint16_t s_sw_fj     = 0u;    /* 越限发生在该点第几拍 */
static int32_t  s_sw_fd     = 0;     /* 越限那拍的位置偏差 [counts] */
static int16_t  s_sw_fc     = 0;     /* 越限那拍的电流偏差 [permil] */
static int32_t  s_sw_flim   = 0;     /* 越限那拍的位置限值 [counts] */
static uint8_t  s_sw_lp     = 0xFFu; /* 当前频点号，0xFF = 非采样窗 */
static uint16_t s_sw_lj     = 0u;    /* 当前点内拍号 */

static void Adm_SweepReset(void)
{
    uint8_t i;

    s_sw_t      = 0u;
    s_sw_fin    = 0u;
    s_sw_fault  = 0u;
    s_sw_pkpos  = 0;
    s_sw_pkcur  = 0;
    s_sw_b0sum  = 0;
    s_sw_b0n    = 0u;
    s_sw_cur0   = 0.0f;
    s_sw_live_t = 0u;
    s_sw_ps = s_sw_pc = s_sw_is = s_sw_ic = 0.0f;
    s_sw_i3s = s_sw_i3c = s_sw_p0 = s_sw_i0 = 0.0f;
    s_sw_ovr    = 0u;
    s_sw_fi     = 0xFFu;
    s_sw_fj     = 0u;
    s_sw_fd     = 0;
    s_sw_fc     = 0;
    s_sw_flim   = 0;
    s_sw_lp     = 0xFFu;
    s_sw_lj     = 0u;
    s_sw_rn     = 0u;
    s_sw_ri     = 0xFFu;
    s_sw_rdone  = 0u;
#if (SWEEP_CH_PT != 0u)
    s_sw_tau    = 0;
    s_sw_tpk    = 0;
#endif

    for (i = 0u; i < SWEEP_NF; i++)
    {
#if (SWEEP_CH_PT != 0u)
        /* PT：臂靠静摩擦站住，期望位置不动，只留 5 deg 余量 */
        s_sw_plim[i] = (int32_t)SWEEP_POS_MARGIN;
#else
        /* 单边摆幅 2*theta = A/(pi*f)（theta = A/(2*pi*f)），再加 5 deg 余量。
         * 1 Hz：27815 + 7282 = 35097 counts（24.1 deg）。12-19 第二版这里多乘了
         * 一个 2（写成 2*A/(pi*f)），限值翻倍成 43 deg，已修正。 */
        s_sw_plim[i] = (int32_t)(s_sw_a[i] / (3.14159265f * s_sw_f[i])
                                 + (float)SWEEP_POS_MARGIN);
#endif
        s_sw_cpk[i]  = 0;
    }
}

/* 500 Hz 一拍：按时间表发正弦速度，同拍做正交解调。
 * 不碰 SDO、不 printf；数学函数只有 sinf/cosf（重力补偿同一个量级）。 */
static void Adm_SweepBeat(void)
{
    uint32_t t, g, idx, r;
    uint16_t j;
    int32_t  pos, d, lim;
    int16_t  cur;

    s_adm_beat++;

    pos = s_adm_pos_fdb;
    cur = Dev_Joint_TpdoGetCur();

    t = s_sw_t;
    s_sw_t++;

    /* ---- 先定位：g / r / idx 与这一拍的位置限值 ----
     * 等待 / 静置 / 跑完段期望位置 = 起点，只留 SWEEP_POS_MARGIN；
     * 采样窗里位置按 theta*(1-cos) 单边摆到 2*theta，用该点预算的 s_sw_plim[idx]。 */
    lim = (int32_t)SWEEP_POS_MARGIN;
    g = 0u; r = 0u; idx = 0xFFFFu;
    s_sw_lp = 0xFFu;
    s_sw_lj = 0u;
    if (t >= SWEEP_WAIT_N)
    {
        g   = t - SWEEP_WAIT_N;
        r   = g % (uint32_t)(SWEEP_REST_N + SWEEP_CAP_N);
        idx = g / (uint32_t)(SWEEP_REST_N + SWEEP_CAP_N);
        if (idx < SWEEP_NF)
        {
            s_sw_lp = (uint8_t)idx;
            if (r >= SWEEP_REST_N)
            {
                lim     = s_sw_plim[idx];
                s_sw_lj = (uint16_t)(r - SWEEP_REST_N);
            }
        }
    }

    /* ---- 安全线：每拍都查（含静置段）---- */
    d = pos - s_adm_pos_ref;
    if (d < 0) d = -d;
    if (d > s_sw_pkpos) s_sw_pkpos = d;
    if (d > lim)
    {
        if (s_sw_fault == 0u)
        {
            s_sw_fault = 1u;
            s_sw_fi    = s_sw_lp;
            s_sw_fj    = s_sw_lj;
            s_sw_fd    = d;
            s_sw_fc    = 0;
            s_sw_flim  = lim;
        }
    }
    {
        float df = (float)cur - s_sw_cur0;
        if (df < 0.0f) df = -df;
        if (df > (float)s_sw_pkcur) s_sw_pkcur = (int16_t)df;
        if (df > (float)SWEEP_CUR_MAX)
        {
            /* 连续 SWEEP_CUR_HOLD 拍都超才算：单拍/几拍的起动脉冲放过，仍记入 s_sw_pkcur */
            if (s_sw_ovr < 255u) s_sw_ovr++;
            if ((s_sw_ovr >= (uint8_t)SWEEP_CUR_HOLD) && (s_sw_fault == 0u))
            {
                s_sw_fault = 2u;
                s_sw_fi    = s_sw_lp;
                s_sw_fj    = s_sw_lj;
                s_sw_fd    = d;
                s_sw_fc    = (int16_t)df;
                s_sw_flim  = lim;
            }
        }
        else
        {
            s_sw_ovr = 0u;
        }
    }

    /* ---- 等待段：速度 0，采电流基线 ---- */
    if (t < SWEEP_WAIT_N)
    {
        s_sw_b0sum += (int32_t)cur;
        s_sw_b0n++;
        s_sw_cur0 = (float)s_sw_b0sum / (float)s_sw_b0n;
        s_pvfc_vel = 0.0f;
#if (SWEEP_CH_PT != 0u)
        s_sw_tau = 0;
#endif
        s_pvfc_seq++;
        return;
    }

    /* ---- 全部频点跑完 ---- */
    if (idx >= SWEEP_NF)
    {
        s_pvfc_vel = 0.0f;
#if (SWEEP_CH_PT != 0u)
        s_sw_tau = 0;
#endif
        s_pvfc_seq++;
        return;
    }

    /* ---- 频点前静置 ---- */
    if (r < SWEEP_REST_N)
    {
        s_pvfc_vel = 0.0f;
#if (SWEEP_CH_PT != 0u)
        s_sw_tau = 0;
#endif
        s_pvfc_seq++;
        return;
    }

    /* ---- 采样窗：发正弦 + 累加正交和 ---- */
    j = (uint16_t)(r - SWEEP_REST_N);          /* 0 .. SWEEP_CAP_N-1 */
    {
        float f  = s_sw_f[idx];
        float a  = s_sw_a[idx];
        float th = 6.283185307f * f * ((float)j * ADM_DT);
        float sn = sinf(th);
        float cs = cosf(th);
        float s3 = sn * (3.0f - 4.0f * sn * sn);
        float c3 = cs * (4.0f * cs * cs - 3.0f);
        float pf = (float)(pos - s_adm_pos_ref);
        float cf = (float)cur;

        if (j == 0u)
        {
            s_sw_ps  = 0.0f;   s_sw_pc  = 0.0f;
            s_sw_is  = 0.0f;   s_sw_ic  = 0.0f;
            s_sw_i3s = 0.0f;   s_sw_i3c = 0.0f;
            s_sw_p0  = 0.0f;   s_sw_i0  = 0.0f;
            s_sw_rn  = 0u;
            s_sw_ri  = (uint8_t)idx;
        }

        /* 原始波形：每 SWEEP_RAW_DIV 拍存 1 点 */
        if (((j % (uint16_t)SWEEP_RAW_DIV) == 0u) && (s_sw_rn < (uint16_t)SWEEP_RAW_N))
        {
            s_sw_rp[s_sw_rn] = pos - s_adm_pos_ref;
            s_sw_rc[s_sw_rn] = cur;
            s_sw_rn++;
        }

        s_sw_ps  += pf * sn;
        s_sw_pc  += pf * cs;
        s_sw_is  += cf * sn;
        s_sw_ic  += cf * cs;
        s_sw_i3s += cf * s3;
        s_sw_i3c += cf * c3;
        s_sw_p0  += pf;
        s_sw_i0  += cf;
        {
            float df = cf - s_sw_cur0;
            if (df < 0.0f) df = -df;
            if (df > (float)s_sw_cpk[idx]) s_sw_cpk[idx] = (int16_t)df;
        }

#if (SWEEP_CH_PT != 0u)
        {
            float tf = a * sn;
            int16_t ti;
            int32_t ta;

            if (tf >  32767.0f) tf =  32767.0f;
            if (tf < -32767.0f) tf = -32767.0f;
            ti = (int16_t)tf;
            s_sw_tau = ti;
            ta = (int32_t)ti;
            if (ta < 0) ta = -ta;
            if (ta > (int32_t)s_sw_tpk) s_sw_tpk = (int16_t)ta;
        }
#else
        s_pvfc_vel = a * sn;
        if (s_pvfc_vel >  s_pvfc_vel_pk) s_pvfc_vel_pk =  s_pvfc_vel;
        if (s_pvfc_vel < -s_pvfc_vel_pk) s_pvfc_vel_pk = -s_pvfc_vel;
#endif
        s_pvfc_seq++;

        if (j == (uint16_t)(SWEEP_CAP_N - 1u))
        {
            float k = 2.0f / (float)SWEEP_CAP_N;
            float x, y;

            x = k * s_sw_ps;   y = k * s_sw_pc;
            s_sw_pa[idx] = sqrtf(x * x + y * y);
            s_sw_pp[idx] = atan2f(y, x) * 57.2957795f;
            s_sw_pm[idx] = s_sw_p0 / (float)SWEEP_CAP_N;

            x = k * s_sw_is;   y = k * s_sw_ic;
            s_sw_ca[idx] = sqrtf(x * x + y * y);
            s_sw_cp[idx] = atan2f(y, x) * 57.2957795f;
            s_sw_cm[idx] = s_sw_i0 / (float)SWEEP_CAP_N;

            x = k * s_sw_i3s;  y = k * s_sw_i3c;
            s_sw_c3[idx] = sqrtf(x * x + y * y);

            s_sw_fin = (uint8_t)(idx + 1u);
        }
    }
}

/* 把某频点的原始反馈波形吐成 CSV 行（PC 端 plot_sweep.py 解析）：
 *   RAWBEGIN,<idx>,<f_Hz>,<a_pk>,<n>,<div>   a_pk: PV 是 counts/s，PT 是 permil
 *   RAWCSV,<j>,<pos-pos_ref>,<cur>     j = 采样窗拍号（每 div 拍一行）
 *   RAWEND
 * 1000 行约 15 KB，115200 下约 1.4 s，靠下一频点 REST 2.5 s 静置段兜住。 */
static void Adm_SweepRawDumpIdx(uint8_t idx, uint16_t n)
{
    uint16_t i;

    printf("RAWBEGIN,%u,%.3f,%.0f,%u,%u\r\n",
           (unsigned)idx, (double)s_sw_f[idx], (double)s_sw_a[idx],
           (unsigned)n, (unsigned)SWEEP_RAW_DIV);
    for (i = 0u; i < n; i++)
    {
        printf("RAWCSV,%u,%ld,%d\r\n",
               (unsigned)(i * (uint16_t)SWEEP_RAW_DIV),
               (long)s_sw_rp[i], (int)s_sw_rc[i]);
    }
    printf("RAWEND\r\n");
}

/* 停机时补吐还没 dump 的最后一段：通常是越限/按键停下的当前点（只有前半截）。 */
static void Adm_SweepRawDumpTail(void)
{
    if ((s_sw_rn > 0u) && (s_sw_ri < SWEEP_NF) && (s_sw_ri >= s_sw_rdone))
    {
        Adm_SweepRawDumpIdx(s_sw_ri, s_sw_rn);
        s_sw_rdone = (uint8_t)(s_sw_ri + 1u);
    }
}

/* 停机回放的扫频表：按已采完的点数打（中途 KEY0 停也有部分表）。 */
static void Adm_SweepReport(void)
{
    uint8_t i;

    if (s_sw_fin == 0u)
    {
        printf("[SWEEP] 一个频点都没采完，没有表\r\n");
        return;
    }

#if (SWEEP_CH_PT != 0u)
    printf("\r\n[SWEEP] ---- 扫频结果 %u/%u 点：0x6071 正弦力矩 -> 0x6078 电流 / 0x6064 位置 ----\r\n",
           (unsigned)s_sw_fin, (unsigned)SWEEP_NF);
    printf("[SWEEP] phi_I = 电流相对力矩指令正弦的相位 [deg]，0 = 同相，负 = 滞后；纯滞后 T_d -> -360*f*T_d\r\n");
    printf("[SWEEP] A_cur/A_tau = 电流基波/指令幅值；一阶 -3 dB 点 = 0.707、-45 deg\r\n");
    printf("[SWEEP]    f[Hz]  A_tau[permil]  A_cur[permil]  A_cur/A_tau  phi_I[deg]  Td_I[ms] | A_pos[cts]  phi_pos[deg]\r\n");

    for (i = 0u; i < s_sw_fin; i++)
    {
        float f, ratio, td;

        f     = s_sw_f[i];
        ratio = (s_sw_a[i] > 0.5f) ? (s_sw_ca[i] / s_sw_a[i]) : 0.0f;
        td    = (f > 0.0f) ? (-s_sw_cp[i] / (360.0f * f) * 1000.0f) : 0.0f;

        printf("[SWEEP] %8.1f %12.1f %13.1f %11.3f %10.1f %9.2f | %10.1f %11.1f\r\n",
               (double)f, (double)s_sw_a[i], (double)s_sw_ca[i], (double)ratio,
               (double)s_sw_cp[i], (double)td, (double)s_sw_pa[i], (double)s_sw_pp[i]);
    }

    printf("[SWEEP] 窗内直流（位置应 ≈ 0 才算臂没动；电流 = 直流分量；cur_pk = 该点 |cur-基线| 峰值）：\r\n");
#else
    printf("\r\n[SWEEP] ---- 扫频结果 %u/%u 点：0x60FF 正弦速度 -> 0x6064 位置 / 0x6078 电流 ----\r\n",
           (unsigned)s_sw_fin, (unsigned)SWEEP_NF);
    printf("[SWEEP] phi = 位置相对速度正弦的相位 [deg]，+ = 超前；纯积分 = -90\r\n");
    printf("[SWEEP] pred = -90 - 360*f*0.0156（15.6 ms 纯延迟参考线，折到 +-180）\r\n");
    printf("[SWEEP]    f[Hz]  v_pk[cts/s]  A_pos[cts]  w*Apos/Av  phi[deg]  pred[deg] |  A_cur[permil]  phi_I[deg]  I3/I1[%%]\r\n");

    for (i = 0u; i < s_sw_fin; i++)
    {
        float f, w, pred, g, r3;

        f    = s_sw_f[i];
        w    = 6.283185307f * f;
        pred = -90.0f - 360.0f * f * 0.0156f;
        while (pred < -180.0f) pred += 360.0f;
        while (pred >  180.0f) pred -= 360.0f;
        g    = (s_sw_a[i] > 0.5f) ? (s_sw_pa[i] * w / s_sw_a[i]) : 0.0f;
        r3   = (s_sw_ca[i] > 0.5f) ? (100.0f * s_sw_c3[i] / s_sw_ca[i]) : 0.0f;

        printf("[SWEEP] %8.1f %12.0f %12.1f %10.3f %9.1f %10.1f | %10.1f %11.1f %10.1f\r\n",
               (double)f, (double)s_sw_a[i], (double)s_sw_pa[i], (double)g,
               (double)s_sw_pp[i], (double)pred,
               (double)s_sw_ca[i], (double)s_sw_cp[i], (double)r3);
    }

    printf("[SWEEP] 窗内直流（位置 = 位移幅 A/(2*pi*f)：正弦积分必然的单边偏置，不是 0；\r\n");
    printf("[SWEEP]           电流 = 保持重力/摩擦的静态分量；cur_pk = 该点 |cur-基线| 峰值）：\r\n");
#endif
    for (i = 0u; i < s_sw_fin; i++)
    {
        printf("[SWEEP] %8.1f Hz   pos %+10.1f counts   cur %+9.1f permil   cur_pk %6d permil\r\n",
               (double)s_sw_f[i], (double)s_sw_pm[i], (double)s_sw_cm[i], (int)s_sw_cpk[i]);
    }

    printf("[SWEEP] 全程 |pos-pos_ref| 峰 %ld counts (%.2f deg)；|cur-基线| 峰 %d permil；基线 %+.1f permil\r\n",
           (long)s_sw_pkpos, (double)COUNT_TO_DEG(s_sw_pkpos),
           (int)s_sw_pkcur, (double)s_sw_cur0);
}

/* 主循环（RUN 阶段每圈调）：故障 / 越限 / 跑完 -> 停（Stop 里打表）。 */
static void Adm_SweepTask(void)
{
    /* ---- 驱动器故障位（状态字来自 TPDO）---- */
    if ((s_adm_sw != 0xFFFFu) && ((s_adm_sw & SW_STATE_FAULT) != 0u))
    {
        s_adm_stop_rsn = ADM_STOP_DRV_FAULT;
        App_Joint_Adm_Stop();
        return;
    }

    /* ---- 位置反馈断流 ---- */
    if ((uint32_t)(uwTick - s_adm_pos_t) > ADM_POS_AGE_STOP)
    {
        s_adm_stop_rsn = ADM_STOP_FDB_LOST;
        App_Joint_Adm_Stop();
        return;
    }

    /* ---- ISR 置的越限 ---- */
    if (s_sw_fault != 0u)
    {
        if (s_sw_fi < SWEEP_NF)
            printf("[SWEEP] 越限停机：点 %u (%.1f Hz) 第 %u 拍 —— ",
                   (unsigned)s_sw_fi, (double)s_sw_f[s_sw_fi], (unsigned)s_sw_fj);
        else
            printf("[SWEEP] 越限停机：等待/静置段 —— ");

        if (s_sw_fault == 1u)
            printf("位置 |%ld| > 限 %ld counts（全程峰 %ld = %.2f deg）\r\n",
                   (long)s_sw_fd, (long)s_sw_flim,
                   (long)s_sw_pkpos, (double)COUNT_TO_DEG(s_sw_pkpos));
        else
            printf("电流 |%d - 基线| > 限 %d permil 连续 %u 拍（全程峰 %d，基线 %+.1f）\r\n",
                   (int)s_sw_fc, (int)SWEEP_CUR_MAX, (unsigned)SWEEP_CUR_HOLD,
                   (int)s_sw_pkcur, (double)s_sw_cur0);
        s_adm_stop_rsn = ADM_STOP_SWEEP;
        App_Joint_Adm_Stop();
        return;
    }

    /* ---- 已完成频点的原始波形：趁下一频点静置段（REST 2.5 s）整段吐完 ---- */
    if ((s_sw_fin > s_sw_rdone) && (s_sw_rn > 0u) && (s_sw_ri < s_sw_fin))
    {
        /* 先取本地副本再吐：printf 阻塞 ~2.5 s，期间 ISR 可能已进下一频点改掉
         * s_sw_ri（12-19 四跑 1 Hz 吐完正好跨过 2 Hz 采样起点，ri 1->2 让
         * rdone 多 +1，2 Hz 整块 RAW 被跳过），所以 rdone 必须在 dump 前定死。 */
        uint8_t  di = s_sw_ri;
        uint16_t dn = s_sw_rn;
        s_sw_rdone = (uint8_t)(di + 1u);
        Adm_SweepRawDumpIdx(di, dn);
    }

    /* ---- 全部频点跑完：停，Stop 里打表 ---- */
    if (s_sw_fin >= SWEEP_NF)
    {
        s_adm_stop_rsn = ADM_STOP_DONE;
        App_Joint_Adm_Stop();
        return;
    }

    /* ---- 每秒一行进度 ---- */
    if (s_sw_live_t == 0u) s_sw_live_t = uwTick;
    if ((uint32_t)(uwTick - s_sw_live_t) >= 1000u)
    {
        s_sw_live_t = uwTick;
        printf("[SWEEP] %5.1fs  %2u/%u 点  ",
               (double)((float)(uwTick - s_adm_run_t0) / 1000.0f),
               (unsigned)s_sw_fin, (unsigned)SWEEP_NF);
        if (s_sw_lp < SWEEP_NF)
            printf("f=%4.1f Hz j=%4u  ", (double)s_sw_f[s_sw_lp], (unsigned)s_sw_lj);
        else
            printf("等待/静置       ");
#if (SWEEP_CH_PT != 0u)
        printf("tau %+5d permil  pos %+8ld  cur %+5d permil\r\n",
               (int)s_sw_tau,
               (long)(s_adm_pos_fdb - s_adm_pos_ref),
               (int)Dev_Joint_TpdoGetCur());
#else
        printf("vel %+8ld cts/s  pos %+8ld  cur %+5d permil\r\n",
               (long)(int32_t)s_pvfc_vel,
               (long)(s_adm_pos_fdb - s_adm_pos_ref),
               (int)Dev_Joint_TpdoGetCur());
#endif
    }
}

#endif   /* APP_JOINT_SWEEP != 0 */

/* ---------------------------------------------------------------------
 *  TIM3 中断入口（1 kHz，经 ADM_SUB 分频后递推）
 *  递推 + 发 RPDO。PP 换点仍由主循环负责。
 * ------------------------------------------------------------------- */
static void App_Joint_Adm_Isr(void)
{
    static uint8_t div = 0u;

    /* 位置反馈每拍都取。500 Hz 下主循环一圈就等于一拍，printf 一行 5.2 ms
     * 会把 fdb 拖旧 2~3 拍，vel = Kp*(cmd-fdb) 就会出现 5 Hz 周期性尖峰。
     * Adm_PollTpdo 只读 volatile 缓存 + 合理性判断，不碰 SDO、不 printf。 */
    Adm_PollTpdo();

    if (s_adm_run == 0u) return;

    if (++div < ADM_SUB)
    {
#if (APP_JOINT_LAT != 0u)
        Adm_Lat_Tick(0u);   /* 非发帧拍也记一行，看反馈是哪一拍到的 */
#endif
        return;
    }
    div = 0u;

#if (APP_JOINT_LAT != 0u)
    Adm_Lat_Tick(1u);       /* 发帧拍：这一拍里改 s_pvfc_vel，紧跟着发出去 */
#else
#if (APP_JOINT_SWEEP != 0u)
    Adm_SweepBeat();
#else
    Adm_Solve100();
#endif
#endif

#if (APP_JOINT_PVFC != 0u)
    /* RPDO 在这里发。Bsp_Can_SendData 已去掉 20000 次忙等，
     * 没有空 mailbox 时立刻返回，不会把 SysTick 压住。
     * Adm_Solve100 已在算完速度指令后自增 s_pvfc_seq，这里只管发帧。 */
#if (APP_JOINT_SWEEP != 0u) && (SWEEP_CH_PT != 0u)
    if (Dev_Joint_Rpdo1SendTorque(CW_ENABLE_OPERATION, s_sw_tau,
                                  (int8_t)JOINT_MODE_PT) != 0u)
#else
    if (Dev_Joint_Rpdo1Send(CW_ENABLE_OPERATION, (int32_t)s_pvfc_vel,
                            (int8_t)JOINT_MODE_PV) != 0u)
#endif
    {
        s_pvfc_txok++;
    }
    else
    {
        s_pvfc_txbad++;
    }

    if (Dev_Joint_RpdoNeedSync() != 0u) Dev_Joint_SyncSend();
#endif
}

/* =====================================================================
 *  TIM3 中断入口（PSC=71 -> 1 MHz，进 RUN 后 ARR=999 -> 1 kHz）
 * ===================================================================== */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
    if (htim->Instance != TIM3) return;

    App_Joint_Adm_Isr();
}
/* =====================================================================
 *  四、启动流程（20 ms 一步的非阻塞状态机）
 * ===================================================================== */

static void App_Joint_Adm_Step(void)
{
    uint32_t v = 0u;

    switch (s_adm_step)
    {
    case 1u:
        Dev_Joint_SetPosFreeze(1u);      /* 独占 SDO：挡住 app_nj70 的周期性位置读 */
#if (APP_JOINT_LAT != 0u)
        printf("\r\n[ADM] ===== 延迟测试启动（PV 速度模式 · 0x60FF 阶跃）=====\r\n");
#elif (APP_JOINT_SWEEP != 0u)
#if (SWEEP_CH_PT != 0u)
        printf("\r\n[SWEEP] ===== 扫频测试启动（PT 力矩通道：0x6071 正弦 -> 0x6078 电流 / 0x6064 位置）=====\r\n");
        printf("[SWEEP] 力矩指令直接进 0x6071（模式 4，绕过速度环），不走 Kp / 导纳 / jerk；幅值 %.0f permil（约 %.2f N.m），位置限值 %ld counts，电流限值 %d permil\r\n",
               (double)s_sw_a[0], (double)(s_sw_a[0] / 32.1f),
               (long)DEG_TO_COUNT(5.0f), (int)SWEEP_CUR_MAX);
#else
        printf("\r\n[SWEEP] ===== 扫频测试启动（PV 速度通道：0x60FF 正弦 -> 0x6064 / 0x6078）=====\r\n");
        printf("[SWEEP] 速度指令直接进 0x60FF，不走 Kp / 导纳 / jerk；位置限值 = 每点 2*位移幅+5 deg，电流限值 %d permil\r\n",
               (int)SWEEP_CUR_MAX);
#endif
#else
#if (APP_JOINT_PVFC != 0u)
        printf("\r\n[ADM] ===== 力控模式启动（PV 速度流 · %u Hz 递推）=====\r\n",
               (unsigned)(ADM_ISR_HZ / ADM_SUB));
#else
        printf("\r\n[ADM] ===== 力控模式启动（PP 位置流 · %u ms 换点）=====\r\n",
               (unsigned)ADM_STR_MS);
#endif
        printf("[ADM] K=%.3e N.m/count (%.2f N.m/rad)  F_cmd 全程 0\r\n",
               (double)FC_K_STIFF, (double)(FC_K_STIFF * 83447.0f));
#if (FC_RAMP_EN != 0u)
        printf("[ADM] 实验二：pd 斜坡 %.3f deg/s（方向 %+d），%u ms 后启动\r\n",
               (double)FC_RAMP_DPS, (int)FC_RAMP_DIR, (unsigned)FC_RAMP_DELAY_MS);
#else
        printf("[ADM] 实验一：pd 固定，手推末端；K=%.2f N.m/rad\r\n",
               (double)(FC_K_STIFF * 83447.0f));
#endif
        printf("[ADM] 力矩符号 %.0f  软限位 ±%.0f deg (%ld counts)\r\n",
               (double)ADM_TAU_SIGN, (double)ADM_LIMIT_DEG, (long)ADM_LIMIT_CNT);
#if (APP_JOINT_JERKLIM != 0u)
        printf("[ADM] 单拍跳变 <= %.0f counts（jerk 限幅速度上限 JK_V*DT）\r\n",
               (double)(JK_V * ADM_DT));
#else
        printf("[ADM] 单拍跳变 <= %.0f counts\r\n",
               (double)FC_DELTA_STEP);
#endif
#endif
        /* 主动上传在第一帧到达前 torque 还是 0，不能拿"此刻有没有数"当判据，
         * 否则传感器晚到几十 ms 就直接判死。这里最多等 500 ms。 */
        if (App_NJ70_WaitReady(500u) == 0u)
        {
            Adm_Fail("力矩传感器没有数据，先查 App_NJ70_Task / RS485");
            return;
        }
        printf("[ADM] 传感器就绪 tau = %+.4f N.m\r\n", (double)torque);
        s_adm_step = 2u;
        break;

    case 2u:
        if (!Adm_Rd(OD_STATUSWORD, 0u, &v))
        {
            Adm_Fail("读状态字超时");
            return;
        }
        printf("[ADM] 初始状态字 0x%04lX\r\n", (unsigned long)v);
        if ((v & SW_MASK_FAULT) == SW_STATE_FAULT)
        {
            printf("[ADM] 处于故障态，发 0x80 复位\r\n");
            Adm_Wr(OD_CONTROLWORD, 0u, CW_FAULT_RESET, 2u);
            HAL_Delay(200u);
        }
        s_adm_step = 3u;
        break;

    case 3u:
        /* 探一下驱动器支持哪些工作模式。0x6502 是只读位图：
         *   bit0 PP  bit1 VL  bit2 PV  bit5 IP  bit6 CSP  bit7 CSV  bit8 CST
         * 打印出来只作记录。这台机器上 IP / CSP / CSV 都试过，跑不起来，
         * bit5 那个"支持"是厂商虚标的。 */
        if (Adm_Rd(OD_SUPPORTED_MODES, 0u, &v))
        {
            printf("[ADM] 0x6502 支持模式 = 0x%08lX :", (unsigned long)v);
            if (v & 0x0001u) printf(" PP");
            if (v & 0x0002u) printf(" VL");
            if (v & 0x0004u) printf(" PV");
            if (v & 0x0008u) printf(" TQ");
            if (v & 0x0020u) printf(" IP");
            if (v & 0x0040u) printf(" CSP");
            if (v & 0x0080u) printf(" CSV");
            if (v & 0x0100u) printf(" CST");
            printf("\r\n");
        }
        else
        {
            printf("[ADM] 0x6502 读不到（部分驱动器不实现），只能靠试\r\n");
        }
        if (Adm_Rd(OD_MODES_OF_OPERATION, 0u, &v))
        {
            s_adm_mode_old = (uint8_t)(int8_t)v;
            printf("[ADM] 原运行模式 0x6060 = %d（仅记录）\r\n", (int)s_adm_mode_old);
        }
#if (APP_JOINT_PVFC != 0u)
#if (APP_JOINT_SWEEP != 0u) && (SWEEP_CH_PT != 0u)
        if (!Adm_Wr(OD_MODES_OF_OPERATION, 0u, JOINT_MODE_PT, 1u))
        {
            Adm_Fail("写 0x6060 = 4 (PT 力矩模式) 失败");
            return;
        }
#else
        if (!Adm_Wr(OD_MODES_OF_OPERATION, 0u, JOINT_MODE_PV, 1u))
        {
            Adm_Fail("写 0x6060 = 3 (PV 速度模式) 失败");
            return;
        }
#endif
#else
        if (!Adm_Wr(OD_MODES_OF_OPERATION, 0u, JOINT_MODE_PP, 1u))
        {
            Adm_Fail("写 0x6060 = 1 (PP 轮廓位置模式) 失败");
            return;
        }
#endif
        s_adm_step = 4u;
        break;

    case 4u:
        if (!Adm_Rd(OD_MODE_DISPLAY, 0u, &v))
        {
            Adm_Fail("读 0x6061 超时");
            return;
        }
#if (APP_JOINT_PVFC != 0u)
#if (APP_JOINT_SWEEP != 0u) && (SWEEP_CH_PT != 0u)
        printf("[ADM] 模式确认 %d (%s)\r\n", (int)(int8_t)v,
               ((int8_t)v == JOINT_MODE_PT) ? "PT 力矩模式" : "不是 PT！");
        if ((int8_t)v != JOINT_MODE_PT)
        {
            Adm_Fail("模式没有切到 4 (PT)");
            return;
        }
#else
        printf("[ADM] 模式确认 %d (%s)\r\n", (int)(int8_t)v,
               ((int8_t)v == JOINT_MODE_PV) ? "PV 速度模式" : "不是 PV！");
        if ((int8_t)v != JOINT_MODE_PV)
        {
            Adm_Fail("模式没有切到 3 (PV)");
            return;
        }
#endif
#else
        printf("[ADM] 模式确认 %d (%s)\r\n", (int)(int8_t)v,
               ((int8_t)v == JOINT_MODE_PP) ? "PP 轮廓位置模式" : "不是 PP！");
        if ((int8_t)v != JOINT_MODE_PP)
        {
            Adm_Fail("模式没有切到 1 (PP)");
            return;
        }
#endif
        s_adm_step = 5u;
        break;

    case 5u:
#if (APP_JOINT_SWEEP != 0u) && (SWEEP_CH_PT != 0u)
        /* PT 模式不用 0x6081 轮廓速度，这是 PV/PP 的。PT 要设 0x6087 力矩上升斜率：
         * 出厂 1000 permil/s，40 Hz ±30 permil 正弦斜率峰 2*pi*40*30 = 7540 permil/s，
         * 1000 会把正弦削成三角波，测到的是斜率限幅不是电流环。 */
        if (!Adm_Wr(OD_TORQUE_SLOPE, 0u, (uint32_t)SWEEP_TORQUE_SLOPE, 4u))
        {
            printf("[WARN] 写 0x6087 失败 abort=0x%08lX\r\n",
                   (unsigned long)Dev_Joint_SdoAbortCode());
        }
        else if (Adm_Rd(OD_TORQUE_SLOPE, 0u, &v))
        {
            printf("[ADM] 0x6087 力矩上升斜率 = %lu permil/s（PT 扫频）\r\n",
                   (unsigned long)v);
        }
#else
        /* 0x6081 轮廓速度：设成 ADM_PROF_VEL = 45000 counts/s，远高于递推的单拍跳变上限。
         * 只是给 PP 规划器一个上限，真正约束速度的是我们自己的递推。 */
        if (!Adm_Wr(OD_PROFILE_VELOCITY, 0u, (uint32_t)ADM_PROF_VEL, 4u))
        {
            printf("[WARN] 写 0x6081 失败 abort=0x%08lX\r\n",
                   (unsigned long)Dev_Joint_SdoAbortCode());
        }
        else if (Adm_Rd(OD_PROFILE_VELOCITY, 0u, &v))
        {
            printf("[ADM] 0x6081 轮廓速度 = %lu counts/s\r\n", (unsigned long)v);
        }
#endif
        s_adm_step = 6u;
        break;

    case 6u:
        /* 0x6083/0x6084：PP 每 ADM_STR_MS 换一次点，一个点在 40 ms 内要走完
         * 520 counts，加速度下限就是 4d/T^2 = 1.3e6，没有余量可省。
         * 减速度单独给，见头文件 ADM_PROF_DECEL 的取值表。 */
#if !((APP_JOINT_SWEEP != 0u) && (SWEEP_CH_PT != 0u))
        /* PT 模式下 0x6083/0x6084 用不到（速度轮廓参数），整段跳过；后面只写 0x6072 */
#if (APP_JOINT_PVFC != 0u)
        /* PV 下 0x6083/0x6084 是"目标速度的爬升率"，不是换点用的。
         * 探针实测 1e6 时 0->10 deg/s 要 14.56 ms，把整条上升沿压死；
         * 3e6 降到 4.85 ms，且 t90 降幅与理论斜坡减少一致（兑现率 99%），
         * 说明没撞电流限制。力控的速度指令远小于 10 deg/s，3e6 基本等于阶跃。 */
#if (APP_JOINT_LAT != 0u)
        if (!Adm_Wr(OD_PROFILE_ACCEL, 0u, (uint32_t)LAT_PROF_ACC, 4u))
#elif (APP_JOINT_SWEEP != 0u)
        if (!Adm_Wr(OD_PROFILE_ACCEL, 0u, (uint32_t)SWEEP_PROF_ACC, 4u))
#else
        if (!Adm_Wr(OD_PROFILE_ACCEL, 0u, 3000000u, 4u))
#endif
            printf("[WARN] 写 0x6083 失败 abort=0x%08lX\r\n",
                   (unsigned long)Dev_Joint_SdoAbortCode());
#if (APP_JOINT_LAT != 0u)
        if (!Adm_Wr(OD_PROFILE_DECEL, 0u, (uint32_t)LAT_PROF_ACC, 4u))
#elif (APP_JOINT_SWEEP != 0u)
        if (!Adm_Wr(OD_PROFILE_DECEL, 0u, (uint32_t)SWEEP_PROF_ACC, 4u))
#else
        if (!Adm_Wr(OD_PROFILE_DECEL, 0u, 3000000u, 4u))
#endif
            printf("[WARN] 写 0x6084 失败 abort=0x%08lX\r\n",
                   (unsigned long)Dev_Joint_SdoAbortCode());
#else
        if (!Adm_Wr(OD_PROFILE_ACCEL, 0u, (uint32_t)ADM_PROF_ACC, 4u))
            printf("[WARN] 写 0x6083 失败 abort=0x%08lX\r\n",
                   (unsigned long)Dev_Joint_SdoAbortCode());
        if (!Adm_Wr(OD_PROFILE_DECEL, 0u, (uint32_t)ADM_PROF_DECEL, 4u))
            printf("[WARN] 写 0x6084 失败 abort=0x%08lX\r\n",
                   (unsigned long)Dev_Joint_SdoAbortCode());
#endif
        if (Adm_Rd(OD_PROFILE_ACCEL, 0u, &v))
#if (APP_JOINT_LAT != 0u)
            printf("[ADM] 0x6083 轮廓加速度 = %lu counts/s^2（延迟测试，近似阶跃）\r\n",
                   (unsigned long)v);
#elif (APP_JOINT_PVFC != 0u)
            printf("[ADM] 0x6083 轮廓加速度 = %lu counts/s^2（PV 速度指令爬升率）\r\n",
                   (unsigned long)v);
#else
            printf("[ADM] 0x6083 轮廓加速度 = %lu counts/s^2（换点周期 %u ms）\r\n",
                   (unsigned long)v, (unsigned)ADM_STR_MS);
#endif
        if (Adm_Rd(OD_PROFILE_DECEL, 0u, &v))
            printf("[ADM] 0x6084 轮廓减速度 = %lu counts/s^2\r\n", (unsigned long)v);
#endif

        /* ---- 0x6072 最大力矩：以前这里没写，是个隐患 ----
         * 出厂 2‰（电机纹丝不动），力控能跑全靠上一轮 PV 探针留下的 1000‰，
         * 掉电再上电就变 2‰，一按 KEY1 什么力都没有。这里显式写死。
         * 做论文场景一时把 ADM_MAX_TORQUE_PERMIL 改成 30（≈0.94 N.m）。 */
        if (!Adm_Wr(OD_MAX_TORQUE, 0u, (uint32_t)ADM_MAX_TORQUE_PERMIL, 2u))
        {
            printf("[WARN] 写 0x6072 失败 abort=0x%08lX（力矩上限还是旧值）\r\n",
                   (unsigned long)Dev_Joint_SdoAbortCode());
        }
        else if (Adm_Rd(OD_MAX_TORQUE, 0u, &v))
        {
            printf("[ADM] 0x6072 最大力矩 = %lu permil（上限 %u）\r\n",
                   (unsigned long)v, (unsigned)ADM_MAX_TORQUE_PERMIL);
            if ((uint32_t)v != (uint32_t)ADM_MAX_TORQUE_PERMIL)
            {
                printf("[WARN] 0x6072 回读不符，驱动器可能不认\r\n");
            }
        }
        s_adm_step = 7u;
        break;

    case 7u:
        /* TPDO1 映射 {0x6041, 0x6064} + 可选 0x6078，抑制时间清零 + 2 ms 事件定时。
         * 必须在 Pre-operational 下改映射，函数内部会自己退 PreOp。 */
        if (Dev_Joint_Tpdo1SetupPos() == 0u)
        {
            Adm_Fail("TPDO1 配置失败（没有位置反馈就没法跑导纳环）");
            return;
        }
#if (APP_JOINT_PVFC != 0u)
#if (APP_JOINT_SWEEP != 0u) && (SWEEP_CH_PT != 0u)
        /* RPDO1 = {控制字, 目标力矩 0x6071, 模式}，5 字节。函数内部自己退 PreOp
         * 再回来，传输类型会试着改 255（收到就生效）；改不动就每拍补一帧 SYNC。 */
        if (Dev_Joint_Rpdo1SetupTorque() == 0u)
        {
            Adm_Fail("RPDO1 力矩通道配置失败（力矩下发不通就出不了力）");
            return;
        }
#else
        /* RPDO1 = {控制字, 目标速度, 模式}，7 字节。函数内部自己退 PreOp 再回来，
         * 传输类型会试着改 255（收到就生效）；改不动就每拍补一帧 SYNC。 */
        if (Dev_Joint_Rpdo1SetupVel() == 0u)
        {
            Adm_Fail("RPDO1 速度通道配置失败（速度下发不通就出不了力）");
            return;
        }
#endif
#endif
        s_adm_step = 8u;
        break;

    case 8u:
        /* 使能前先预置目标：PP 下把 0x607A 钉在当前位置并让驱动器采信，
         * 否则它会拿上一轮残留的目标一路冲过去（0x8400 就是这么来的）；
         * PV 下把 0x60FF 目标速度清 0。 */
        if (!Adm_Rd(OD_POSITION_ACTUAL, 0u, &v))
        {
            Adm_Fail("读 0x6064 超时，拿不到起始位置");
            return;
        }
        s_adm_pos_ref   = (int32_t)v;
        s_adm_pos_fdb   = s_adm_pos_ref;
        s_adm_pos_cmd   = (float)s_adm_pos_ref;
        s_adm_pos_tgt   = (float)s_adm_pos_ref;
        s_adm_delta_pos = 0.0f;
        s_adm_delta_vel = 0.0f;
        s_adm_tau_grav  = App_Joint_GetGravityTorque(s_adm_pos_fdb);
#if (APP_JOINT_PVFC != 0u)
#if (APP_JOINT_SWEEP != 0u) && (SWEEP_CH_PT != 0u)
        printf("[ADM] 失能态位置 %ld counts (%.2f deg)，预置 0x6071=0\r\n",
               (long)s_adm_pos_ref, (double)COUNT_TO_DEG(s_adm_pos_ref));
#else
        printf("[ADM] 失能态位置 %ld counts (%.2f deg)，预置 0x60FF=0\r\n",
               (long)s_adm_pos_ref, (double)COUNT_TO_DEG(s_adm_pos_ref));
#endif
#else
        printf("[ADM] 失能态位置 %ld counts (%.2f deg)，预置 0x607A\r\n",
               (long)s_adm_pos_ref, (double)COUNT_TO_DEG(s_adm_pos_ref));
#endif

#if (APP_JOINT_PVFC != 0u)
#if (APP_JOINT_SWEEP != 0u) && (SWEEP_CH_PT != 0u)
        /* PT 下改为把目标力矩清零。必须用 SDO：此刻还在 PreOp，RPDO 帧会被
         * 驱动器直接丢掉，等 NMT Start 之后 0x6071 还是旧值，使能就会按它出力。 */
        s_sw_tau = 0;
        if (!Adm_Wr(OD_TARGET_TORQUE, 0u, 0u, 2u))
        {
            printf("[WARN] 使能前写 0x6071=0 失败 abort=0x%08lX，继续\r\n",
                   (unsigned long)Dev_Joint_SdoAbortCode());
        }
#else
        /* PV 下没有"预置目标位置"这回事，改为把目标速度清零。
         * 必须用 SDO：此刻还在 PreOp，RPDO 帧会被驱动器直接丢掉，
         * 等 NMT Start 之后 0x60FF 还是旧值，使能就会按那个速度跑。 */
        s_pvfc_vel = 0.0f;
        s_pvfc_cmd_prev = (float)s_adm_pos_ref;
        if (!Adm_Wr(OD_TARGET_VELOCITY, 0u, 0u, 4u))
        {
            printf("[WARN] 使能前写 0x60FF=0 失败 abort=0x%08lX，继续\r\n",
                   (unsigned long)Dev_Joint_SdoAbortCode());
        }
#endif
#else
        if (Adm_PpSend(s_adm_pos_ref) == 0u)
        {
            printf("[WARN] 使能前预置 0x607A 失败，继续（使能后会再钉一次）\r\n");
        }
#endif
        s_adm_step = 9u;
        break;

    case 9u:
        Adm_Wr(OD_CONTROLWORD, 0u, CW_SHUTDOWN, 2u);
        s_adm_step = 10u;
        break;

    case 10u:
        Adm_Wr(OD_CONTROLWORD, 0u, CW_SWITCH_ON, 2u);
        s_adm_step = 11u;
        break;

    case 11u:
        Adm_Wr(OD_CONTROLWORD, 0u, CW_ENABLE_OPERATION, 2u);
        s_adm_step = 12u;
        break;

    case 12u:
        if (!Adm_Rd(OD_STATUSWORD, 0u, &v))
        {
            Adm_Fail("使能后读状态字超时");
            return;
        }
        if ((v & SW_MASK_STATE) != SW_STATE_ENABLED)
        {
            printf("[FAIL] 没进 Operation enabled，状态字 0x%04lX（状态位 0x%02lX）\r\n",
                   (unsigned long)v, (unsigned long)(v & SW_MASK_STATE));
            printf("       查 STO_IN(PIN1)/STO_COM(PIN2) 是否短接、48V 是否到位\r\n");
            Adm_Fail("使能失败");
            return;
        }
        printf("[ADM] 已使能 0x%04lX\r\n", (unsigned long)v);

        /* 使能这一刻位置被驱动器保持住，读到的才是真值，用它重设基准；
         * PP 下立刻换点把 0x607A 钉住，PV 下把 0x60FF 写 0。 */
        if (!Adm_Rd(OD_POSITION_ACTUAL, 0u, &v))
        {
            Adm_Fail("使能后读 0x6064 超时");
            return;
        }
        printf("[ADM] 使能后位置 %ld counts (%.2f deg)，与失能态相差 %+ld counts\r\n",
               (long)(int32_t)v, (double)COUNT_TO_DEG((int32_t)v),
               (long)((int32_t)v - s_adm_pos_ref));

        s_adm_pos_ref   = (int32_t)v;
        s_adm_pos_fdb   = s_adm_pos_ref;
        s_adm_pos_cmd   = (float)s_adm_pos_ref;
        s_adm_pos_tgt   = (float)s_adm_pos_ref;
        s_adm_delta_pos = 0.0f;
        s_adm_delta_vel = 0.0f;
        s_adm_tau_grav  = App_Joint_GetGravityTorque(s_adm_pos_fdb);

#if (APP_JOINT_PVFC != 0u)
        s_pvfc_vel    = 0.0f;
        s_pvfc_seq    = 0u;
        s_pvfc_vel_pk = 0.0f;
        s_pvfc_cmd_prev = (float)s_adm_pos_ref;
#if (APP_JOINT_SWEEP != 0u) && (SWEEP_CH_PT != 0u)
        s_sw_tau = 0;
        if (!Adm_Wr(OD_TARGET_TORQUE, 0u, 0u, 2u))
        {
            Adm_Fail("使能后写 0x6071=0 失败");
            return;
        }
#else
        if (!Adm_Wr(OD_TARGET_VELOCITY, 0u, 0u, 4u))
        {
            Adm_Fail("使能后写 0x60FF=0 失败");
            return;
        }
#endif
#else
        if (Adm_PpSend(s_adm_pos_ref) == 0u)
        {
            Adm_Fail("使能后钉住 0x607A 失败");
            return;
        }
#endif
        printf("[ADM] 锚点 pos_ref = %ld counts (%.2f deg)，tau_grav = %+.4f N.m\r\n",
               (long)s_adm_pos_ref, (double)COUNT_TO_DEG(s_adm_pos_ref), (double)s_adm_tau_grav);
        s_adm_step = 13u;
        break;

    case 13u:
        /* NMT Start：PDO 只有 Operational 下才生效 */
        Dev_Joint_NmtStart(1u);
        HAL_Delay(20u);

#if (APP_JOINT_PVFC != 0u)
#if (APP_JOINT_SWEEP != 0u) && (SWEEP_CH_PT != 0u)
        /* PT：进 Operational 后再确认一次目标力矩 0，然后放开控制环；
         * 此时 RPDO 已通，ISR 每 2 ms 用 s_sw_tau 覆盖。 */
        Adm_Wr(OD_TARGET_TORQUE, 0u, 0u, 2u);
#else
        /* 进 Operational 之后再确认一次目标速度为 0，然后才放开控制环。
         * 此时 RPDO 已通，TIM3 ISR 每 2 ms 会用真实速度指令覆盖它，这一帧
         * 只是保证"从静止开始"，不会带着上一轮的残留速度启动。 */
        Adm_Wr(OD_TARGET_VELOCITY, 0u, 0u, 4u);
#endif
#endif

        s_adm_beat      = 0u;
        s_adm_pp_ok     = 0u;
        s_adm_pp_bad    = 0u;
        s_adm_pp_fail   = 0u;
        s_adm_tau_cnt   = 0u;
        s_adm_err_cnt   = 0u;
        s_adm_stop_rsn  = ADM_STOP_NONE;
        s_adm_pos_t     = uwTick;
        s_adm_mon_t     = uwTick;
        s_adm_run_t0    = uwTick;
        s_adm_tpdo_lc   = Dev_Joint_TpdoPosCount();
        s_adm_pos_home  = s_adm_pos_ref;      /* 软限位的绝对基准，之后不再动 */

        /* 每次启动都从 0 力开始，绝不复用上次的 F_cmd */
        s_fc_gear  = 0u;
        s_fc_tau_cmd  = 0.0f;
        s_fc_delta_pos  = 0.0f;
        s_fc_delta_prev = 0.0f;
        s_fc_tau_meas = 0.0f;
#if (APP_JOINT_JERKLIM != 0u)
        /* 同 hold 分支：三点取当前 d（此刻刚清 0），保证与积分器同源。 */
        s_jk_d1 = s_fc_delta_pos;
        s_jk_d2 = s_fc_delta_pos;
        s_jk_d3 = s_fc_delta_pos;
        s_jk_j  = 0.0f;
        s_jk_a  = 0.0f;
        s_jk_v  = 0.0f;
        s_jk_jpk = 0.0f;
        s_jk_apk = 0.0f;
        s_jk_spk   = 0.0f;
        s_jk_himin = 0.0f;
        s_jk_lomax = 0.0f;
        s_jk_band  = -1.0f;
        s_jk_thi   = 0.0f;
        s_jk_tlo   = 0.0f;
        s_jk_hi  = 0u;
        s_jk_lo  = 0u;
        s_jk_tr_w = 0u;
        s_jk_tr_n = 0u;
        s_jk_ebuf = 0.0f;
        s_jk_pkj  = 0.0f;
        s_jk_pkd  = 0.0f;
        s_jk_pka  = 0.0f;
        s_jk_pke  = 0.0f;
        s_jk_pkt  = 0u;
        s_jk_pkf  = 0u;
#endif
        s_cap_n  = 0u;
        s_cap_w  = 0u;
        s_fc_log_n    = 0u;
        s_fc_log_w    = 0u;
        s_fc_log_div  = 0u;
        s_fc_log_frz  = 0u;
        s_fc_log_hold = 0u;
        s_fc_log_ct   = 0u;
        s_fc_log_velp = 0;
        s_fc_log_tt   = 0u;
        s_fc_log_t0   = uwTick;
        s_adm_live_t  = uwTick;

        /* RPDO 成功/失败是两个全局，原来没清，第二轮把第一轮的算进来了
         * （实测"成功 14736" = 6558 + 8178）。清零后这个数才对得上递推拍数。 */
        s_pvfc_txok  = 0u;
        s_pvfc_txbad = 0u;

        s_back_prev  = 0.0f;
        s_back_beat  = 0u;
        s_back_evt   = 0u;
        s_back_run   = 0;
        s_back_max   = 0;
        s_back_max_t = 0u;
        s_back_max_f = 0.0f;
        s_back_big   = 0u;
        s_back_mid   = 0u;
        s_back_sml   = 0u;

        s_adm_tgt_prev = (int32_t)s_adm_pos_tgt;
        s_adm_jump_pk  = 0;
        s_adm_err_pk   = 0;
        s_adm_vel_at_pk = 0;

        /* TIM3 提到 1 kHz：PSC 固定 71（1 MHz），ARR 从 10000-1 改成 999 */
        htim3.Instance->ARR = (uint32_t)(ADM_TIM_ARR - 1u);
        htim3.Instance->EGR = TIM_EGR_UG;
        __HAL_TIM_SET_COUNTER(&htim3, 0u);
        __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);
        HAL_TIM_Base_Start_IT(&htim3);

#if (ADM_SELFTEST_MS > 0u)
        s_adm_hold   = 1u;
        s_adm_hold_t = uwTick;
        printf("[ADM] 静态保持自检 %u ms：目标钉死在 %ld，看驱动器会不会自己报错\r\n",
               (unsigned)ADM_SELFTEST_MS, (long)s_adm_pos_ref);
#endif

#if (FC_RAMP_EN != 0u)
        s_fc_ramp_ref  = (float)s_adm_pos_ref;
        s_fc_ramp_tick = 0u;
#endif

#if (APP_JOINT_LAT != 0u)
        Adm_Lat_Reset();
        printf("[LAT] 延迟测试：静置 %u ms 后 0x60FF 阶跃 %.0f counts/s，%u 轮正反交替\r\n",
               (unsigned)LAT_SETTLE_MS, (double)LAT_VEL, (unsigned)LAT_ROUNDS);
        printf("[LAT] 0x6083 = %.0e -> 0 到 %.0f counts/s 是 %.1f ms 斜坡\r\n",
               (double)LAT_PROF_ACC, (double)LAT_VEL,
               (double)(LAT_VEL / (float)LAT_PROF_ACC * 1000.0f));
#endif

#if (APP_JOINT_SWEEP != 0u)
        Adm_SweepReset();
#endif
        s_adm_run  = 1u;
        s_adm_step = ADM_STEP_RUN;
#if (APP_JOINT_LAT != 0u)
        printf("[LAT] 已启动：静置 %u ms 后开始，KEY0 随时停\r\n", (unsigned)LAT_SETTLE_MS);
#elif (APP_JOINT_SWEEP != 0u)
#if (SWEEP_CH_PT != 0u)
        printf("[SWEEP] 已启动（PT 力矩通道 0x6071）：静置 %u ms，然后 %u 个频点 x (停 %u ms + 采 %u ms)；跑完自动停，KEY0 随时停\r\n",
               (unsigned)SWEEP_WAIT_MS, (unsigned)SWEEP_NF,
               (unsigned)SWEEP_REST_MS, (unsigned)SWEEP_CAP_MS);
        printf("[SWEEP] 幅值恒定 %.0f permil（约 %.2f N.m）；臂靠静摩擦站住不应动，位置越 ±%.0f deg 即停\r\n",
               (double)s_sw_a[0], (double)(s_sw_a[0] / 32.1f), 5.0);
#else
        printf("[SWEEP] 已启动：静置 %u ms，然后 %u 个频点 x (停 %u ms + 采 %u ms)；跑完自动停，KEY0 随时停\r\n",
               (unsigned)SWEEP_WAIT_MS, (unsigned)SWEEP_NF,
               (unsigned)SWEEP_REST_MS, (unsigned)SWEEP_CAP_MS);
#endif
        if (Dev_Joint_TpdoCurCount() == 0u)
            printf("[SWEEP] !! 0x6078 电流帧一帧没收到，电流那几列会全是 0\r\n");
#else
        /* 当前生效的重力矩模型：跑之前先核这一行，换负载忘了改宏会立刻看出来 */
        printf("[ADM] 重力模型 %s：R=%.3f N.m  零点 %.2f deg（deg_mech %+.2f）\r\n",
               (APP_GRAV_5KG != 0) ? "5kg" : "空载",
               (double)sqrtf(GRAV_A * GRAV_A + GRAV_B * GRAV_B),
               (double)(atan2f(-GRAV_A, GRAV_B) * 57.2957795f),
               (double)(atan2f(-GRAV_A, GRAV_B) * 57.2957795f) -
               (double)COUNT_TO_DEG((float)APP_ZERO_CNT));
        printf("[ADM] 力环 = 二阶导纳 M=%.7f B=%.6f K=%.3e M/B=%.3f s\r\n",
               (double)FC_MASS_M, (double)FC_MASS_B, (double)FC_K_STIFF,
               (double)(FC_MASS_M / FC_MASS_B));
        if (FC_K_STIFF > 0.0f)
            printf("[ADM] [ OK ] 力环已启动（K=%.2f N.m/rad，F_cmd 全程 0）KEY0 停机\r\n",
                   (double)(FC_K_STIFF * 83447.0f));
        else
            printf("[ADM] [ OK ] 力环已启动（K=0）。KEY1 加力/减力，KEY0 停机\r\n");
#if (APP_JOINT_JERKLIM != 0u)
#if (APP_JOINT_JERKLIM == 1)
        printf("[ADM] jerk 限幅 = cP（论文式 28，上限随加速度滑动）J=%.0f Jy=%.0f Js=%.0f H=%.0f P=%.3f\r\n",
               (double)JK_J, (double)JK_JY, (double)JK_JS, (double)JK_H, (double)JK_P);
#else
        printf("[ADM] jerk 限幅 = cN（固定 [-J,J]，论文里的对照组）J=%.0f\r\n", (double)JK_J);
#endif
#endif
        printf("[ADM]   运行期每秒一行摘要；完整波形停机回放（%u ms 一行，最多 %u 行）\r\n",
               (unsigned)(2u * (uint16_t)FC_LOG_DIV), (unsigned)FC_LOG_N);
        printf("[ADM]   回放列：t_ms | F_mNm | err | fdb | travel | vel\r\n");
        printf("[ADM]   每秒摘要末尾 I = 0x6078 实际力矩 [permil 额定]；[CAP] 的「电流」行是它的 15~20 Hz 带通 std\r\n");
        printf("[ADM]   travel = cmd - pos_ref，积分器把指令推出了多远（counts）\r\n");
#if (APP_JOINT_PVFC != 0u)
#if (PVFC_VEL_SRC == 0u)
        printf("[ADM]   vel = 速度指令 counts/s = Kp*(cmd-fdb)\r\n");
#else
        printf("[ADM]   vel = 速度指令 counts/s = d(pos_cmd)/dt\r\n");
#endif
#endif
        printf("[ADM]   F_cmd = KEY1 设定的期望出力；F_meas = 臂实际出力 = -(传感器-重力)\r\n");
        printf("[ADM]   e_F   = F_cmd - F_meas，你下多少 vs 臂出多少，归零才算追上\r\n");
        printf("[ADM]   err = cmd - fdb，既是跟随误差，也是“指令超前实际多少”的实时读数\r\n");
        if (FC_K_STIFF > 0.0f)
        {
#if (FC_RAMP_EN != 0u)
            printf("[ADM]   实验二：把臂停在挡块前 2~3 deg，启动后 pd 自己以 %.3f deg/s 蹭上去\r\n",
                   (double)FC_RAMP_DPS);
            printf("[ADM]   未撞：travel 稳在 -0.29 deg 上下（导纳速度误差 B*v/K），不动就不该涨\r\n");
            printf("[ADM]   撞上：travel 继续变负、F_meas 开始爬（理论 0.01 N.m/s），撑 3~5 s 再按 KEY0\r\n");
            printf("[ADM]   全程不要去推它，手放开\r\n");
#else
            printf("[ADM]   实验一：K=%.2f N.m/rad，pd 全程不动，F_cmd 全程 0\r\n",
                   (double)(FC_K_STIFF * 83447.0f));
            printf("[ADM]   操作：手推末端 6 s（推飞、反复撞都行）-> 然后握住不动 4 s\r\n");
            printf("[ADM]   判据：cN / cP 的位置、滤波前力、电流 std 比值，对照论文 3.7 / 8.9 / 8.9\r\n");
#endif
        }
        else
        {
            printf("[ADM]   当前 F_cmd = 0.0 N.m。挡块在 41 deg 以内都会自己找过去，再按 KEY1\r\n");
            printf("[ADM]   注意：自由空间里稳态速度 v = F_cmd/FC_MASS_B"
                   "（0.3 档 %.1f deg/s，1.0 档 %.1f deg/s），不是故障\r\n",
                   (double)COUNT_TO_DEG(0.3f / FC_MASS_B),
                   (double)COUNT_TO_DEG(1.0f / FC_MASS_B));
        }
#endif
        break;

    default:
        s_adm_step = ADM_STEP_IDLE;
        break;
    }
}

/* =====================================================================
 *  导纳控制 · 对外接口
 * ===================================================================== */
void App_Joint_Adm_Start(void)
{
    if (s_adm_step != ADM_STEP_IDLE) return;

    s_adm_stop_rsn = ADM_STOP_NONE;
    s_adm_step_t   = uwTick;
    s_adm_step     = 1u;

    /* 上一次停机如果没收干净，通道可能还挂在 WAIT 上 */
    Dev_Joint_SdoReset();
    s_adm_sw_last = 0xFFFFu;
    s_adm_hold    = 0u;
    s_adm_pp_sent = 0;
}

/* =====================================================================
 *  五、停机与查询
 * ===================================================================== */

void App_Joint_Adm_Stop(void)
{
    uint32_t v = 0u;
    uint8_t  was_run;

    if (s_adm_step == ADM_STEP_IDLE) return;

    was_run   = (s_adm_step == ADM_STEP_RUN) ? 1u : 0u;
    s_adm_run = 0u;
    HAL_TIM_Base_Stop_IT(&htim3);

    /* 先清 SDO 残留：停定时器那一刻可能还有一帧在飞，
     * 不清掉的话下面每一条诊断读都会立刻失败。 */
    Dev_Joint_SdoReset();
    HAL_Delay(2u);

    if (was_run != 0u)
    {
        /* 不立刻失能：先让内环在原地刹住，再走 SHUTDOWN，
         * 避免松手瞬间关节靠抱闸硬停。 */
#if (APP_JOINT_PVFC != 0u)
        /* ---- PV 的"停"：连发 5 帧 vel=0 ----
         * 让速度环把残余速度吃掉再走 SHUTDOWN，避免带速失能。
         * 不能像 PP 那样"钉住目标位置"——PV 根本没有位置目标。 */
        {
            uint8_t i;
            if (Adm_Rd(OD_POSITION_ACTUAL, 0u, &v)) s_adm_pos_fdb = (int32_t)v;
            for (i = 0u; i < 5u; i++)
            {
#if (APP_JOINT_SWEEP != 0u) && (SWEEP_CH_PT != 0u)
                Dev_Joint_Rpdo1SendTorque(CW_ENABLE_OPERATION, 0, (int8_t)JOINT_MODE_PT);
#else
                Dev_Joint_Rpdo1Send(CW_ENABLE_OPERATION, 0, (int8_t)JOINT_MODE_PV);
#endif
                HAL_Delay(2u);
            }
#if (APP_JOINT_SWEEP != 0u) && (SWEEP_CH_PT != 0u)
            printf("[ADM] 已连发 5 帧 力矩=0，等 150 ms\r\n");
#else
            printf("[ADM] 已连发 5 帧 vel=0，等 150 ms 刹住\r\n");
#endif
            HAL_Delay(150u);
        }
#else
        /* ---- PP 的"停"就是把目标钉在当前实际位置 ---- */
        if (Adm_Rd(OD_POSITION_ACTUAL, 0u, &v))
        {
            s_adm_pos_fdb = (int32_t)v;
            if (Adm_PpSend((int32_t)v) == 0u)
                printf("[ADM] 停机时钉住 0x607A 失败，直接走失能\r\n");
            else
                printf("[ADM] 已把目标钉在 %ld counts，等 150 ms 刹住\r\n", (long)(int32_t)v);
            HAL_Delay(150u);
        }
#endif

        /* ---- 停机前回读驱动器（ISR 已停，不占通道）---- */
        if (Adm_Rd(OD_STATUSWORD, 0u, &v))
        {
            s_adm_sw_last = (uint16_t)v;
            printf("[ADM] 0x6041 状态字 = 0x%04lX%s\r\n", (unsigned long)v,
                   ((v & SW_STATE_FAULT) != 0u) ? "   <-- bit3 故障，驱动器已断输出" : "");
            if ((v & SW_STATE_FAULT) != 0u) s_adm_stop_rsn = ADM_STOP_DRV_FAULT;
        }
        else
        {
            printf("[ADM] 0x6041 读失败\r\n");
        }

        if (Adm_Rd(OD_ERROR_CODE, 0u, &v))
        {
            s_adm_drv_err = v;
            printf("[ADM] 0x603F 故障码 = 0x%04lX (%s)\r\n",
                   (unsigned long)(v & 0xFFFFu), Adm_DrvFaultName(v));
        }
        else
        {
            printf("[ADM] 0x603F 读失败\r\n");
        }

#if (APP_JOINT_PVFC != 0u)
#if (APP_JOINT_SWEEP != 0u) && (SWEEP_CH_PT != 0u)
        /* PT：确认目标力矩已清 0 */
        if (Adm_Rd(OD_TARGET_TORQUE, 0u, &v))
            printf("[ADM] 0x6071 目标力矩 = %d permil\r\n", (int)(int16_t)v);
        else
            printf("[ADM] 0x6071 读失败\r\n");
#else
        /* PV 下 0x607A 根本没人写，读到的是上一轮 PP 的残留值，
         * 拿它和 0x6064 相减只会让人以为“差了 7000 counts 没跟上”。
         * 真正该看的是目标速度有没有清零。 */
        if (Adm_Rd(OD_TARGET_VELOCITY, 0u, &v))
            printf("[ADM] 0x60FF 目标速度 = %ld counts/s（PV 不用 0x607A）\r\n",
                   (long)(int32_t)v);
        else
            printf("[ADM] 0x60FF 读失败\r\n");
#endif
#else
        if (Adm_Rd(OD_TARGET_POSITION, 0u, &v))
            printf("[ADM] 0x607A 目标 = %ld  0x6064 实际 = %ld  差 %+ld counts\r\n",
                   (long)(int32_t)v, (long)s_adm_pos_fdb,
                   (long)((int32_t)v - s_adm_pos_fdb));
        else
            printf("[ADM] 0x607A 读失败\r\n");
#endif

        if (Adm_Rd(OD_FOLLOWING_ERR, 0u, &v))
            printf("[ADM] 0x6065 跟随误差窗口 = %lu counts (%.1f deg)\r\n",
                   (unsigned long)v, (double)COUNT_TO_DEG((int32_t)v));

        if (Adm_Rd(OD_TORQUE_ACTUAL, 0u, &v))
            printf("[ADM] 0x6077 实际力矩 = %d ‰额定  (0 = 完全没出力)\r\n", (int)(int16_t)v);

        if (Adm_Rd(OD_VELOCITY_ACTUAL, 0u, &v))
            printf("[ADM] 0x606C 实际速度 = %ld counts/s\r\n", (long)(int32_t)v);

        printf("[ADM] TPDO1 累计 %lu 帧\r\n", (unsigned long)Dev_Joint_TpdoPosCount());
    }

    /* 失能。PP 下目标已经钉在原地，失能不会冲向任何点。 */
    Adm_Wr(OD_CONTROLWORD, 0u, CW_SHUTDOWN, 2u);

    Dev_Joint_SetPosFreeze(0u);          /* 交还 SDO 给 app_nj70 */

    printf("\r\n[ADM] ---- 已停止，原因: ");
    switch (s_adm_stop_rsn)
    {
    case ADM_STOP_KEY:  printf("按键\r\n");                          break;
    case ADM_STOP_TAU:  printf("力矩超 %.1f N.m\r\n", (double)ADM_TAU_LIMIT); break;
    case ADM_STOP_ERR:  printf("跟随误差超 %ld counts\r\n", (long)ADM_FOLLOW_ERR_MAX); break;
    case ADM_STOP_PP:   printf("PP 换点连续 %u 次失败（SDO 不通 / 驱动器拒绝）\r\n",
                               (unsigned)ADM_PP_FAIL_STOP); break;
    case ADM_STOP_FDB_LOST: printf("位置反馈断流（TPDO 不来帧）\r\n");  break;
    case ADM_STOP_DRV_FAULT:
        printf("驱动器自身故障 0x%04lX (%s)\r\n",
               (unsigned long)(s_adm_drv_err & 0xFFFFu), Adm_DrvFaultName(s_adm_drv_err));
        break;
    case ADM_STOP_STEP: printf("启动流程失败\r\n");                  break;
    case ADM_STOP_NOCT:
        printf("没顶到挡块：位移已超 %.0f counts (%.1f deg)，实测力仍低于 %.2f N.m\r\n",
               (double)FC_NO_CT_CNT, (double)COUNT_TO_DEG((int32_t)FC_NO_CT_CNT),
               (double)FC_NO_CT_TAU);
        printf("  力控在自由空间里只会一直往前爬，说明挡块不在 41 deg 行程内\r\n");
        break;
    case ADM_STOP_SWEEP: printf("扫频越限（位置或电流超安全线）\r\n");  break;
    case ADM_STOP_DONE:  printf("扫频跑完\r\n");                        break;
    default:            printf("未知\r\n");                          break;
    }

    if (was_run != 0u)
    {
#if (APP_JOINT_LAT != 0u)
        printf("[ADM] 延迟测试：RPDO 速度帧 成功 %lu 次 / 失败 %lu 次（没进递推）\r\n",
               (unsigned long)s_pvfc_txok, (unsigned long)s_pvfc_txbad);
#elif (APP_JOINT_SWEEP != 0u)
        printf("[SWEEP] 递推 %lu 拍(%u Hz) / RPDO 速度帧 成功 %lu 次 / 失败 %lu 次\r\n",
               (unsigned long)s_adm_beat, (unsigned)(ADM_ISR_HZ / ADM_SUB),
               (unsigned long)s_pvfc_txok, (unsigned long)s_pvfc_txbad);
#if (SWEEP_CH_PT != 0u)
        printf("[SWEEP] 力矩指令峰值 %d permil (%.2f N.m，PT 标定 32.1 permil/N.m)，0x6072 上限 %u permil\r\n",
               (int)s_sw_tpk, (double)((float)s_sw_tpk / 32.1f),
               (unsigned)ADM_MAX_TORQUE_PERMIL);
#else
        printf("[SWEEP] 速度指令峰值 %ld counts/s (%.2f deg/s)，上限 %.0f\r\n",
               (long)(int32_t)s_pvfc_vel_pk,
               (double)COUNT_TO_DEG((int32_t)s_pvfc_vel_pk), (double)PVFC_VEL_MAX);
#endif
        Adm_SweepReport();
        Adm_SweepRawDumpTail();
#else
#if (APP_JOINT_PVFC != 0u)
        printf("[ADM] 递推 %lu 拍(%u Hz) / RPDO 速度帧 成功 %lu 次 / 失败 %lu 次\r\n",
               (unsigned long)s_adm_beat, (unsigned)(ADM_ISR_HZ / ADM_SUB),
               (unsigned long)s_pvfc_txok, (unsigned long)s_pvfc_txbad);
        printf("[ADM] 速度指令峰值 %ld counts/s (%.2f deg/s)，上限 %.0f\r\n",
               (long)(int32_t)s_pvfc_vel_pk,
               (double)COUNT_TO_DEG((int32_t)s_pvfc_vel_pk), (double)PVFC_VEL_MAX);
#else
        printf("[ADM] 递推 %lu 拍(%u Hz) / 换点成功 %lu 次 / 失败 %lu 次\r\n",
               (unsigned long)s_adm_beat, (unsigned)(ADM_ISR_HZ / ADM_SUB),
               (unsigned long)s_adm_pp_ok, (unsigned long)s_adm_pp_bad);
#endif
        /* 单拍跳变上限：JERKLIM=0 时是 FC_DELTA_STEP = 24 counts（限斜率那一段）；
         * JERKLIM!=0 时那一段整个被 #if 排掉了，真正生效的是 jerk 限幅器里的
         * 速度上限 JK_V*DT = 250 counts。旧版无条件打 26，实测 162 看着像"超限 6 倍"，
         * 其实一直合法，白白让人去查一个不存在的故障。 */
#if (APP_JOINT_JERKLIM != 0u)
        printf("[ADM] 单拍位置指令跳变峰值 = %ld counts（当前上限 JK_V*DT = %ld）\r\n",
               (long)s_adm_jump_pk, (long)(int32_t)(JK_V * ADM_DT));
#else
        printf("[ADM] 单拍位置指令跳变峰值 = %ld counts（当前上限 FC_DELTA_STEP = %ld）\r\n",
               (long)s_adm_jump_pk, (long)(int32_t)FC_DELTA_STEP);
#endif
        printf("[ADM] |指令-反馈| 峰值 = %ld counts (%.1f deg)，出现在速度 %+ld counts/s 时\r\n",
               (long)s_adm_err_pk, (double)COUNT_TO_DEG(s_adm_err_pk), (long)s_adm_vel_at_pk);
        printf("[ADM] 净漂移 %+ld counts (%.3f deg)\r\n",
               (long)(s_adm_pos_fdb - s_adm_pos_home),
               (double)COUNT_TO_DEG(s_adm_pos_fdb - s_adm_pos_home));
#if (APP_JOINT_LAT == 0u)
        printf("[ADM] 力控：F_cmd = %+.2f N.m，停机前实测 %+.3f N.m，偏差 %+.2f N.m\r\n",
               (double)s_fc_tau_cmd, (double)s_fc_tau_meas, (double)(s_fc_tau_cmd - s_fc_tau_meas));
        Adm_CapReport();
        Adm_FcDump();

        /* 位置倒退汇总。判读：
         *   全是 <20 counts 的碎退       -> 噪声 / 跟随误差，不用管
         *   有 >=100 counts 的整段        -> 就是手上感觉到的"弹一下"
         *   最大那段 F_meas 接近 0        -> 传感器坏读数或撞击冲击（自由段）
         *   最大那段 F_meas 明显非 0      -> 粘滑（接触中） */
        printf("[ADM] 位置倒退：倒退 %lu 拍 / %lu 段，最大一段 %ld counts @ %lums（当时 F %+.2f N.m）\r\n",
               (unsigned long)s_back_beat, (unsigned long)s_back_evt,
               (long)s_back_max, (unsigned long)s_back_max_t, (double)s_back_max_f);
        printf("[ADM]   分段：>=100 counts %lu 段 / 20~100 %lu 段 / 3~20 %lu 段\r\n",
               (unsigned long)s_back_big, (unsigned long)s_back_mid, (unsigned long)s_back_sml);
#endif
#endif   /* APP_JOINT_LAT != 0 */
        App_NJ70_ComReport();   /* RS485 通信健康度：坏帧率 */
    }

    (void)Dev_Joint_SdoPoll(&v);
    s_adm_step     = ADM_STEP_IDLE;
    s_adm_stop_rsn = ADM_STOP_NONE;
}

/* 按键主动停机：单独一个入口，只为了把停机原因写成"按键" */
void App_Joint_Adm_StopKey(void)
{
    s_adm_stop_rsn = ADM_STOP_KEY;
    App_Joint_Adm_Stop();
}

uint8_t App_Joint_Adm_IsBusy(void)
{
    return (s_adm_step != ADM_STEP_IDLE) ? 1u : 0u;
}
/* =====================================================================
 *  六、主循环任务
 *  启动阶段 20 ms 一步；运行阶段每圈取 TPDO，ADM_STR_MS(40 ms) 跑看门狗和打印，
 *  PP 换点也在这里，PV 发帧在 TIM3 ISR。
 * ===================================================================== */
void App_Joint_Adm_Task(void)
{
    uint32_t v  = 0u;
    int32_t  err;
#if (APP_JOINT_PVFC == 0u)
    int32_t  tgt;          /* 只有 PP 换点用 */
#endif
    float    te;

    if (s_adm_step == ADM_STEP_IDLE) return;

    /* ---- 1. ISR 自己停了（不可能，留个兜底）---- */
    if (s_adm_step == ADM_STEP_RUN && s_adm_run == 0u)
    {
        App_Joint_Adm_Stop();
        return;
    }

    /* ---- 2. 启动阶段 ---- */
    if (s_adm_step != ADM_STEP_RUN)
    {
        if ((uwTick - s_adm_step_t) < 20u) return;
        s_adm_step_t = uwTick;
        App_Joint_Adm_Step();
        return;
    }

    /* ---- 2b. 位置反馈：每个主循环都取一次 ----
     * TPDO1 是 2 ms 一帧，以前只在 40 ms 节拍里取，位置实际只有 25 Hz，
     * 连带重力补偿、跟随误差看门狗、err 打印全被钉在 25 Hz。
     * 这里提到节流之前：主循环一圈 1~2 ms，位置基本跟得上 TPDO 帧率。
     * 只有一次 volatile 计数比较，不碰 SDO、不阻塞。 */
    Adm_PollTpdo();

#if (APP_JOINT_SWEEP != 0u)
    /* ---- 2c. 扫频：RUN 里 ISR 按表发正弦并解调，这里只管越限 / 跑完 / 进度。
     * 力控那套看门狗（扭矩 / 跟随误差 / 找挡块）在扫频里不成立，下面整段不走。 */
    Adm_SweepTask();
    return;
#endif

#if (APP_JOINT_PVFC != 0u)
    /* ---- 2c. PV：RPDO 已经移到 TIM3 中断里发（见 App_Joint_Adm_Isr），
     * 主循环不再发帧。100 Hz 时一圈 1~2 ms 还跟得上，500 Hz 下
     * printf 一行就要 5.2 ms，交给主循环必然整帧掉。 */
#endif

    /* ---- 3. 运行阶段：ADM_STR_MS 一拍（40 ms，见头文件 v_max 推导）---- */
    if ((uwTick - s_adm_mon_t) < ADM_STR_MS) return;
    s_adm_mon_t = uwTick;

#if (APP_JOINT_PVFC == 0u)
    /* ---- 3a. PP 换点 ----
     * 目标直接用递推出来的 pos_cmd，取整后下发。
     * 死区 2 counts：指令几乎不变时不用重复换点（省 SDO、也少一次 bit4 翻转）。 */
    tgt = (int32_t)s_adm_pos_tgt;
    {
        int32_t d = tgt - s_adm_pp_sent;
        if (d < 0) d = -d;

        if (d >= ADM_STR_DEADBAND)
        {
            if (Adm_PpSend(tgt) != 0u)
            {
                s_adm_pp_ok++;
                s_adm_pp_fail = 0u;
            }
            else
            {
                s_adm_pp_bad++;
                if (s_adm_pp_fail < 200u) s_adm_pp_fail++;
                if (s_adm_pp_fail >= ADM_PP_FAIL_STOP)
                {
                    s_adm_stop_rsn = ADM_STOP_PP;
                    App_Joint_Adm_Stop();
                    return;
                }
            }
        }
    }
#else
    /* ---- 3a. PV 下这里什么都不做 ----
     * 速度帧由 TIM3 ISR 按 500 Hz 发（见 App_Joint_Adm_Isr），不走 SDO，
     * 40 ms 节拍只剩看门狗和打印。 */
#endif

    /* ---- 静态保持自检到期：把环交还给导纳 ---- */
#if (ADM_SELFTEST_MS > 0u)
    if (s_adm_hold != 0u && (uwTick - s_adm_hold_t) >= ADM_SELFTEST_MS)
    {
        s_adm_hold = 0u;
        printf("[ADM] 静态保持自检通过：%u ms 内目标未动，驱动器无故障（0x6041=0x%04X）\r\n",
               (unsigned)ADM_SELFTEST_MS, (unsigned)s_adm_sw);
        printf("[ADM]   |err| 峰值 %ld counts (%.1f deg)，单拍跳变 %ld counts\r\n",
               (long)s_adm_err_pk, (double)COUNT_TO_DEG(s_adm_err_pk), (long)s_adm_jump_pk);
        s_adm_tgt_prev = (int32_t)s_adm_pos_tgt;
        s_adm_jump_pk  = 0;
        s_adm_err_pk   = 0;
        s_adm_vel_at_pk = 0;
    }
#else
    (void)s_adm_hold_t;      /* PV 下自检关闭，变量只为 PP 分支保留 */
#endif

    /* ---- 看门狗 0：驱动器自己还活着吗（状态字来自 TPDO，不占 SDO）---- */
    if (s_adm_sw != 0xFFFFu)
    {
        if (s_adm_sw_last == 0xFFFFu)
        {
            s_adm_sw_last = s_adm_sw;
        }
        else if (s_adm_sw != s_adm_sw_last)
        {
            if ((s_adm_sw & SW_STATE_FAULT) != 0u)
            {
                if (Adm_Rd(OD_ERROR_CODE, 0u, &v))
                {
                    s_adm_drv_err = v;
                    printf("[ADM] 驱动器故障 0x603F = 0x%04lX (%s)\r\n",
                           (unsigned long)(v & 0xFFFFu), Adm_DrvFaultName(v));
                }
                printf("[ADM] 运行中状态字 0x%04X -> 0x%04X\r\n",
                       (unsigned)s_adm_sw_last, (unsigned)s_adm_sw);
                s_adm_stop_rsn = ADM_STOP_DRV_FAULT;
                App_Joint_Adm_Stop();
                return;
            }
            /* PV 下 bit10/12/13 是模式相关位（目标到达 / 速度非零 / 跟随误差），
             * 速度过零就自己翻，实测一串 0x1637 <-> 0x0637 全是这个，不是故障。
             * 只有其它位变了才当事件打。 */
            if (((s_adm_sw ^ s_adm_sw_last) & 0xCBFFu) != 0u)
            {
                printf("[ADM] 运行中状态字 0x%04X -> 0x%04X\r\n",
                       (unsigned)s_adm_sw_last, (unsigned)s_adm_sw);
            }
            s_adm_sw_last = s_adm_sw;
        }
    }

    /* 重力矩已在 ISR 每拍算好（500 Hz）。这里不再重复计算，
     * 否则 40 ms 才刷一次，又把刚提上去的更新率拉回 25 Hz。 */

    /* ---- 看门狗 1：外力矩 ----
     * NJ70 夹在关节与连杆之间，读的是关节输出轴作用在连杆上的力矩，
     * 里面包含驱动器自己的出力。阈值用 ADM_TAU_LIMIT = FC_TAU_MAX = 8 N.m
     * （目标 0.3~2.0）；主节拍 40 ms 连续
     * ADM_TAU_STOP_CNT=10 拍（400 ms）才停。 */
    te = torque - s_adm_tau_grav;
    if (te > ADM_TAU_LIMIT || te < -ADM_TAU_LIMIT)
    {
        if (s_adm_tau_cnt < 200u) s_adm_tau_cnt++;
        if (s_adm_tau_cnt >= ADM_TAU_STOP_CNT)
        {
            s_adm_stop_rsn = ADM_STOP_TAU;
            App_Joint_Adm_Stop();
            return;
        }
    }
    else
    {
        s_adm_tau_cnt = 0u;
    }

    /* ---- 看门狗 2：位置反馈年龄（TPDO 断流）---- */
    if ((uwTick - s_adm_pos_t) > ADM_POS_AGE_STOP)
    {
        s_adm_stop_rsn = ADM_STOP_FDB_LOST;
        App_Joint_Adm_Stop();
        return;
    }

    /* ---- 看门狗 3：跟随误差（主节拍 40 ms 下连续 3 拍 = 120 ms）---- */
    err = (int32_t)s_adm_pos_tgt - s_adm_pos_fdb;   /* 驱动器真正感受到的偏差 */
    if (err > ADM_FOLLOW_ERR_MAX || err < -ADM_FOLLOW_ERR_MAX)
    {
        if (s_adm_err_cnt < 200u) s_adm_err_cnt++;
        if (s_adm_err_cnt >= 3u)
        {
            s_adm_stop_rsn = ADM_STOP_ERR;
            App_Joint_Adm_Stop();
            return;
        }
    }
    else
    {
        s_adm_err_cnt = 0u;
    }

    /* ---- 看门狗 4：找不到挡块 ----
     * 力控的本质是"力不够就往前挪"，没有挡块时误差恒等于 F_cmd，
     * 积分器会一直往前爬（K=0 时稳态速度 v = F_cmd/FC_MASS_B，0.3 N.m -> 34 deg/s）。
     * 以前靠位置上限无声卡死，看不出为什么不动。
     * 现在明确停机并报出"走了多远、力是多少"。 */
    if (s_adm_hold == 0u)
    {
        float d = s_adm_pos_cmd - (float)s_adm_pos_ref;
        float f = s_fc_tau_meas;

        if (d < 0.0f) d = -d;
        if (f < 0.0f) f = -f;

        if (d > FC_NO_CT_CNT && f < FC_NO_CT_TAU &&
            (s_fc_tau_cmd > 0.05f || s_fc_tau_cmd < -0.05f))
        {
            s_adm_stop_rsn = ADM_STOP_NOCT;
            App_Joint_Adm_Stop();
            return;
        }
    }

    /* ---- 力控波形：2026-12-11 挪到 Adm_Solve100 里按拍存 ----
     * 这里原来存 s_fc_log，被上面 ADM_STR_MS = 40 ms 的节流卡成 25 Hz。
     * 现在一行都不写，只留下面的每秒摘要。 */

#if (APP_JOINT_LAT != 0u)
    Adm_Lat_Task();
#else
    if ((uwTick - s_adm_live_t) >= FC_LIVE_MS)
    {
        s_adm_live_t = uwTick;

        printf("[FC] %5.1fs  F %+5.2f/%+5.2f  e %+5.2f  travel %6ld  vel %6ld  I %4d  ok %4lu\r\n",
               (double)((float)(uwTick - s_adm_run_t0) / 1000.0f),
               (double)s_fc_tau_cmd, (double)s_fc_tau_meas,
               (double)(s_fc_tau_cmd - s_fc_tau_meas),
               (long)((int32_t)s_adm_pos_cmd - s_adm_pos_ref),
               (long)(int32_t)s_pvfc_vel,
               (int)Dev_Joint_TpdoGetCur(),
               (unsigned long)s_pvfc_txok);
    }
#endif
}

/* KEY1 统一入口：切 F_cmd 档位。
 * 只在运行态允许改 —— 启动流程和静态自检期间 F_cmd 必须保持 0，
 * 否则自检那 2 s 会一边"钉死目标"一边往积分器里灌力指令。 */
void App_Joint_Adm_Key1(void)
{
#if (APP_JOINT_SWEEP != 0u)
    printf("[SWEEP] 扫频模式：只有 KEY0（启停）有效，KEY1 不切 F_cmd\r\n");
#else
    if (s_adm_step != ADM_STEP_RUN || s_adm_hold != 0u)
    {
        printf("[FC] 还在启动或静态自检，等\"静态保持自检通过\"那行出来再按\r\n");
        return;
    }

    {
        /* K != 0 时（论文那组）F_cmd 必须全程 0：K 一非零，稳态出力由位置定，
         * 不由力定，给力指令没有意义。 */
        uint8_t nxt = (uint8_t)((s_fc_gear + 1u) % FC_CMD_NUM);

        if ((FC_K_STIFF > 0.0f) && (s_fc_cmd_tab[nxt] > 0.05f))
        {
            printf("[FC] K=%.2e != 0（论文 K=1），F_cmd 必须全程 0\r\n", (double)FC_K_STIFF);
            return;
        }
        s_fc_gear = nxt;
        s_fc_tau_cmd = s_fc_cmd_tab[s_fc_gear];
    }

    printf("[FC] F_cmd = %.1f N.m（档 %u/%u），下一拍生效\r\n",
           (double)s_fc_tau_cmd,
           (unsigned)(s_fc_gear + 1u), (unsigned)FC_CMD_NUM);
#endif
}

/* =====================================================================
 *  八、重力矩补偿与扫角自检
 * ===================================================================== */

/* =====================================================================
 *  重力矩补偿
 *  拟合式 tau = A*cos(theta) + B*sin(theta) + C，theta 由位置 counts 换算。
 * ===================================================================== */

float App_Joint_GetGravityTorque(int32_t pos)
{
    float th = POS_TO_RAD(pos);
    return GRAV_A * cosf(th) + GRAV_B * sinf(th) + GRAV_C;
}
/* ---------------------------------------------------------------------
 *  重力矩扫角采集（PP 模式，0x6060 = 1）
 *
 *  流程：切 PP -> 设轮廓速度/加减速 -> 目标 = 当前位置 -> 06/07/0F 使能
 *        -> 依次走到 pos0-35 到 pos0+35 共 8 个点
 *        -> 每点等 bit10 后再稳 1.5 s，期间每 50 ms 采一次力矩取平均
 *
 *  输出：DATA,idx,target_deg,act_deg,counts,torque_Nm
 *  拟合用实测角度 act_deg，不用 target_deg（位置环有约 1.5 deg 静差）
 * ------------------------------------------------------------------- */
void App_Joint_GravScan_Task(void)
{
    static uint8_t  step   = 0;
    static uint32_t tick   = 0;
    uint32_t v      = 0;
    uint32_t period = 0;
    int32_t  pos    = 0;
    uint16_t sw     = 0;
    float    deg    = 0.0f;

    if (step == 99u) return;

    /* 采样阶段要快，其他阶段按 300 ms 节拍 */
    period = (step == 13u) ? SCAN_SAMPLE_MS : TEST_STEP_MS;
    if (uwTick - tick < period) return;
    tick = uwTick;

    switch (step)
    {
    case 0:     /* 等首帧力矩，再读状态字和起始位置 */
        if (s_t0 == 0u) s_t0 = uwTick;
        if (torque_first_flag == 0u)
        {
            if ((uwTick - s_t0) > 15000u)
            {
                printf("\r\n[FAIL] 传感器 15 s 没收到有效帧，App_NJ70_Task() 在跑吗\r\n");
                step = 99u;
            }
            return;
        }

        printf("\r\n---- 重力矩扫角采集（PP 模式）----\r\n");

        if (!Dev_Joint_SdoReadBlock(OD_STATUSWORD, 0, &v, 100))
        {
            printf("[FAIL] 读状态字超时\r\n");
            step = 99u;
            return;
        }
        printf("状态字 0x%04lX\r\n", (unsigned long)v);

        if (!Dev_Joint_SdoReadBlock(OD_POSITION_ACTUAL, 0, &v, 100))
        {
            printf("[FAIL] 读位置超时\r\n");
            step = 99u;
            return;
        }
        s_pos0 = (int32_t)v;
        printf("起始位置 %ld counts  (%.2f deg)\r\n",
               (long)s_pos0, (double)COUNT_TO_DEG(s_pos0));
        printf("扫角范围 %+.1f ~ %+.1f deg，共 %u 点，每点停 %u ms\r\n",
               (double)SCAN_START_DEG,
               (double)(SCAN_START_DEG + (SCAN_POINTS - 1) * SCAN_STEP_DEG),
               (unsigned)SCAN_POINTS, (unsigned)SCAN_SETTLE_MS);
        printf("当前读数 %.4f N.m（原始值，零偏会进拟合的 c）\r\n",
               (double)torque);
        step = 1u;
        break;

    case 1:     /* 切 PP */
        if (!Dev_Joint_SdoWriteBlock(OD_MODES_OF_OPERATION, 0, JOINT_MODE_PP, 1))
        {
            printf("[FAIL] 写 0x6060=1 失败  abort=0x%08lX\r\n",
                   (unsigned long)Dev_Joint_SdoAbortCode());
            step = 99u;
            return;
        }
        step = 2u;
        break;

    case 2:     /* 确认模式 */
        if (!Dev_Joint_SdoReadBlock(OD_MODE_DISPLAY, 0, &v, 100))
        {
            printf("[FAIL] 读 0x6061 超时\r\n");
            step = 99u;
            return;
        }
        printf("当前模式 %d\r\n", (int)(int8_t)v);
        if ((int8_t)v != JOINT_MODE_PP)
        {
            printf("[FAIL] 模式没有切到 1(PP)\r\n");
            step = 99u;
            return;
        }
        step = 3u;
        break;

    case 3:     /* 轮廓速度 */
        if (!Dev_Joint_SdoWriteBlock(OD_PROFILE_VELOCITY, 0, PROFILE_VEL, 4))
        {
            printf("[FAIL] 写 0x6081 失败\r\n");
            step = 99u;
            return;
        }
        printf("轮廓速度 %u counts/s (%.1f deg/s)\r\n",
               (unsigned int)PROFILE_VEL, (double)COUNT_TO_DEG((int32_t)PROFILE_VEL));
        step = 4u;
        break;

    case 4:     /* 加速度 */
        if (!Dev_Joint_SdoWriteBlock(OD_PROFILE_ACCEL, 0, PROFILE_ACC, 4))
        {
            printf("[FAIL] 写 0x6083 失败\r\n");
            step = 99u;
            return;
        }
        step = 5u;
        break;

    case 5:     /* 减速度 */
        if (!Dev_Joint_SdoWriteBlock(OD_PROFILE_DECEL, 0, PROFILE_ACC, 4))
        {
            printf("[FAIL] 写 0x6084 失败\r\n");
            step = 99u;
            return;
        }
        printf("加减速度 %u counts/s^2\r\n", (unsigned int)PROFILE_ACC);
        step = 6u;
        break;

    case 6:     /* 目标 = 当前位置，避免使能瞬间跳 */
        s_target = s_pos0;
        if (!Dev_Joint_SdoWriteBlock(OD_TARGET_POSITION, 0, (uint32_t)s_target, 4))
        {
            printf("[FAIL] 写 0x607A 失败\r\n");
            step = 99u;
            return;
        }
        step = 7u;
        break;

    case 7:     /* Shutdown */
        Dev_Joint_SdoWriteBlock(OD_CONTROLWORD, 0, CW_SHUTDOWN, 2);
        step = 8u;
        break;

    case 8:     /* Switch On */
        Dev_Joint_SdoWriteBlock(OD_CONTROLWORD, 0, CW_SWITCH_ON, 2);
        step = 9u;
        break;

    case 9:     /* Enable Operation */
        Dev_Joint_SdoWriteBlock(OD_CONTROLWORD, 0, CW_ENABLE_OPERATION, 2);
        step = 10u;
        break;

    case 10:    /* 确认使能 */
        if (!Dev_Joint_SdoReadBlock(OD_STATUSWORD, 0, &v, 100))
        {
            printf("[FAIL] 读状态字超时\r\n");
            step = 99u;
            return;
        }
        printf("状态字 0x%04lX  状态位 0x%02lX\r\n",
               (unsigned long)v, (unsigned long)(v & SW_MASK_STATE));

        if ((v & SW_MASK_STATE) != SW_STATE_ENABLED)
        {
            printf("[FAIL] 没进 Operation enabled(0x27)\r\n");
            printf("       查 STO_IN(PIN1)/STO_COM(PIN2) 是否短接、48V 是否到位\r\n");
            step = 99u;
            return;
        }

        printf("[ OK ] 已使能，开始扫角\r\n");
        printf("DATA,idx,target_deg,act_deg,counts,tau_Nm\r\n");
        s_scan_i = 0u;
        step = 11u;
        break;

    case 11:    /* 发第 s_scan_i 个点 */
        if (s_scan_i >= SCAN_POINTS)
        {
            step = 14u;
            break;
        }
        deg = SCAN_START_DEG + (float)s_scan_i * SCAN_STEP_DEG;
        s_target = s_pos0 + DEG_TO_COUNT(deg);

        Dev_Joint_SdoWriteBlock(OD_TARGET_POSITION, 0, (uint32_t)s_target, 4);
        Dev_Joint_SdoWriteBlock(OD_CONTROLWORD, 0, CW_ENABLE_OPERATION, 2);                    /* bit4 = 0 */
        Dev_Joint_SdoWriteBlock(OD_CONTROLWORD, 0, CW_ENABLE_OPERATION | CW_NEW_SETPOINT, 2);  /* bit4 上升沿 */

        printf("--> 第 %u 点  目标 %+6.1f deg  (%+8ld)\r\n",
               (unsigned)s_scan_i, (double)deg, (long)s_target);
        s_move_t = uwTick;
        step = 12u;
        break;

    case 12:    /* 等到位：先等 600ms 让 bit10 确实清 0 */
        if ((uwTick - s_move_t) < 600u) break;

        if (!Dev_Joint_SdoReadBlock(OD_STATUSWORD, 0, &v, 100))
        {
            printf("[WARN] 读状态字超时，跳过第 %u 点\r\n", (unsigned)s_scan_i);
            s_scan_i++;
            step = 11u;
            break;
        }
        sw = (uint16_t)v;

        if ((sw & 0x0400u) != 0u)           /* bit10 target reached */
        {
            s_settle_t = uwTick;
            s_sum_tau  = 0.0f;
            s_cnt_tau  = 0u;
            step = 13u;
            break;
        }
        if ((uwTick - s_move_t) > MOVE_TIMEOUT_MS)
        {
            printf("[WARN] 第 %u 点超时未到位，跳过\r\n", (unsigned)s_scan_i);
            s_scan_i++;
            step = 11u;
        }
        break;

    case 13:    /* 稳定期采样，50ms 一次 */
        s_sum_tau += torque;
        s_cnt_tau++;

        if ((uwTick - s_settle_t) < SCAN_SETTLE_MS) break;

        if (!Dev_Joint_SdoReadBlock(OD_POSITION_ACTUAL, 0, &v, 100))
        {
            printf("[WARN] 第 %u 点读位置超时\r\n", (unsigned)s_scan_i);
            s_scan_i++;
            step = 11u;
            break;
        }
        pos = (int32_t)v;
        printf("DATA,%u,%.2f,%.2f,%ld,%.4f\r\n",
               (unsigned)s_scan_i,
               (double)(SCAN_START_DEG + (float)s_scan_i * SCAN_STEP_DEG),
               (double)COUNT_TO_DEG(pos),
               (long)pos,
               s_cnt_tau ? (double)(s_sum_tau / (float)s_cnt_tau) : 0.0);

        s_scan_i++;
        step = 11u;
        break;

    case 14:    /* 汇总 */
        printf("---- 采集结束，共 %u 点 ----\r\n", (unsigned)SCAN_POINTS);
        printf("把 DATA 行贴出来，拟合 tau = a*cos(theta) + b*sin(theta) + c\r\n");
        printf("其中 c = 传感器零偏 + 装夹预紧，与角度无关\r\n");
        step = 99u;
        break;

    default:
        step = 99u;
        break;
    }
}

/* =====================================================================
 *  九、模块入口（main 主循环调用）
 * ===================================================================== */

/* =====================================================================
 *  周期任务：目前只做 SDO 超时检测（Dev_Joint_Task）
 * ===================================================================== */
void App_Joint_Task(void)
{
    Dev_Joint_Task();
}

/* =====================================================================
 *  十、手拨观察（临时测试，APP_JOINT_HANDPRINT = 1 时 main.c 走这条）
 *
 *  电机不使能，人手转 L 臂，每 APP_HPRINT_MS 打一行：
 *    HP,<t_ms>,<cnt_raw>,<cnt_abs>,<deg_abs>,<deg_mech>,<tau_raw>,<tau_filt>
 *  tau_raw 是滤波前、未扣重力的传感器原始值（认这一列），tau_filt 只做对照。
 *  位置用 SDO 直读，不走 20 Hz 缓存：非使能时 SDO 空闲，不会和 Adm_Task 抢。
 * ===================================================================== */
void App_Joint_HandPrint_Task(void)
{
    static uint32_t t = 0u;
    uint32_t v = 0u;
    int32_t  c;
    float    dm;

    if (torque_first_flag == 0u) return;              /* NJ70 还没出有效帧 */
    if ((uwTick - t) < APP_HPRINT_MS) return;
    t = uwTick;

    if (!Dev_Joint_SdoReadBlock(OD_POSITION_ACTUAL, 0u, &v, 20u)) return;

    c = (int32_t)v % APP_HPRINT_PER_REV;
    if (c < 0) c += APP_HPRINT_PER_REV;

    /* 相对机械零点的角度，折到 -180~+180：负 = 往负向偏，正 = 往正向偏 */
    dm = (float)(c - APP_ZERO_CNT) * 360.0f / (float)APP_HPRINT_PER_REV;
    if (dm > 180.0f)  dm -= 360.0f;
    if (dm < -180.0f) dm += 360.0f;

    printf("HP,%lu,%ld,%ld,%.3f,%.3f,%.4f,%.4f\r\n",
           (unsigned long)uwTick,
           (long)(int32_t)v,
           (long)c,
           (double)((float)c * 360.0f / (float)APP_HPRINT_PER_REV),
           (double)dm,
           (double)torque_raw,
           (double)torque);
}
