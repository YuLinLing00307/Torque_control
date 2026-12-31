#include "app_joint.h"
#include "app_nj70.h"
#include "app_sfc.h"
#include <math.h>
#include <stdio.h>

/* htim3 在 Core/Src/tim.c，main.h 里没有 extern，这里自己声明 */
extern TIM_HandleTypeDef htim3;

/* =====================================================================
 *  关节控制（SFC 复现分支）
 *
 *  500 Hz 递推在 TIM3 ISR 里做，算完速度指令直接发 RPDO：
 *      外力矩 tau_ext = (torque_raw - 重力矩) * ADM_TAU_SIGN
 *      vel_cmd = App_Sfc_Step(tau_ext, ADM_DT)   SFC 式(20)，输出 counts/s
 *      0x60FF = vel_cmd（限 +/-PVFC_VEL_MAX，±45 deg 软限位）
 *
 *  主循环负责取 TPDO、跑启动状态机、看门狗和停机诊断。
 *  两边只通过 volatile 变量通信。ISR 里不碰 SDO / printf / HAL_Delay。
 * ===================================================================== */

/* ---- 启动状态机 ---- */
#define ADM_STEP_IDLE    0u
#define ADM_STEP_RUN     30u

/* ---- 停机原因 ---- */
#define ADM_STOP_NONE      0u
#define ADM_STOP_KEY       1u    /* 按键主动停 */
#define ADM_STOP_TAU       2u    /* 外力矩超限 */
/* 3u 原为"位置偏差超限"，位置 ±45° 已改为只限位不停机，编号留空不重排 */
#define ADM_STOP_FDB_LOST  4u    /* TPDO 不来帧 */
#define ADM_STOP_STEP      5u    /* 启动流程失败 */
#define ADM_STOP_DRV_FAULT 6u    /* 驱动器自身故障（0x6041 bit3）*/

/* =====================================================================
 *  状态变量
 * ===================================================================== */

/* ---- 递推状态（ISR 写，主循环读）---- */
static volatile uint8_t  s_adm_run       = 0u;
static volatile uint32_t s_adm_beat      = 0u;
static volatile float    s_adm_tau_grav  = 0.0f;  /* 当前姿态重力矩 */

/* ---- PV 速度接口：ISR 算完直接发 ---- */
static volatile float    s_pvfc_vel    = 0.0f;    /* 速度指令 [counts/s]，ISR 写 */
static          uint32_t s_pvfc_txok   = 0u;
static          uint32_t s_pvfc_txbad  = 0u;
static volatile float    s_pvfc_vel_pk = 0.0f;    /* 速度指令幅值峰值 */

/* ---- 位置反馈 ---- */
static volatile int32_t s_adm_pos_ref   = 0;      /* 平衡位置，启动时定 */
static int32_t          s_adm_pos_home  = 0;      /* 启动锚点，算净漂移 */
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
static uint8_t  s_adm_mode_old = 8u;
static uint32_t s_adm_drv_err  = 0u;              /* 0x603F */
static uint32_t s_adm_live_t   = 0u;              /* 上次打 [SFC] 摘要的时刻 */
static uint8_t  s_tail_ready    = 0u;              /* Stop() 后有尾段待异步发送 */

/* ---- 波形记录（ISR 每 2 拍写一行，停机后由 app_link 异步发出）----
 * 2000 行 x 4 ms = 8 s 窗口；12 B/行 -> 24 KB RAM。 */
#define SFC_LOG_N         (2000u)
#define SFC_LOG_EVERY     (2u)

typedef struct
{
    uint16_t t_ms;      /* 相对启动 [ms] */
    int16_t  raw_mNm;   /* 补偿前且滤波前 torque_raw*SIGN [mN.m] */
    int16_t  f_mNm;     /* SFC 输入 tau_ext = raw - 重力 [mN.m]（扣死区之前） */
    int16_t  vel4;      /* 速度指令 /4 [counts/s] */
    int16_t  pos4;      /* (pos_fdb - 启动锚点) /4 [counts] */
    int16_t  cur;       /* 0x6078 实际力矩 [permil 额定] */
} sfc_log_row_t;

static sfc_log_row_t s_sfc_log[SFC_LOG_N];
static uint16_t s_sfc_log_n   = 0u;               /* 已写行数 */
static uint16_t s_sfc_log_w   = 0u;               /* 下一个写位置 */
static uint16_t s_sfc_log_div = 0u;               /* 分频计数 */
static uint16_t s_sfc_log_t   = 0u;               /* 记录用毫秒计数 */

/* =====================================================================
 *  一、SDO 薄封装（阻塞，只在主循环里用）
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
 *  二、启动流程辅助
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
 *  三、位置反馈
 * ===================================================================== */

/* 从 TPDO 取位置与状态字。没有新帧时什么都不做 ——
 * 一帧都没来过时绝不能把 0 当位置。
 * CAN 帧自带 CRC 且 DLC 固定，读数原样采用，不再设幅值 / 变化率门槛。 */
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

/* =====================================================================
 *  四、控制核心：500 Hz 递推 + TIM3 中断
 * ===================================================================== */

/* ---------------------------------------------------------------------
 *  500 Hz：控制递推（TIM3 每 1 ms 进来，第 2 次做一次）
 *  只算"这一拍应该发多少速度"，不碰 CAN、不碰 SDO。
 * ------------------------------------------------------------------- */
/* 相对启动锚点的位置 [counts]，折回 [-半圈, +半圈)。
 * pos_fdb - home 直接相减，万一编码器过零会跳一整圈，限位就会单边失效；
 * 快照、摘要、限位、净漂移、尾段全走这个函数。 */
static int32_t Adm_PosRel(int32_t pos)
{
    int32_t d = pos - s_adm_pos_home;

    if (d >  ADM_HALF_REV_CNT) d -= ADM_POS_PER_REV_CNT;
    if (d < -ADM_HALF_REV_CNT) d += ADM_POS_PER_REV_CNT;
    return d;
}

/* 写一行波形（ISR 里调用，只做赋值和整数转换，不碰 printf） */
static void Adm_SfcLog(float f, float vel)
{
    uint16_t idx;

    if (++s_sfc_log_div < (uint16_t)SFC_LOG_EVERY) return;
    s_sfc_log_div = 0u;

    idx = s_sfc_log_w;
    s_sfc_log[idx].t_ms    = s_sfc_log_t;
    s_sfc_log[idx].raw_mNm = (int16_t)((torque_raw * ADM_TAU_SIGN) * 1000.0f);
    s_sfc_log[idx].f_mNm   = (int16_t)(f * 1000.0f);
    s_sfc_log[idx].vel4  = (int16_t)(vel / 4.0f);
    s_sfc_log[idx].pos4  = (int16_t)(Adm_PosRel(s_adm_pos_fdb) / 4);
    s_sfc_log[idx].cur   = Dev_Joint_TpdoGetCur();
    s_sfc_log_w = (uint16_t)((idx + 1u) % (uint16_t)SFC_LOG_N);
    if (s_sfc_log_n < (uint16_t)SFC_LOG_N) s_sfc_log_n++;
    s_sfc_log_t = (uint16_t)(s_sfc_log_t + 2u * (uint16_t)SFC_LOG_EVERY);
}

static void Adm_Solve100(void)
{
    int32_t pos_err;
    float   tau_ext;
    float   vel_cmd;

    s_adm_beat++;

    /* 重力矩每拍现算，不能读主循环留下的旧值。
     * 它只取决于真实姿态，所以用 pos_fdb 不用指令，避免跟随误差变成伪外力。 */
    s_adm_tau_grav = App_Joint_GetGravityTorque(s_adm_pos_fdb);

    /* 外力矩 = 未滤波传感器读数 - 该姿态下的重力矩（与力控同符号约定）。
     * 用 torque_raw 绕开 NJ70 的 19.2 Hz 一阶低通（8.3 ms）；
     * 位置冻结后 torque_raw_after_comp 用的缓存位置不再更新，所以这里每拍现减重力。 */
    tau_ext = (torque_raw - s_adm_tau_grav) * ADM_TAU_SIGN;

    /* SFC 式(20)：输入 tau_ext [N.m]，输出 vel_cmd [counts/s] */
    vel_cmd = App_Sfc_Step(tau_ext, ADM_DT);

    /* 软限位：相对启动锚点的对称 ±ADM_POS_LIMIT_DEG（±45°）。
     * 越界时只把往外的速度指令置 0；反向照常放行（否则手推也回不来，锁死在边界）。
     * 同时复位 SFC 内部速度，免得状态里还存着越界速度、回到界内又冲出去。不停机。 */
    pos_err = Adm_PosRel(s_adm_pos_fdb);
    if (((pos_err >  ADM_POS_LIMIT_CNT) && (vel_cmd > 0.0f)) ||
        ((pos_err < -ADM_POS_LIMIT_CNT) && (vel_cmd < 0.0f)))
    {
        vel_cmd = 0.0f;
        App_Sfc_Reset();
    }

    if (vel_cmd >  PVFC_VEL_MAX) vel_cmd =  PVFC_VEL_MAX;
    if (vel_cmd < -PVFC_VEL_MAX) vel_cmd = -PVFC_VEL_MAX;

    s_pvfc_vel = vel_cmd;
    if (vel_cmd < 0.0f) { if (-vel_cmd > s_pvfc_vel_pk) s_pvfc_vel_pk = -vel_cmd; }
    else                { if ( vel_cmd > s_pvfc_vel_pk) s_pvfc_vel_pk =  vel_cmd; }

    Adm_SfcLog(tau_ext, vel_cmd);
}

/* ---------------------------------------------------------------------
 *  TIM3 中断入口（1 kHz，经 ADM_SUB 分频后递推）
 *  递推 + 发 RPDO。
 * ------------------------------------------------------------------- */
static void App_Joint_Adm_Isr(void)
{
    static uint8_t div = 0u;

    /* 位置反馈每拍都取。主循环被 printf 拖慢时，500 Hz 递推仍拿最新 TPDO。 */
    Adm_PollTpdo();

    if (s_adm_run == 0u) return;

    if (++div < ADM_SUB) return;
    div = 0u;

    Adm_Solve100();

    /* RPDO 在这里发。Bsp_Can_SendData 无空 mailbox 时立刻返回，不阻塞。
     * 没有空 mailbox 只计失败，不重试，下一拍 2 ms 后再发。 */
    if (Dev_Joint_Rpdo1Send(CW_ENABLE_OPERATION, (int32_t)s_pvfc_vel,
                            (int8_t)JOINT_MODE_PV) != 0u)
    {
        s_pvfc_txok++;
    }
    else
    {
        s_pvfc_txbad++;
    }

    if (Dev_Joint_RpdoNeedSync() != 0u) Dev_Joint_SyncSend();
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
 *  五、启动流程（20 ms 一步的非阻塞状态机）
 * ===================================================================== */

static void App_Joint_Adm_Step(void)
{
    uint32_t v = 0u;

    switch (s_adm_step)
    {
    case 1u:
        Dev_Joint_SetPosFreeze(1u);      /* 独占 SDO：挡住 app_nj70 的周期性位置读 */
        printf("\r\n[ADM] ===== 启动（PV 速度模式 · %u Hz 递推）=====\r\n",
               (unsigned)(ADM_ISR_HZ / ADM_SUB));
        printf("[ADM] 速度上限 +/-%.0f counts/s\r\n", (double)PVFC_VEL_MAX);
        printf("[ADM] %s n=%.1f m=%.2f mu=%.1f g=%.3f  力输入=torque_raw(未滤波)\r\n",
               (SFC_LINEAR != 0) ? "L-AC(线性)" : "SFC",
               (double)SFC_N, (double)SFC_M, (double)SFC_MU, (double)SFC_G);
        printf("[ADM] 输入死区 %.3f N.m + 零速吸住 %.3f rad/s；运行期每秒一行 [SFC] + 25 Hz 遥测帧，停机后二进制补发尾段 %u 行(4 ms/行)\r\n",
               (double)SFC_F_DZ, (double)SFC_V_ZERO, (unsigned)SFC_LOG_N);
        printf("[ADM] 打印口径：raw=补偿前且滤波前(torque_raw)*SIGN，grav=重力模型*SIGN，f=raw-grav=SFC 输入；SIGN=%+.0f\r\n",
               (double)ADM_TAU_SIGN);
        printf("[ADM] 看门狗：外力矩 %.1f N.m x %u 拍(400 ms) 停机；位置软限位 +/-%.0f deg (%ld counts，相对启动锚点)，越界只把往外速度清 0、不停机\r\n",
               (double)ADM_TAU_LIMIT, (unsigned)ADM_TAU_STOP_CNT,
               (double)ADM_POS_LIMIT_DEG, (long)ADM_POS_LIMIT_CNT);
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
         * 打印出来只作记录。这台机器上 IP / CSP / CSV 都试过，跑不起来。 */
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
        if (!Adm_Wr(OD_MODES_OF_OPERATION, 0u, JOINT_MODE_PV, 1u))
        {
            Adm_Fail("写 0x6060 = 3 (PV 速度模式) 失败");
            return;
        }
        s_adm_step = 4u;
        break;

    case 4u:
        if (!Adm_Rd(OD_MODE_DISPLAY, 0u, &v))
        {
            Adm_Fail("读 0x6061 超时");
            return;
        }
        printf("[ADM] 模式确认 %d (%s)\r\n", (int)(int8_t)v,
               ((int8_t)v == JOINT_MODE_PV) ? "PV 速度模式" : "不是 PV！");
        if ((int8_t)v != JOINT_MODE_PV)
        {
            Adm_Fail("模式没有切到 3 (PV)");
            return;
        }
        s_adm_step = 5u;
        break;

    case 5u:
        /* 0x6081 轮廓速度：保留写入，只给驱动器的速度规划一个上限。 */
        if (!Adm_Wr(OD_PROFILE_VELOCITY, 0u, (uint32_t)ADM_PROF_VEL, 4u))
        {
            printf("[WARN] 写 0x6081 失败 abort=0x%08lX\r\n",
                   (unsigned long)Dev_Joint_SdoAbortCode());
        }
        else if (Adm_Rd(OD_PROFILE_VELOCITY, 0u, &v))
        {
            printf("[ADM] 0x6081 轮廓速度 = %lu counts/s\r\n", (unsigned long)v);
        }
        s_adm_step = 6u;
        break;

    case 6u:
        /* PV 下 0x6083/0x6084 是目标速度的爬升率，3e7 让 2 ms 速度指令不被削顶。 */
        if (!Adm_Wr(OD_PROFILE_ACCEL, 0u, (uint32_t)ADM_PV_PROF_ACC, 4u))
            printf("[WARN] 写 0x6083 失败 abort=0x%08lX\r\n",
                   (unsigned long)Dev_Joint_SdoAbortCode());
        if (!Adm_Wr(OD_PROFILE_DECEL, 0u, (uint32_t)ADM_PV_PROF_ACC, 4u))
            printf("[WARN] 写 0x6084 失败 abort=0x%08lX\r\n",
                   (unsigned long)Dev_Joint_SdoAbortCode());
        if (Adm_Rd(OD_PROFILE_ACCEL, 0u, &v))
            printf("[ADM] 0x6083 轮廓加速度 = %lu counts/s^2（PV 速度指令爬升率）\r\n",
                   (unsigned long)v);
        if (Adm_Rd(OD_PROFILE_DECEL, 0u, &v))
            printf("[ADM] 0x6084 轮廓减速度 = %lu counts/s^2\r\n", (unsigned long)v);

        /* ---- 0x6072 最大力矩：不写就退回出厂 2 permil，电机纹丝不动 ---- */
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
            Adm_Fail("TPDO1 配置失败（没有位置反馈就没法跑控制环）");
            return;
        }
        /* RPDO1 = {控制字, 目标速度, 模式}，7 字节。函数内部自己退 PreOp
         * 再回来，传输类型会试着改 255（收到就生效）；改不动就每拍补 SYNC。 */
        if (Dev_Joint_Rpdo1SetupVel() == 0u)
        {
            Adm_Fail("RPDO1 速度通道配置失败（速度下发不通就出不了力）");
            return;
        }
        s_adm_step = 8u;
        break;

    case 8u:
        /* 使能前读当前位置作锚点，并把 0x60FF 目标速度清 0。
         * 必须用 SDO：此刻还在 PreOp，RPDO 帧会被驱动器直接丢掉，
         * 等 NMT Start 之后 0x60FF 还是旧值，使能就会按那个速度跑。 */
        if (!Adm_Rd(OD_POSITION_ACTUAL, 0u, &v))
        {
            Adm_Fail("读 0x6064 超时，拿不到起始位置");
            return;
        }
        s_adm_pos_ref  = (int32_t)v;
        s_adm_pos_fdb  = s_adm_pos_ref;
        s_adm_tau_grav = App_Joint_GetGravityTorque(s_adm_pos_fdb);
        printf("[ADM] 失能态位置 %ld counts (%.2f deg)，预置 0x60FF=0\r\n",
               (long)s_adm_pos_ref, (double)COUNT_TO_DEG(s_adm_pos_ref));

        s_pvfc_vel = 0.0f;
        if (!Adm_Wr(OD_TARGET_VELOCITY, 0u, 0u, 4u))
        {
            printf("[WARN] 使能前写 0x60FF=0 失败 abort=0x%08lX，继续\r\n",
                   (unsigned long)Dev_Joint_SdoAbortCode());
        }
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
         * 再把 0x60FF 写 0，从静止开始。 */
        if (!Adm_Rd(OD_POSITION_ACTUAL, 0u, &v))
        {
            Adm_Fail("使能后读 0x6064 超时");
            return;
        }
        printf("[ADM] 使能后位置 %ld counts (%.2f deg)，与失能态相差 %+ld counts\r\n",
               (long)(int32_t)v, (double)COUNT_TO_DEG((int32_t)v),
               (long)((int32_t)v - s_adm_pos_ref));

        s_adm_pos_ref  = (int32_t)v;
        s_adm_pos_fdb  = s_adm_pos_ref;
        s_adm_tau_grav = App_Joint_GetGravityTorque(s_adm_pos_fdb);

        s_pvfc_vel    = 0.0f;
        s_pvfc_vel_pk = 0.0f;
        if (!Adm_Wr(OD_TARGET_VELOCITY, 0u, 0u, 4u))
        {
            Adm_Fail("使能后写 0x60FF=0 失败");
            return;
        }
        printf("[ADM] 锚点 pos_ref = %ld counts (%.2f deg)，tau_grav = %+.4f N.m\r\n",
               (long)s_adm_pos_ref, (double)COUNT_TO_DEG(s_adm_pos_ref), (double)s_adm_tau_grav);
        s_adm_step = 13u;
        break;

    case 13u:
        /* NMT Start：PDO 只有 Operational 下才生效 */
        Dev_Joint_NmtStart(1u);
        HAL_Delay(20u);

        /* 进 Operational 后再确认一次目标速度为 0，然后才放开控制环。
         * 此时 RPDO 已通，TIM3 ISR 每 2 ms 会用真实速度指令覆盖它，这一帧
         * 只是保证"从静止开始"，不会带着上一轮的残留速度启动。 */
        Adm_Wr(OD_TARGET_VELOCITY, 0u, 0u, 4u);

        s_adm_beat      = 0u;
        s_adm_tau_cnt   = 0u;
        s_adm_stop_rsn  = ADM_STOP_NONE;
        s_adm_pos_t     = uwTick;
        s_adm_mon_t     = uwTick;
        s_adm_run_t0    = uwTick;
        s_adm_live_t    = uwTick;
        s_adm_tpdo_lc   = Dev_Joint_TpdoPosCount();
        s_adm_pos_home  = s_adm_pos_ref;      /* 限位绝对基准，之后不再动 */

        s_sfc_log_n     = 0u;                 /* 波形缓存从零开始 */
        s_sfc_log_w     = 0u;
        s_sfc_log_div   = 0u;
        s_sfc_log_t     = 0u;

        s_pvfc_vel     = 0.0f;
        s_pvfc_vel_pk  = 0.0f;
        s_pvfc_txok    = 0u;
        s_pvfc_txbad   = 0u;

        App_Sfc_Reset();      /* SFC 内部速度状态清零，从静止开始 */
        /* TIM3 提到 1 kHz：PSC 固定 71（1 MHz），ARR 从 10000-1 改成 999 */
        htim3.Instance->ARR = (uint32_t)(ADM_TIM_ARR - 1u);
        htim3.Instance->EGR = TIM_EGR_UG;
        __HAL_TIM_SET_COUNTER(&htim3, 0u);
        __HAL_TIM_CLEAR_FLAG(&htim3, TIM_FLAG_UPDATE);
        HAL_TIM_Base_Start_IT(&htim3);

        s_adm_run  = 1u;
        s_adm_step = ADM_STEP_RUN;

        /* 当前生效的重力矩模型：跑之前先核这一行，换负载忘了改宏会立刻看出来 */
        printf("[ADM] 重力模型 %s：R=%.3f N.m  零点 %.2f deg\r\n",
               (APP_GRAV_5KG != 0) ? "5kg" : "空载",
               (double)sqrtf(GRAV_A * GRAV_A + GRAV_B * GRAV_B),
               (double)(atan2f(-GRAV_A, GRAV_B) * 57.2957795f));
        printf("[ADM] [ OK ] 已启动，KEY0 停机\r\n");
        break;

    default:
        s_adm_step = ADM_STEP_IDLE;
        break;
    }
}

/* =====================================================================
 *  六、对外接口与停机
 * ===================================================================== */

void App_Joint_Adm_Start(void)
{
    if (s_adm_step != ADM_STEP_IDLE) return;

    s_adm_stop_rsn = ADM_STOP_NONE;
    s_tail_ready   = 0u;            /* 新一轮启动，丢掉上次没发完的尾段 */
    s_adm_step_t   = uwTick;
    s_adm_step     = 1u;

    /* 上一次停机如果没收干净，通道可能还挂在 WAIT 上 */
    Dev_Joint_SdoReset();
    s_adm_sw_last = 0xFFFFu;
}

void App_Joint_Adm_Stop(void)
{
    uint32_t v = 0u;
    uint8_t  was_run;

    if (s_adm_step == ADM_STEP_IDLE) return;

    was_run   = (s_adm_step == ADM_STEP_RUN) ? 1u : 0u;
    s_adm_run = 0u;
    HAL_TIM_Base_Stop_IT(&htim3);
    App_Sfc_Reset();

    /* 先清 SDO 残留：停定时器那一刻可能还有一帧在飞，
     * 不清掉的话下面每一条诊断读都会立刻失败。 */
    Dev_Joint_SdoReset();
    HAL_Delay(2u);

    if (was_run != 0u)
    {
        uint8_t i;

        /* ---- PV 的"停"：连发 5 帧 vel=0 ----
         * 让速度环把残余速度吃掉再走 SHUTDOWN，避免带速失能。
         * 不能像 PP 那样"钉住目标位置"——PV 没有位置目标。 */
        if (Adm_Rd(OD_POSITION_ACTUAL, 0u, &v)) s_adm_pos_fdb = (int32_t)v;
        for (i = 0u; i < 5u; i++)
        {
            Dev_Joint_Rpdo1Send(CW_ENABLE_OPERATION, 0, (int8_t)JOINT_MODE_PV);
            HAL_Delay(2u);
        }
        printf("[ADM] 已连发 5 帧 vel=0，等 150 ms 刹住\r\n");
        HAL_Delay(150u);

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

        /* PV 下 0x607A 根本没人写，真正该看的是目标速度有没有清零。 */
        if (Adm_Rd(OD_TARGET_VELOCITY, 0u, &v))
            printf("[ADM] 0x60FF 目标速度 = %ld counts/s（PV 不用 0x607A）\r\n",
                   (long)(int32_t)v);
        else
            printf("[ADM] 0x60FF 读失败\r\n");

        if (Adm_Rd(OD_FOLLOWING_ERR, 0u, &v))
            printf("[ADM] 0x6065 跟随误差窗口 = %lu counts (%.1f deg)\r\n",
                   (unsigned long)v, (double)COUNT_TO_DEG((int32_t)v));

        if (Adm_Rd(OD_TORQUE_ACTUAL, 0u, &v))
            printf("[ADM] 0x6077 实际力矩 = %d permil 额定  (0 = 完全没出力)\r\n",
                   (int)(int16_t)v);

        if (Adm_Rd(OD_VELOCITY_ACTUAL, 0u, &v))
            printf("[ADM] 0x606C 实际速度 = %ld counts/s\r\n", (long)(int32_t)v);

        printf("[ADM] TPDO1 累计 %lu 帧\r\n", (unsigned long)Dev_Joint_TpdoPosCount());
    }

    /* 失能。目标速度已经是 0，失能不会带速。 */
    Adm_Wr(OD_CONTROLWORD, 0u, CW_SHUTDOWN, 2u);

    Dev_Joint_SetPosFreeze(0u);          /* 交还 SDO 给 app_nj70 */

    printf("\r\n[ADM] ---- 已停止，原因: ");
    switch (s_adm_stop_rsn)
    {
    case ADM_STOP_KEY:  printf("按键\r\n");                            break;
    case ADM_STOP_TAU:  printf("外力矩超 %.1f N.m\r\n", (double)ADM_TAU_LIMIT); break;
    case ADM_STOP_FDB_LOST: printf("位置反馈断流（TPDO 不来帧）\r\n");  break;
    case ADM_STOP_DRV_FAULT:
        printf("驱动器自身故障 0x%04lX (%s)\r\n",
               (unsigned long)(s_adm_drv_err & 0xFFFFu), Adm_DrvFaultName(s_adm_drv_err));
        break;
    case ADM_STOP_STEP: printf("启动流程失败\r\n");                  break;
    default:            printf("未知\r\n");                          break;
    }

    if (was_run != 0u)
    {
        printf("[ADM] 递推 %lu 拍(%u Hz) / RPDO 速度帧 成功 %lu 次 / 失败 %lu 次\r\n",
               (unsigned long)s_adm_beat, (unsigned)(ADM_ISR_HZ / ADM_SUB),
               (unsigned long)s_pvfc_txok, (unsigned long)s_pvfc_txbad);
        printf("[ADM] 速度指令峰值 %ld counts/s (%.2f deg/s)，上限 %.0f\r\n",
               (long)(int32_t)s_pvfc_vel_pk,
               (double)COUNT_TO_DEG((int32_t)s_pvfc_vel_pk), (double)PVFC_VEL_MAX);
        printf("[ADM] 净漂移 %+ld counts (%.3f deg)，运行 %.1f s\r\n",
               (long)Adm_PosRel(s_adm_pos_fdb),
               (double)COUNT_TO_DEG(Adm_PosRel(s_adm_pos_fdb)),
               (double)((float)(uwTick - s_adm_run_t0) / 1000.0f));
        App_NJ70_ComReport();   /* RS485 通信健康度：坏帧率 */
    }

    /* 尾段缓存不在这里同步回放（2000 行文本会卡住主循环），
     * 置标志交给 app_link.c 停机后异步发 24 B 尾段帧。 */
    s_tail_ready = ((was_run != 0u) && (s_sfc_log_n != 0u)) ? 1u : 0u;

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
 *  七、主循环任务
 *  启动阶段 20 ms 一步；运行阶段每圈取 TPDO，ADM_MON_MS(40 ms) 跑看门狗。
 *  速度帧在 TIM3 ISR 发。
 * ===================================================================== */
void App_Joint_Adm_Task(void)
{
    uint32_t v = 0u;
    float    te;

    if (s_adm_step == ADM_STEP_IDLE) return;

    /* ---- 1. ISR 自己停了（不可能，留个兜底）---- */
    if ((s_adm_step == ADM_STEP_RUN) && (s_adm_run == 0u))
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

    /* ---- 3. 位置反馈：每个主循环都取一次 ----
     * TPDO1 是 2 ms 一帧，位置、状态字和重力补偿都跟着最新帧走。 */
    Adm_PollTpdo();

    /* ---- 4. 运行阶段看门狗：ADM_MON_MS 一拍（40 ms）---- */
    if ((uwTick - s_adm_mon_t) < ADM_MON_MS) return;
    s_adm_mon_t = uwTick;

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
             * 速度过零就自己翻，不是故障。只有其它位变了才当事件打。 */
            if (((s_adm_sw ^ s_adm_sw_last) & 0xCBFFu) != 0u)
            {
                printf("[ADM] 运行中状态字 0x%04X -> 0x%04X\r\n",
                       (unsigned)s_adm_sw_last, (unsigned)s_adm_sw);
            }
            s_adm_sw_last = s_adm_sw;
        }
    }

    /* ---- 看门狗 1：外力矩 ----
     * NJ70 在减速器后，读的是关节输出轴作用在连杆上的力矩；看门狗只看
     * 扣掉重力后的残余，连续 ADM_TAU_STOP_CNT=10 拍（400 ms）超限才停。 */
    te = torque - s_adm_tau_grav;
    if ((te > ADM_TAU_LIMIT) || (te < -ADM_TAU_LIMIT))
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

    /* 位置 ±45 deg 只做软限位（Adm_Solve100 里挡越界方向的速度），不停机。 */

    /* ---- 5. 运行摘要：每秒一行 ---- */
    if ((uwTick - s_adm_live_t) >= ADM_LIVE_MS)
    {
        int32_t dp = Adm_PosRel(s_adm_pos_fdb);

        s_adm_live_t = uwTick;
        printf("[SFC] %5.1fs  raw %+6.3f  grav %+6.3f  f %+6.3f  vel %7ld  pos %7ld (%+6.2f deg)  I %4d  ok %lu\r\n",
               (double)((float)(uwTick - s_adm_run_t0) / 1000.0f),
               (double)(torque_raw * ADM_TAU_SIGN),
               (double)(s_adm_tau_grav * ADM_TAU_SIGN),
               (double)((torque_raw - s_adm_tau_grav) * ADM_TAU_SIGN),
               (long)(int32_t)s_pvfc_vel, (long)dp, (double)COUNT_TO_DEG(dp),
               (int)Dev_Joint_TpdoGetCur(), (unsigned long)s_pvfc_txok);
    }
}

/* =====================================================================
 *  八、重力矩补偿
 *  拟合式 tau = A*cos(theta) + B*sin(theta) + C，theta 由位置 counts 换算。
 * ===================================================================== */

float App_Joint_GetGravityTorque(int32_t pos)
{
    float th = POS_TO_RAD(pos);
    return GRAV_A * cosf(th) + GRAV_B * sinf(th) + GRAV_C;
}

/* =====================================================================
 *  九、实时快照与停机尾段（app_link.c 消费，主循环上下文调用）
 * ===================================================================== */

static int16_t Adm_ClampI16(float x)
{
    if (x > 32767.0f)  return (int16_t)32767;
    if (x < -32768.0f) return (int16_t)-32768;
    return (int16_t)x;
}

/* 一次拷出遥测帧要的 6 个量 + 是否在 RUN（口径与 [SFC] 摘要一致） */
void App_Joint_GetSnap(app_joint_snap_t *s)
{
    float f;

    if (s == NULL) return;

    s->t_ms       = HAL_GetTick();
    s->raw_mNm    = Adm_ClampI16(torque_raw * ADM_TAU_SIGN * 1000.0f);
    f             = (torque_raw - s_adm_tau_grav) * ADM_TAU_SIGN;
    s->f_mNm      = Adm_ClampI16(f * 1000.0f);
    s->vel_cps    = (int32_t)s_pvfc_vel;
    s->pos_cnt    = Adm_PosRel(s_adm_pos_fdb);
    s->cur_permil = (int16_t)Dev_Joint_TpdoGetCur();
    s->run        = ((s_adm_step == ADM_STEP_RUN) && (s_adm_run != 0u)) ? 1u : 0u;
}

uint8_t App_Joint_TailPending(void)
{
    return s_tail_ready;
}

uint16_t App_Joint_TailCount(void)
{
    return s_sfc_log_n;
}

uint32_t App_Joint_RunT0(void)
{
    return s_adm_run_t0;
}

/* 第 i 行（i 从 0 = 最旧 开始，按时间顺序）；停机后 ISR 已不再写缓存 */
uint8_t App_Joint_TailRead(uint16_t i, app_joint_tail_t *o)
{
    uint16_t n = s_sfc_log_n;
    uint16_t start, idx;

    if ((o == NULL) || (i >= n)) return 0u;
    start = (n < (uint16_t)SFC_LOG_N) ? 0u : s_sfc_log_w;
    idx   = (uint16_t)(((uint32_t)start + (uint32_t)i) % (uint32_t)SFC_LOG_N);

    o->t_ms       = s_sfc_log[idx].t_ms;
    o->raw_mNm    = s_sfc_log[idx].raw_mNm;
    o->f_mNm      = s_sfc_log[idx].f_mNm;
    o->vel_cps    = (int32_t)((int16_t)s_sfc_log[idx].vel4 * 4);
    o->pos_cnt    = (int32_t)((int16_t)s_sfc_log[idx].pos4 * 4);
    o->cur_permil = s_sfc_log[idx].cur;
    return 1u;
}

void App_Joint_TailRelease(void)
{
    s_tail_ready  = 0u;
    s_sfc_log_n   = 0u;
    s_sfc_log_w   = 0u;
    s_sfc_log_div = 0u;
    s_sfc_log_t   = 0u;
}

/* =====================================================================
 *  十、模块入口（main 主循环调用）
 * ===================================================================== */

/* 周期任务：目前只做 SDO 超时检测（Dev_Joint_Task） */
void App_Joint_Task(void)
{
    Dev_Joint_Task();
}
