#ifndef __APP_JOINT_H
#define __APP_JOINT_H

#include "main.h"
#include "dev_joint.h"

/* 关节控制 APP 层：PV 速度直发 + 重力补偿（SFC 复现分支）
 *
 * TIM3 1 kHz ISR --每 2 拍--> 控制递推 500 Hz，2 ms 发一帧 RPDO (0x60FF)
 * TPDO1 2 ms    读回 0x6041 状态字、0x6064 实际位置、0x6078 电流
 * RS485 1000 Hz 主动上传读 NJ70 力矩（一阶低通 19 Hz，原始值 torque_raw）
 *
 * 本分支只跑 PV 速度模式（0x6060 = 3，0x60FF 目标速度）；
 * 控制递推调 app_sfc.c 的 SFC 式(20)（参数宏在 app_sfc.h）。
 * jerk 限幅、二阶导纳、PP 换点、扫频/延迟测试、[FC]/[CAP] 日志已移除。
 *
 * ISR 里只做递推和发 RPDO，不要碰 SDO、printf、HAL_Delay。
 * 位置反馈走 TPDO，运行期不要用 SDO 轮询 0x6064。
 * 0x60C2 插补周期留 1 ms，改成 10 会有 11.4 deg 稳态误差。
 */

/* 524288 counts 一圈 */
#define POS_PER_REV       524288.0f
#define DEG_TO_COUNT(d)   ((int32_t)((d) * POS_PER_REV / 360.0f))
#define COUNT_TO_DEG(c)   ((float)(c) * 360.0f / POS_PER_REV)
#define POS_TO_RAD(p)     ((float)(p) * (6.283185307f / POS_PER_REV))

/* =====================================================================
 *  一、递推周期与参数
 *
 *  pos: counts   vel: counts/s   tau: N.m
 * ===================================================================== */

#define ADM_DT              (0.002f)                /* 递推周期 2 ms = 500 Hz */

/* TIM3：PSC=71 -> 1 MHz，ARR=1000 -> 1 kHz；每 ADM_SUB 拍递推一次 */
#define ADM_ISR_HZ          (1000u)
#define ADM_SUB             (2u)                    /* 1 kHz / 2 = 500 Hz */
#define ADM_TIM_ARR         (1000u)

/* 主循环看门狗/查询节拍 [ms] */
#define ADM_MON_MS          (40u)

/* 运行期摘要打印周期 [ms]：每 1 s 一行 [SFC] */
#define ADM_LIVE_MS         (1000u)

/* 0x6081 轮廓速度，PV 模式保留写入 */
#define ADM_PROF_VEL        (45000L)

/* 0x6083 / 0x6084：PV 下是目标速度的爬升率。
 * 3e7 时 0->10 deg/s 约 0.49 ms，小于 2 ms 递推周期，SFC 的速度指令不被削顶。 */
#define ADM_PV_PROF_ACC     (30000000u)

/* =====================================================================
 *  二、保护阈值
 * ===================================================================== */

#define ADM_TAU_STOP_CNT    (10u)                   /* 主节拍 40 ms 下连续 10 拍(400 ms)才停 */

/* 力矩方向：传感器读到的是"关节作用在连杆上"的力矩，关节受力相反 */
#define ADM_TAU_SIGN        (-1.0f)

/* 外力矩看门狗 [N.m]。SFC 冲击实验（12~14 N.m）按导读 §8.2 放宽到 20；
 * 仍是连续 ADM_TAU_STOP_CNT 拍才停，读数取滤波后的 torque。 */
#define ADM_TAU_LIMIT       (20.0f)

/* 位置软限位：相对启动锚点的 ±45 deg（65536 counts）。
 * ISR 里越界方向的速度指令置 0 并复位 SFC 内部速度；反向仍允许，不停机。 */
#define ADM_POS_LIMIT_DEG   (45.0f)
#define ADM_POS_LIMIT_CNT   ((int32_t)(ADM_POS_LIMIT_DEG * POS_PER_REV / 360.0f))

/* 相对锚点位置的折返量：单圈编码器过零时 pos 跳一整圈，折到 [-半圈, +半圈) */
#define ADM_POS_PER_REV_CNT ((int32_t)(POS_PER_REV))
#define ADM_HALF_REV_CNT    ((int32_t)(POS_PER_REV * 0.5f))

#define ADM_POS_AGE_STOP    (200u)                  /* TPDO 200 ms 不来帧 -> 停机 */

/* 0x6072 最大力矩 [permil 额定]。出厂 2，不写电机不出力 */
#ifndef ADM_MAX_TORQUE_PERMIL
#define ADM_MAX_TORQUE_PERMIL   (1000u)
#endif

/* =====================================================================
 *  三、PV 速度接口（0x60FF）
 *
 *  速度帧在 TIM3 ISR 里发，不进主循环。上限只当保险丝。
 * ===================================================================== */

#define PVFC_VEL_MAX        (125000.0f)     /* counts/s，1.5 rad/s；0x60FF 硬件上限 136533 */

/* =====================================================================
 *  四、对外接口
 * ===================================================================== */

float App_Joint_GetGravityTorque(int32_t pos);      /* 重力矩 tau_g(th) */
void  App_Joint_Task(void);                         /* 周期任务，主循环调 */

void    App_Joint_Adm_Start(void);
void    App_Joint_Adm_Stop(void);
void    App_Joint_Adm_StopKey(void);                /* 停机并标记原因=按键 */
void    App_Joint_Adm_Task(void);
uint8_t App_Joint_Adm_IsBusy(void);

/* 实时快照（主循环取一次，app_link 组 25 Hz 遥测帧用） */
typedef struct
{
    uint32_t t_ms;       /* HAL_GetTick() */
    int16_t  raw_mNm;    /* torque_raw * SIGN [mN.m] */
    int16_t  f_mNm;      /* (torque_raw - tau_grav) * SIGN [mN.m] */
    int32_t  vel_cps;    /* 速度指令 [counts/s] */
    int32_t  pos_cnt;    /* 相对启动锚点的位置 [counts] */
    int16_t  cur_permil; /* 0x6078 电流实际值 [permil] */
    uint8_t  run;        /* 1 = 正在 RUN（遥测只在 RUN 发） */
} app_joint_snap_t;

void App_Joint_GetSnap(app_joint_snap_t *s);

/* 停机尾段：4 ms/行，最多 SFC_LOG_N 行；Stop() 后待发，发完调 Release 清缓存 */
typedef struct
{
    uint16_t t_ms;       /* 相对启动 [ms]（u16，65.5 s 回绕由调用方展开） */
    int16_t  raw_mNm;
    int16_t  f_mNm;
    int32_t  vel_cps;
    int32_t  pos_cnt;
    int16_t  cur_permil;
} app_joint_tail_t;

uint8_t  App_Joint_TailPending(void);   /* 1 = 停机后有未发送的尾段 */
uint16_t App_Joint_TailCount(void);     /* 尾段行数 */
uint8_t  App_Joint_TailRead(uint16_t i, app_joint_tail_t *o);  /* i 按时间从旧到新，0 起 */
uint32_t App_Joint_RunT0(void);         /* 启动时刻 uwTick（尾段时间基准） */
void     App_Joint_TailRelease(void);   /* 尾段发完，清缓存 */

/* 重力矩补偿参数 tau_g(th) = a*cos(th) + b*sin(th) + c，th = POS_TO_RAD(0x6064)
 * 等效写法 tau_g = R * sin(th - th0)：
 *   R 重力矩幅值，th0 是重力矩 = 0 的绝对角。
 *
 * APP_GRAV_5KG = 1 是 5 kg 配重版（2026-11-27 17:00，PV 三档匀速 671 点，
 * C 固定 0，最小二乘）：R = 7.851 N.m，th0 = 153.687 deg，
 * rms 0.077 N.m；|deg| >= 12 段 rms 0.057；0~5 deg 实测比模型更靠近 0，差
 * 0.1~0.25，是 NJ70 界面死区（约 0.27 N.m）把读数压平了，模型补不平。
 *
 * APP_GRAV_5KG = 0（当前，空载 L 臂）是 2026-10 八点扫角版。拆掉配重盘后改 0，
 * 重新装上 5 kg 改回 1。 */
#ifndef APP_GRAV_5KG
#define APP_GRAV_5KG      (0)       /* 1 = 5 kg 负载模型，0 = 空载 L 臂，当前用这个 */
#endif

#if (APP_GRAV_5KG != 0)
#define GRAV_A          (-3.479984f)   /* = -R*sin(th0) */
#define GRAV_B          (-7.037193f)   /* =  R*cos(th0) */
#define GRAV_C          ( 0.000000f)
#else
#define GRAV_A          (-0.191777f)
#define GRAV_B          (-0.347195f)
#define GRAV_C          ( 0.004957f)
#endif

#endif
