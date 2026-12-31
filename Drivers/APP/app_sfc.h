#ifndef __APP_SFC_H
#define __APP_SFC_H

#include "main.h"

/* =====================================================================
 *  剪切增稠流体控制器（SFC，Chen 2026 "Compliance while resisting"）
 *
 *  论文式(11) 的关节坐标写法（力 -> 关节力矩，速度 -> 角速度）：
 *      m·dv/dt + mu·|v|^(n-1)·v = f_ext
 *  离散化用式(20)，前向欧拉，阻尼取上一拍速度：
 *      acc = (f - mu·|v|^(n-1)·v) / m
 *      v  += acc * dT
 *      v_out = g · v                        [rad/s]
 *  本文件把 v_out 换算成 0x60FF 的单位 counts/s 返回（×83443）。
 *
 *  单位：f [N.m]   v [rad/s]   mu [N.m·s/rad]   m [kg·m2]   g 无量纲
 *
 *  参数（导读 §8.3 关节版，fe=1 N.m / xd=0.25 rad/s）：
 *      SFC_LINEAR=0（默认）: n=3, m=1, mu=4141, g=4.015
 *          稳态 1 N.m -> 0.250 rad/s，12 N.m -> 0.572 rad/s
 *      SFC_LINEAR=1（线性对照 L-AC，n=1）: n=1, m=1, mu=17, g=4.25
 *          v = 0.25*f rad/s，和 SFC 在 1 N.m 处对齐，时间常数 m/mu = 59 ms
 *  约束：m/g > J_arm；m=1 时空载要求 J_arm < 0.35 kg·m2
 *
 *  工程补充（论文式(20)没有，SFC_F_DZ=0 可关）：
 *      SFC_F_DZ  输入死区 [N.m]：|f| < DZ 当 0，其余先减 DZ 再进式(20)，
 *                f_eff = sign(f)*(|f| - DZ)。挡重力模型残差/传感器零漂：
 *                2026-12-31 实测残差 2.3 mN.m -> 2750 counts/s -> 5.6 s 漂 8.58 deg。
 *                DZ=0.03 时 1 N.m 稳态由 20863 变 20650 counts/s（-1%）。
 *      SFC_V_ZERO 零速吸住阈值（内部状态 v [rad/s]）：f 被死区清零后
 *                |v| < 阈值就把 v 清 0。n=3 在 v->0 时阻尼 mu*v^3->0，
 *                不清零松手后要拖几秒长尾才停。0.02 rad/s 对应输出约 6480 counts/s。
 * ===================================================================== */

/* 0 = SFC（n=3，默认）；1 = 线性对照 L-AC（n=1，μ=17, g=4.25） */
#ifndef SFC_LINEAR
#define SFC_LINEAR          (0)
#endif

#if (SFC_LINEAR != 0)
#define SFC_N               (1.0f)
#define SFC_M               (1.0f)
#define SFC_MU              (17.0f)
#define SFC_G               (4.25f)
#define SFC_FAST_N3         (0)         /* n=1 走 powf 通用路径（powf(|v|,0)=1） */
#else
#define SFC_N               (3.0f)
#define SFC_M               (1.0f)
#define SFC_MU              (4141.0f)
#define SFC_G               (4.015f)
#define SFC_FAST_N3         (1)         /* n=3 专用快路径，不用 powf */
#endif

/* 输入死区 [N.m] 与零速吸住阈值（内部状态 v 的绝对值，rad/s） */
#ifndef SFC_F_DZ
#define SFC_F_DZ            (0.03f)
#endif
#ifndef SFC_V_ZERO
#define SFC_V_ZERO          (0.02f)
#endif

/* 1 rad/s = 524288/(2π) counts/s（与 POS_TO_RAD 同一尺度） */
#define SFC_RAD_TO_CNT      (83443.0f)

void  App_Sfc_Reset(void);                    /* 内部速度状态清 0，启动/停机时调 */
float App_Sfc_Step(float f_nm, float dt_s);   /* 走一拍，返回速度指令 [counts/s]，不限幅 */
float App_Sfc_GetVel(void);                   /* 当前内部速度状态 [rad/s]，诊断用 */

#endif
