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
 *  默认参数（导读 §8.3 关节版，fe=1 N.m / xd=0.25 rad/s / n=3）：
 *      n=3, m=1, mu=4141, g=4.015
 *  稳态：1 N.m -> 0.250 rad/s，12 N.m -> 0.572 rad/s
 *  约束：m/g > J_arm；m=1 时空载要求 J_arm < 0.35 kg·m2
 * ===================================================================== */

#ifndef SFC_N
#define SFC_N               (3.0f)
#endif
#ifndef SFC_M
#define SFC_M               (1.0f)
#endif
#ifndef SFC_MU
#define SFC_MU              (4141.0f)
#endif
#ifndef SFC_G
#define SFC_G               (4.015f)
#endif

/* 1 = n=3 专用快路径（不用 powf）；把 n 改成其它值时必须同时改成 0 */
#ifndef SFC_FAST_N3
#define SFC_FAST_N3         (1)
#endif

/* 1 rad/s = 524288/(2π) counts/s（与 POS_TO_RAD 同一尺度） */
#define SFC_RAD_TO_CNT      (83443.0f)

void  App_Sfc_Reset(void);                    /* 内部速度状态清 0，启动/停机时调 */
float App_Sfc_Step(float f_nm, float dt_s);   /* 走一拍，返回速度指令 [counts/s]，不限幅 */
float App_Sfc_GetVel(void);                   /* 当前内部速度状态 [rad/s]，诊断用 */

#endif
