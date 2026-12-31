#ifndef __APP_JERK_H
#define __APP_JERK_H

#include "main.h"

/* =====================================================================
 *  jerk 限幅器（Mae & Kikuuwe, JRM 2024, 36(2):483-493）
 *
 *  限的是位置指令的三阶导数，不是力矩也不是速度。上限随加速度走：
 *  加速度大就压小，压掉高频振动；加速度小就放开，免得低频大幅摆动。
 *
 *  串在二阶导纳输出之后、软限位之前（调用方 app_joint.c 的 Adm_Solve100）。
 *  M=K=0 时导纳退化成纯积分 q_k = q_{k-1} + (T/B)*f，限幅只是在它输出上
 *  加一段投影，力环增益一点没动，不咬住时和不限幅逐位一致。
 *
 *  式 (28k) 的区间 L_k = [max(下界们), min(上界们)]：
 *      速度项  V      把 |v + P*a| 压回 [-V, V]
 *      加速度项 A     把 |a| 压回 [-A, A]
 *      jerk项  J(a)   把 jerk 压回一个随 a 移动的区间（cP 的自适应部分）
 *  j_k = proj_L(j*_k)，然后 q_k = 3q_{k-1} - 3q_{k-2} + q_{k-3} + T^3*j_k。
 *
 *  APP_JOINT_JERKLIM = 0 关，只剩 FC_DELTA_STEP 限单拍跳变
 *                   1 cP：式 (7c)(28i)(28j)，上限随加速度移动，论文正文
 *                   2 cN：上限固定 [-J, J]，论文里的对照组
 *
 *  J 压小会让力环失去加速能力：11-20 压到 5e5，五轮里四轮在自由行程被
 *  3.0 N.m 保护停机。
 *
 *  单位：counts / s / s^2 / s^3；T 由调用者传入（ADM_DT = 2 ms）。
 *  本模块不碰 HAL/CAN；报表函数会 printf，只在主循环停机时调。
 * ===================================================================== */

#ifndef APP_JOINT_JERKLIM
/* 1=cP / 2=cN / 0=关。当前 = 1（cP）；12-09 实验一定稿那轮用的是 2（cN），
 * 复现时按需切换。 */
#define APP_JOINT_JERKLIM      (1u)
#endif

#if (APP_JOINT_JERKLIM != 0u)

/* 限幅器参数按论文原值换算，1 rad = 83447 counts。T = ADM_DT = 2 ms 与论文相同，
 * H / P 是时间量，直接照抄。 */
#define JK_V                (125000.0f)     /* V = 1.5 rad/s；实测速度峰 4560，纯兜底 */
#define JK_A                (417000.0f)     /* A = 5 rad/s^2；实测 |a| 峰 4.0e4 */
#define JK_J                (25000000.0f)   /* J = 300 rad/s^3；压小等于锁死力环响应速度 */
#define JK_JY               (2500000.0f)    /* Jy = 30；必须 >= 1e6，它决定加速度多快建立 */
#define JK_JS               (41700000.0f)   /* Js = 500；a=0 时 jt = Js/(1+H*T) = 5.96e6 */
#define JK_H                (3000.0f)       /* H；H*T = 6，式 (32) 要求 >= 1/JK_P */
#define JK_P                (0.015f)        /* P；式 (32) 要求 >= JK_A/JK_J - T = 0.0147 */

/* 状态清零，三个历史点都设成 delta（启动时调，主循环） */
void  App_Jerk_Reset(float delta);

/* 只把三个历史点对齐到 delta（软限位钳位、静态自检 hold 时调） */
void  App_Jerk_Align(float delta);

/* 走一拍：dstar = q*_k - pos_ref，返回真正发出的 d_k = q_k - pos_ref。
 * err_tau 只进诊断快照，不参与限幅；beat = 调用者拍计数，用于 [JKPK] 定位。
 * 只在 TIM3 500 Hz 递推里调。 */
float App_Jerk_Step(float dstar, float err_tau, float dt_s, uint32_t beat);

/* 本拍加速度 [counts/s^2]（历史点二阶差分），给 [CAP] 采样用 */
float App_Jerk_GetAcc(void);

/* 停机报表（主循环调，会 printf）：beat = 运行总拍数，dt_s = 递推周期 */
void  App_Jerk_Report(uint32_t beat);
void  App_Jerk_PeakReport(float dt_s);

#else

/* 关闭时模块不产生代码；留一个声明避免空翻译单元告警 */
typedef int app_jerk_disabled_t;

#endif

#endif
