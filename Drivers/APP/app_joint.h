#ifndef __APP_JOINT_H
#define __APP_JOINT_H

#include "main.h"
#include "dev_joint.h"

/* 关节控制 APP 层：重力矩补偿、导纳力控（PV 速度直发）、jerk 限幅
 *
 * TIM3 1 kHz ISR --每 2 拍--> 导纳递推 500 Hz，只算 vel_cmd，2 ms 发一帧 RPDO
 * TPDO1 2 ms    读回 0x6041 状态字、0x6064 实际位置、0x6078 电流
 * RS485 1000 Hz 主动上传读 NJ70 力矩（一阶低通 19 Hz）后喂导纳环
 * PP 换点只在 PVFC = 0 时用，0x0F -> 0x607A -> 0x3F 三帧 SDO，40 ms 一点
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
#define DEG_TO_RAD(d)     ((d) * 3.14159265358979f / 180.0f)

/* =====================================================================
 *  一、递推周期
 *
 *  M/B/K 见第四节 FC_MASS_M / FC_MASS_B / FC_K_STIFF（counts 制）
 *  pos: counts   vel: counts/s   tau: N.m
 * ===================================================================== */

#define ADM_DT              (0.002f)                /* 递推周期 2 ms = 500 Hz */

/* 软限位，相对启动位置 */
#define ADM_LIMIT_DEG       (45.0f)
#define ADM_LIMIT_CNT       ((int32_t)(ADM_LIMIT_DEG * POS_PER_REV / 360.0f))

/* =====================================================================
 *  二、换点时序与速度
 *
 *  PP 每点按到点停重新规划，是三角速度剖面：
 *      d      = VEL_MAX * STR_MS/1000     换点台阶 counts
 *      v_peak = sqrt(a*d)                 三角尖端速度
 *      t_walk = 2*sqrt(d/a)               走完一个点的时间
 *  t_walk 要正好填满换点周期，d 得和 a 同比例变：d = a*dt^2/4
 *  只降 VEL_MAX 不降 a，走完干等，变成走走停停，更震。
 * ===================================================================== */

/* TIM3：PSC=71 -> 1 MHz，ARR=1000 -> 1 kHz；每 ADM_SUB 拍递推一次 */
#define ADM_ISR_HZ          (1000u)
#define ADM_SUB             (2u)                    /* 1 kHz / 2 = 500 Hz */
#define ADM_TIM_ARR         (1000u)

/* 换点周期 ms，也是速度上限的分子 v_max = a*dt/4 */
#define ADM_STR_MS          (40u)

/* 换点死区 counts：指令变化不到这么多就不发新点，省 SDO 和 bit4 翻转 */
#define ADM_STR_DEADBAND    (2)

/* 0x6081 轮廓速度，给 PP 规划器的上限，真正的约束是递推的单拍跳变 */
#define ADM_PROF_VEL        (45000L)

/* 0x6083 轮廓加速度。它就是惯性力矩的旋钮，tau = J*a/83443，抬高了必震。
 * 1.3e6 是这套几何的下限：d=520 要在 40 ms 内走完，最少 4d/T^2 = 1.3e6。 */
#define ADM_PROF_ACC        (1300000L)

/* 0x6084 轮廓减速度，单独设。不能低于 ADM_PROF_ACC：
 * 低了这点行程 40 ms 内走不完，下一点叠上来，change-set-immediately 会让位置
 * 一环一环往后拖，err 线性涨到跟随误差保护，所以把刹车压软这条路是死的。
 *   1.30e6  与加速相同（原始行为），t_walk 40.0 ms，刚好不剩
 *   1.50e6  t_walk 38.6 ms，余 1.4 ms，制动段惯性力矩 +15%（当前）
 *   2.00e6  t_walk 36.3 ms，余 3.7 ms，但尖端速度升到 28600，不值得 */
#define ADM_PROF_DECEL      (1500000L)

/* =====================================================================
 *  三、保护阈值
 * ===================================================================== */

#define ADM_TAU_STOP_CNT    (10u)                   /* 主节拍 40 ms 下连续 10 拍(400 ms)才停，阈值见 ADM_TAU_LIMIT */

/* 力矩方向：传感器读到的是"关节作用在连杆上"的力矩，关节受力相反 */
#define ADM_TAU_SIGN        (-1.0f)

/* 指令-反馈偏差超此值停机 counts，25000 = 17 deg，正常运行时峰值约 2000 */
#define ADM_FOLLOW_ERR_MAX  (25000)

#define ADM_POS_AGE_STOP    (200u)                  /* TPDO 200 ms 不来帧 -> 停机 */
#define ADM_PP_FAIL_STOP    (5u)                    /* 换点连续失败 5 次 -> 停机 */

/* 使能后静态保持自检时长 ms，0 = 关闭。目标钉死看驱动器会不会自己报错 */
#define ADM_SELFTEST_MS     (2000u)

/* =====================================================================
 *  四、力控模式（二阶导纳 + 力误差积分）
 *
 *      M*d'' + B*d' + K*d = F_cmd - tau_out,   d = pos_cmd - pos_ref
 *      后向欧拉离散见 app_joint.c 的式 (3.2)，pos_cmd = pos_ref + d
 *
 *  K=0 时退化成纯积分，稳态速度 v = f/B；当前论文实验一取 K = 1 N.m/rad
 *  （FC_K_STIFF）：K 是回正弹簧，手推位移 f/K，pd 固定时靠它把臂拉回原位。
 * ===================================================================== */

/* Mae 2024 参数，Sec. 4.2/4.3，实验一和实验二共用同一套 M/B/K
 *
 * 稳态关系：B = FC_MASS_B = 5.99e-6 N.m.s/count（论文 0.5 N.m.s/rad），
 * K = FC_K_STIFF = 1.198e-5 N.m/count（论文 1 N.m/rad），M/B = 0.125 s。
 * K=0 时自由推进稳态速度 v = f/B：1 N.m -> 166,945 counts/s = 114.6 deg/s。
 * 二阶里的 M 把力噪声挡在加速度层，不再直接变成速度噪声。
 *
 * 力测点在减速器输出端，量到的是臂自身惯性 F_meas = -J_arm*alpha，导纳环看到
 * 的等效质量是 (M - J_arm)。M 小于 J_arm 时二阶项变号，位移单调发散：
 *   带 5 kg：J_arm = 0.50，论文 M = 0.0625 让等效质量为负，s = +2.09，
 *            travel 6 s 撞 45 deg 软限位，不回头（2026-11-27）
 *   空载：J_arm = 0.05，M - J = 0.0125，s = -2.11，余量只有 M/J = 1.25
 *
 * 手感只由 K、B 定，稳态 d = f/K。K=1 时 1 N.m 走 57 deg，0.74 N.m 撞行程，
 * 这是 K 的下限，不是稳定性下限。 */
#define FC_MASS_M          (7.49e-7f)      /* 论文 M = 0.0625 kg.m^2，空载 J_arm = 0.05 */
#define FC_MASS_B          (5.99e-6f)      /* 论文 B = 0.5 N.m.s/rad，M/B = 0.125 s */
#define FC_K_STIFF         (1.198e-5f)     /* 论文 K = 1 N.m/rad */


/* 实验二：pd 斜坡（Mae 2024, Sec. 4.3）
 * 论文把 pd 以 0.01 rad/s 顶向铝柱。这里折成 0.573 deg/s = 834.5 counts/s，
 * 每 2 ms 一拍走 1.669 counts。斜坡在力环跑起来 FC_RAMP_DELAY_MS 之后才开始，
 * 留出把手从臂上拿开的时间。
 *   FC_RAMP_DIR = +1 往 +counts 走，-1 往 -counts 走
 *   FC_RAMP_EN  = 0 恢复静态 pos_ref */
#ifndef FC_RAMP_EN
/* 2026-11-21 17:50 实验一：斜坡关掉，pd 全程不变，F_cmd 全程 0。
 * K=1 保留，这是论文实验一的配置，握死后靠 K 拉回 pd。要回实验二改回 1u。 */
#define FC_RAMP_EN          (0u)  /* 2026-12-16 实验一：pd 固定；做实验二改回 1u */
#endif
#define FC_RAMP_DIR         (+1)
#define FC_RAMP_DPS         (0.573f)        /* paper pd_dot = 0.01 rad/s */
#define FC_RAMP_DELAY_MS    (2000u)
#define FC_RAMP_STEP        (FC_RAMP_DPS * 1456.36f * 0.002f)   /* counts/tick */

/* 波形缓存窗口 FC_LOG_MODE：1 静态段（|F| 连续 200 ms 超 FC_LOG_TRIG_F 才触发）、
 * 2 反向段（vel 指令过零）、3 全程。
 * FC_LOG_DIV 抽点（500 Hz 递推，采样率 = 500/FC_LOG_DIV）：1=500、2=250、10=50、20=25 Hz。
 * 旧版 200 ms 一行就是 5 Hz，1.7 Hz 一个周期只剩 2.9 点，周期量不准，废了。 */
#ifndef FC_LOG_MODE
#define FC_LOG_MODE         (1u)
#endif
#ifndef FC_LOG_DIV
#define FC_LOG_DIV          (2u)
#endif
#define FC_LOG_TRIG_F       (0.30f)     /* 接触判据 [N.m] */
#define FC_LOG_TRIG_MS      (200u)      /* 要连续超这么久才算贴上 */
#define FC_LOG_ZC_MIN       (200)       /* 反向判据：过零前 |vel| 至少这么大 */

/* 单拍位置指令跳变上限 [counts] = 24，是 13000 counts/s × 2 ms = 26 的 92%。
 * Ki 步进、F_cmd 换挡都会让 delta_next 跳，不压住 PP 换点会顶出超调。
 * 原 120 是 ADM_DT = 10 ms 时的量，跟着缩到 2 ms 后等速 12000 counts/s。 */
#define FC_DELTA_STEP       (24.0f)

/* 零漂死区 [N.m]，已置 0 关闭。历史 0.10 -> 0 -> 0.25 -> 0：
 * 0.25 的理由是"臂一动就出 0.14~0.25 偏置"，被实验二回放推翻，匀速段
 * F_meas 只有 0.01~0.015，0.14 以上全是真外力，手按的和挡块反力。 */
#define FC_TAU_DZ           (0.0f)

/* 过载保护 [N.m] = 8。力控目标 0.3~2.0，5 kg 手推峰值 4~6，8 只在真失控时动。
 * 位置指令早就被 45 deg 软限位钉住了，K=6 时 4.5 N.m 就顶满行程，那不是故障。
 * 连续 ADM_TAU_STOP_CNT = 10 个主节拍（40 ms/拍，共 400 ms）超限才停，单帧尖峰不打断。历史 3 -> 5 -> 8。 */
#define FC_TAU_MAX          (8.0f)


/* 无挡块保护：位移超过 41.2 deg 还读不到力就停机。
 * 力控在自由空间里积分器只会一直爬，没有挡块永远到不了目标力。
 * 阈值 60000 counts = 41.2 deg，比 45 deg 软限位早 5536 counts 报错，
 * 免得再出现"钳在软限位上不出力"这种无声卡死。 */
#define FC_NO_CT_CNT        (60000.0f)

/* "找不到挡块"判据 [N.m]：位移超限时实测力低于这个值就算没顶到。
 * 2026-11-27 17:00 从 0.10 改到 0.20。5 kg 下重力模型残余 rms 0.077，0~15 deg
 * 段更大，加上 NJ70 界面死区，真"没顶到"时 tau_out 也能到 0.15，0.10 会误报。 */
#define FC_NO_CT_TAU        (0.20f)

/* KEY1 力矩档位数。第 0 档必须是 0，启动后不加力，靠 KEY1 一档一档加上去 */
#define FC_CMD_NUM          (5u)

/* 运行期力矩保护阈值：FC_TAU_MAX = 8.0 N.m（目标 0.3~2.0） */
#define ADM_TAU_LIMIT       (FC_TAU_MAX)

/* 0x6072 最大力矩 [‰ 额定]。力控启动流程 case 6 要写这一项：
 * 出厂是 2‰，电机纹丝不动。2026-11-19 之前一直没人写，力控能跑全靠上一轮 PV
 * 探针留下的 1000‰，掉电重来就变回 2‰，一按 KEY1 什么力都没有。
 * 1000‰ 够用：2.0 N.m 只用到约 64‰，按 PT 标定 1 N.m ≈ 32‰。
 * 做论文场景一（执行器饱和）压到 30（≈0.94 N.m），指令 2.0 就撞上限。 */
#ifndef ADM_MAX_TORQUE_PERMIL
#define ADM_MAX_TORQUE_PERMIL   (1000u)
#endif

/* =====================================================================
 *  四之二、PV 速度接口（APP_JOINT_PVFC = 1）
 *
 *  力环不动，只把输出从绝对位置目标 0x607A 换成速度指令 0x60FF，
 *  驱动器那一段延迟从 91 ms 降到 2.5 ms。
 *
 *      vel_cmd = PVFC_KP_SERVO * (pos_cmd - pos_fdb)   [counts/s]   VEL_SRC = 0，当前
 *      vel_cmd = d(pos_cmd)/dt                          [counts/s]   VEL_SRC = 1
 *
 *  VEL_SRC = 0 把位置误差当速度指令，顶死挡块时 err 会累积（实验二的 windup）；
 *  VEL_SRC = 1 对 pos_cmd 求导，位置不进环路，但依赖 pd 在走（FC_RAMP_EN=1），
 *  否则 delta 被 K 拉平、差分≈0，速度环不出力。取舍见 PVFC_VEL_SRC 注释。
 * ===================================================================== */

#ifndef APP_JOINT_PVFC
#define APP_JOINT_PVFC      (1u)        /* 1 = 走 RPDO 速度指令，0 = 老 PP 换点 */
#endif

#if (APP_JOINT_PVFC != 0u)
/* 位置环增益 [1/s]。闭的是 STM32 里的位置环，延迟算全套：
 *   TPDO 1 + 递推量化 5 + 发送 1.5 + CAN 0.5 + 驱动器速度环 2.5 + 回传 1
 *   = 平均 11.5 ms，最坏 19 ms
 * 按 Kp*Td < pi/2：200*19 ms = 3.80 超 142%，实测自激 21.7 Hz；
 * 60*19 ms = 1.14，余量 38%。递推已是 500 Hz；Kp=60 时位置抖动已到硬件
 * 噪声底，不要再往下降。 */
#define PVFC_KP_SERVO       (60.0f)

/* 速度指令上限 [counts/s] = 125000，与 JK_V 同值，论文 V = 1.5 rad/s。
 * 不该让它生效，只当保险丝：钳位低于导纳需求时位置指令会无界超前，
 * 11-21 实测 12000 / 45000 都超前 12 deg，没有改善。0x60FF 硬件上限 136533。 */
#define PVFC_VEL_MAX        (125000.0f)

/* 速度指令来源 PVFC_VEL_SRC
 * 0 = Kp*(pos_cmd - pos_fdb)，位置误差当速度，12-09 之前全部数据都是这个
 * 1 = d(pos_cmd)/dt，论文结构，实测位置不进环路
 *
 * 加 1 的原因：顶死挡块时 pos_cmd 一路超前，err 会从 1.67 counts 累积到 967
 * counts（实验二 12-09 第 1 轮），速度指令跟着涨，弹开一轮比一轮大。改成求导后
 * 指令幅值由力定，不再随 err 累积。代价是位置不再闭环。
 * 实验一握死 K=1 无斜坡、实验三 K=0 手拖，这两组用 0；VEL_SRC=1 必须配
 * FC_RAMP_EN=1（pd 不走，差分≈0，速度环不出力）。 */
#ifndef PVFC_VEL_SRC
#define PVFC_VEL_SRC        (0u)
#endif

/* PV 下不做静态保持自检：vel=0 时电机不出力，臂会被重力拉走，
 * "目标钉死看它报不报错"这条前提不成立。自检改由位置漂移看门狗覆盖。 */
#undef  ADM_SELFTEST_MS
#define ADM_SELFTEST_MS     (0u)

#endif

/* =====================================================================
 *  四之二点五、响应延迟测试（APP_JOINT_LAT = 1）
 *
 *  不进力控递推：走完启动流程后直接给 0x60FF 打速度阶跃，看 0x6078 电流
 *  和 0x6064 位置隔多少拍才开始动。测的是"指令发出 -> 驱动器响应"，
 *  不含 NJ70 传感器，也不含导纳。只跟 PVFC = 1 搭配用；测完改回 0。
 * ===================================================================== */
#ifndef APP_JOINT_LAT
#define APP_JOINT_LAT       (0u)
#endif

#if (APP_JOINT_LAT != 0u)
#define LAT_VEL             (15000.0f)  /* 阶跃速度 counts/s = 10.3 deg/s */
#define LAT_PROF_ACC        (30000000u) /* 延迟测试专用：0->LAT_VEL 只要 0.5 ms，边沿近似阶跃 */
#define LAT_ROUNDS          (8u)        /* 正反交替，位置不往一边跑 */
#define LAT_SETTLE_MS       (1000u)     /* 使能后先静置 1 s 再打阶跃 */
#define LAT_PRE_MS          (400u)      /* 每轮阶跃前静置，末 40 ms 采电流基线 */
#define LAT_STEP_MS         (100u)      /* 阶跃保持 100 ms，走 1500 counts = 1.03 deg */
#define LAT_GAP_MS          (400u)      /* 回 0 后等停稳 */
#define LAT_RD_MS           (LAT_PRE_MS + LAT_STEP_MS + LAT_GAP_MS)
#define LAT_BASE_N          (40u)       /* 基线采样拍数 */
#define LAT_POS_THR         (30)        /* 位置判据 counts；静止噪声 std 6 */
#define LAT_WIN_POST        (140u)      /* 末轮逐拍打印到注入后多少 ms */
#endif

#if (APP_JOINT_LAT != 0u) && (APP_JOINT_PVFC == 0u)
#error "APP_JOINT_LAT 只在 PVFC=1 下编"
#endif

/* =====================================================================
 *  四之四、扫频测试（APP_JOINT_SWEEP = 1）
 *
 *  两个宏决定开不开、测哪条通道：
 *      APP_JOINT_SWEEP   0 关 / 1 开（测完改回 0u）
 *      SWEEP_CH_PT       0 = PV 速度通道：正弦速度 0x60FF -> 0x6064 / 0x6078
 *                        1 = PT 力矩通道：正弦力矩 0x6071 -> 0x6078 / 0x6064
 *
 *  不进力环：启动流程跑完（使能 / 模式 / TPDO + RPDO 通）后开正弦，
 *  绕过 Kp=60、导纳递推、jerk 限幅和软限位。实现在 app_joint.c 的四之五。
 *
 *  PV：命令写 s_pvfc_vel -> RPDO 0x60FF（驱动器速度环）；位置输出是速度
 *      的积分（纯积分 = -90 deg），电流输出是速度环/摩擦出的力矩。
 *  PT：命令写 s_sw_tau -> RPDO 0x6071（驱动器力矩模式 4，直接进电流环），
 *      绕过速度环；测的是 0x6071 -> 0x6078 电流环的幅相和 0x6064 位置有没有动
 *      （±30 permil 约 ±0.94 N.m，小于减速器静摩擦 3.1~3.2 N.m，臂不应被推动；
 *      NJ70 传感器在减速器后，静摩擦吃掉输出，U 看 0x6078 而不是传感器）。
 * ===================================================================== */
#ifndef APP_JOINT_SWEEP
#define APP_JOINT_SWEEP     (1u)        /* 1 = 开（PT 扫频待跑）；测完改回 0u */
#endif
#ifndef SWEEP_CH_PT
#define SWEEP_CH_PT         (1u)        /* 1 = PT 力矩通道 0x6071；0 = PV 速度通道 0x60FF */
#endif

#if (APP_JOINT_SWEEP != 0u)
#define SWEEP_WAIT_MS       (1000u)   /* 使能进 RUN 后先停 1 s 再开始 */
#define SWEEP_REST_MS       (2500u)   /* 每频点前停 2.5 s：消上一档余振 + 主循环趁这段把
                                       * 上一频点的原始波形 1000 行 RAWCSV 吐完（约 1.4 s） */
#define SWEEP_CAP_MS        (4000u)   /* 每点采 4 s */
#define SWEEP_WAIT_N        (SWEEP_WAIT_MS / 2u)
#define SWEEP_REST_N        (SWEEP_REST_MS / 2u)
#define SWEEP_CAP_N         (SWEEP_CAP_MS / 2u)
#define SWEEP_NF            (10u)

/* 原始波形存储：采样窗里每 SWEEP_RAW_DIV 拍存 1 点（500 Hz -> 250 Hz），
 * 4 s 窗 = 1000 点（int32 pos 偏差 + int16 电流 = 6 KB RAM），停机后由
 * Task 在静置段 dump 成 RAWCSV 行，PC 端 plot_sweep.py 画图和复核。 */
#define SWEEP_RAW_DIV       (2u)
#define SWEEP_RAW_N         (SWEEP_CAP_N / SWEEP_RAW_DIV)

/* 频点 [Hz]。必须都是 0.25 的整数倍 -> 4 s 窗口正好整数个周期，
 * 正交解调（x 乘 sin / cos 再求和）才不会从相邻频点漏东西进来。 */
#define SWEEP_FREQ_LIST     { 1.0f, 2.0f, 4.0f, 8.0f, 12.0f, 16.0f, 20.0f, 25.0f, 30.0f, 40.0f }

/* ---- PV 通道：速度振幅峰值 [counts/s]（1 deg/s = 1456.36 counts/s），跟频点表一一对应：
 *   全部频点统一压到 1 Hz 60 deg/s 的峰值角加速度 alpha = 2*pi*f*v = 6.58 rad/s^2，
 *   即 v = 60/f deg/s = 87382/f counts/s。
 *   依据只有 12-19 实测两点（不再用未验证的惯量假设反推）：
 *     1 Hz 60 deg/s（alpha 6.58）：电流基波 195~200 permil，峰 357~382 permil，不越限；
 *     2 Hz 60 deg/s（alpha 13.16）：电流峰 793~838 permil，连续 10 拍 > 700 停机。
 *   2 Hz 原 87382 与 4 Hz 原 30 deg/s 的 alpha 都是 13.16，实测会停，现一起降：
 *     2 Hz 43691（30 deg/s）、4 Hz 21845（15 deg/s）、8 Hz 起按 v = 60/f deg/s 取整。
 *   位移幅值 theta = v/(2*pi*f) = 9.55/f^2 deg：1 Hz 9.55 deg、4 Hz 0.597 (869 counts)、
 *   8 Hz 0.149 (217)、20 Hz 0.024 (35)、40 Hz 0.006 (8.7 counts)。 */
#define SWEEP_VEL_LIST      { 87382.0f, 43691.0f, 21845.0f, 10923.0f, 7282.0f, 5461.0f, 4369.0f, 3495.0f, 2913.0f, 2185.0f }

/* ---- PT 通道：力矩振幅峰值 [permil 额定]，跟频点表一一对应（SWEEP_CH_PT=1 用）----
 * 全程常数 30 permil：11-14 标定 110 permil = 3.43 N.m -> 32.1 permil/N.m，
 * 30 permil ≈ 0.94 N.m，小于减速器静摩擦 3.1~3.2 N.m（≈100 permil），
 * 正常情况下臂不动，位置只留 SWEEP_POS_MARGIN = 5 deg 余量。
 * 常数幅值扫频测的是 0x6071 -> 0x6078 的幅比/相位，不涉及欠驱和电流限幅。 */
#define SWEEP_TAU_LIST      { 30.0f, 30.0f, 30.0f, 30.0f, 30.0f, 30.0f, 30.0f, 30.0f, 30.0f, 30.0f }

/* 0x6087 力矩上升斜率 [permil/s]，PT 启动时写。出厂 1000：40 Hz ±30 permil
 * 的正弦斜率峰值 = 2*pi*40*30 = 7540 permil/s，1000 会把正弦削成三角波，
 * 测到的是斜率限幅不是电流环。放 3e7（和 SWEEP_PROF_ACC 同量级）。 */
#define SWEEP_TORQUE_SLOPE  (30000000u)

/* 安全线，ISR 每拍查，越线置故障码、主循环停机：
 *   位置（PV）：速度正弦积分出来是 theta*(1 - cos)，单边摆 0 -> 2*theta -> 0
 *         （1 Hz 是 0 -> +19.1 deg -> 0，不是 +-9.55 deg）。所以每点限值 =
 *         2*theta + 5 deg 余量 = A/(pi*f) + 5 deg，Adm_SweepReset 预算进 s_sw_plim[]：
 *         1 Hz 24.1 deg、2 Hz 14.5、4 Hz 7.39、8 Hz 6.81、40 Hz 5.07。
 *         等待 / 静置 / 跑完段期望位置 = 起点，只留 SWEEP_POS_MARGIN。
 *         （第一版写死 15 deg，1 Hz 摆到 15.09 deg 就停了 —— 12-19 实测；
 *           第二版公式多乘了 2，限值变成 2 倍，已改回 A/(pi*f)）
 *   位置（PT）：臂靠静摩擦站住，期望位置不动，每点只留 SWEEP_POS_MARGIN。
 *   电流：|0x6078 - 基线| > SWEEP_CUR_MAX 且连续 SWEEP_CUR_HOLD 拍才判。
 *         单拍不算 —— 实测 1 Hz 峰 345、2 Hz 365、4 Hz 进窗 28 ms 一个 654 permil
 *         的单次脉冲（速度环起动/换向的力矩过冲），单拍即停会把 4 Hz 直接停掉。
 *         连续 20 ms 超 700 permil（约 21.5 N.m，驱动 0x6072 限 1000）才算被顶住。
 *         （12-19 第三跑：4 Hz 60 deg/s 在 j=578 处连续 10 拍 862 permil 触发，
 *           说明 4 Hz 大幅值确实顶不住，不是脉冲。） */
#define SWEEP_POS_MARGIN    (DEG_TO_COUNT(5.0f))
#define SWEEP_CUR_MAX       (700)
#define SWEEP_CUR_HOLD      (10u)

/* 0x6083 / 0x6084 速度爬升率：正弦斜率峰值 A*w = 3.34e6 counts/s^2（8 Hz 起各档一样），
 * 力控那个 3e6 会把 8 Hz 以上削顶，这里放到 3e7（延迟测试同款）。 */
#define SWEEP_PROF_ACC      (30000000u)
#endif

#if (APP_JOINT_SWEEP != 0u) && (APP_JOINT_PVFC == 0u)
#error "APP_JOINT_SWEEP 只在 PVFC=1 下编"
#endif
#if (APP_JOINT_SWEEP != 0u) && (APP_JOINT_LAT != 0u)
#error "APP_JOINT_SWEEP 和 APP_JOINT_LAT 不能同时开"
#endif

/* =====================================================================
 *  四之三、jerk 限幅（Mae & Kikuuwe, JRM 2024, 36(2):483-493）
 *
 *  限的是位置指令的三阶导数，不是力矩也不是速度。上限随加速度走：
 *  加速度大就压小，压掉高频振动；加速度小就放开，免得低频大幅摆动。
 *
 *  串在二阶导纳输出之后、软限位之前。M=K=0 时导纳退化成纯积分
 *  q_k = q_{k-1} + (T/B)*f，T/B = ADM_DT/FC_MASS_B，限幅只是在它输出上加一段投影，
 *  力环增益一点没动，不咬住时和不限幅逐位一致。
 *
 *  APP_JOINT_JERKLIM = 0 关，只剩 FC_DELTA_STEP 限单拍跳变
 *                   1 cP：式 (7c)(28i)(28j)，上限随加速度移动，论文正文
 *                   2 cN：上限固定 [-J, J]，论文里的对照组
 *
 *  J 压小会让力环失去加速能力：11-20 压到 5e5，五轮里四轮在自由行程被 3.0 N.m
 *  保护停机。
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
#endif

/* 采集缓存拍数 1400 = 2.8 s @500 Hz，覆盖论文实验二 2.4 s 的统计窗。
 * 5 路 x 1400 x 4 B = 28 KB。放在 jerk 块外，JERKLIM = 0 的基线也要采。 */
#define JK_BUF_N            (1400u)

/* =====================================================================
 *  五、对外接口
 * ===================================================================== */

float App_Joint_GetGravityTorque(int32_t pos);      /* 重力矩 tau_g(th) */
void  App_Joint_Task(void);                         /* 周期任务，主循环调 */
void  App_Joint_GravScan_Task(void);                /* 扫角采集，重拟合重力矩用 */

void    App_Joint_Adm_Start(void);
void    App_Joint_Adm_Stop(void);
void    App_Joint_Adm_StopKey(void);                /* 停机并标记原因=按键 */
void    App_Joint_Adm_Task(void);
uint8_t App_Joint_Adm_IsBusy(void);

/* KEY1 统一入口：切 F_cmd 档位 */
void  App_Joint_Adm_Key1(void);


/* =====================================================================
 *  手拨观察（APP_JOINT_HANDPRINT = 1 时 main.c 走这条）
 *
 *  电机不使能，人手拨 L 臂，每 APP_HPRINT_MS 打一行绝对编码器位置和原始力矩。
 *  打绝对 counts 不打相对零位：s_pos0 是 PP 扫描启动那刻读的，上电位置一变
 *  角度就整体偏掉。
 *  tau_raw 不扣重力，是滤波前的原始值，认这一列；tau_filt 用来对照差多少。
 * ===================================================================== */

#ifndef APP_JOINT_HANDPRINT
#define APP_JOINT_HANDPRINT   (0u)      /* 1 = 手拨打印，0 = 正常跑导纳环 */
#endif

#define APP_HPRINT_MS         (100u)
#define APP_HPRINT_PER_REV    (524288L)

/* 机械零点 [counts]，只影响 deg_mech 显示。重力补偿走 POS_TO_RAD(0x6064)，
 * 不经过它，改这个补偿一点不变，只是历史日志的 deg_mech 会整体平移。
 * 2026-11-27 配重自由停点对称法标定，残余不确定约 +-0.6 deg；PV 复核差 +2.90 deg，
 * 刻意不改，相位误差交给 GRAV_A/B 承担。 */
#define APP_ZERO_CNT          (219600L)

void App_Joint_HandPrint_Task(void);

/* 重力矩补偿参数 tau_g(th) = a*cos(th) + b*sin(th) + c，th = POS_TO_RAD(0x6064)
 * 等效写法 tau_g = R * sin(th - th0)：
 *   R 重力矩幅值，th0 是重力矩 = 0 的绝对角。
 *
 * APP_GRAV_5KG = 1 是 5 kg 配重版（2026-11-27 17:00，PV 三档匀速 671 点，
 * C 固定 0，最小二乘）：R = 7.851 N.m，th0 = 153.687 deg（= deg_mech +2.90 deg），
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
