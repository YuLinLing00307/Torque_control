#include "app_jerk.h"
#include <stdio.h>

/* =====================================================================
 *  jerk 限幅器（Mae & Kikuuwe, JRM 2024, 36(2):483-493）
 *
 *  参数（APP_JOINT_JERKLIM、JK_*）和接口在 app_jerk.h；
 *  状态 s_jk_* 全在本文件 static，调用方 app_joint.c 只通过接口取用。
 *  只在 TIM3 500 Hz 递推里调 App_Jerk_Step()，报表只在停机时调。
 * ===================================================================== */

#if (APP_JOINT_JERKLIM != 0u)

/* ---- 状态：式 (28) 的三阶历史点 + 诊断统计 ---- */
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
static uint32_t s_jk_pkt     = 0u;           /* 峰值发生在第几拍（调用者 beat） */
static uint8_t  s_jk_pkf     = 0u;           /* 峰值那拍 0 = 没撞 1 = 上界 2 = 下界 */
static float    s_jk_snap_d[JK_TR_N];        /* 峰值时刻的历史快照 */
static float    s_jk_snap_a[JK_TR_N];
static float    s_jk_snap_e[JK_TR_N];

/* ---- 限幅递推 ---- */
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
float App_Jerk_Step(float dstar, float err_tau, float dt_s, uint32_t beat)
{
    const float T  = dt_s;
    const float T2 = dt_s * dt_s;
    float v1, a1, jstar, vb, vt, ab, at, jb, jt, lo, hi, j, dk;
    uint8_t hitf;

    s_jk_ebuf = err_tau;      /* 诊断：err_tau 的阶跃就是 j* 的炸药 */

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
            s_jk_pkt = beat;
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

/* ---- 复位 / 对齐 / 取本拍加速度 ---- */

void App_Jerk_Reset(float delta)
{
    s_jk_d1 = delta;
    s_jk_d2 = delta;
    s_jk_d3 = delta;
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
}

void App_Jerk_Align(float delta)
{
    if (s_jk_d1 != delta)
    {
        s_jk_d1 = delta;
        s_jk_d2 = delta;
        s_jk_d3 = delta;
    }
}

float App_Jerk_GetAcc(void)
{
    return s_jk_a;
}

/* ---- 停机报表 ---- */

/* jerk 限幅自己的统计，单独一个函数 —— 这样 =0 时整块不编译，
 * Adm_CapReport 的振动指标照样能出（app_joint.c 调本函数）。 */
void App_Jerk_Report(uint32_t beat)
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
               (unsigned long)s_jk_hi, (unsigned long)s_jk_lo, (unsigned long)beat,
               (double)(100.0f * (float)(s_jk_hi + s_jk_lo) / (float)((beat != 0u) ? beat : 1u)));
}

/* j* 峰值定位报表：只在停机后打。 */
void App_Jerk_PeakReport(float dt_s)
{
    const float t3 = dt_s * dt_s * dt_s;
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

#else

/* 关闭时模块不产生代码；留一个文件作用域声明避免空翻译单元告警 */
typedef int app_jerk_disabled_t;

#endif   /* APP_JOINT_JERKLIM != 0 */
