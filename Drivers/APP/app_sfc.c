#include "app_sfc.h"
#include <math.h>

/* =====================================================================
 *  SFC 式(20) 递推，500 Hz（每 2 ms 一拍）
 *  只被 TIM3 ISR 里的 Adm_Solve100() 调用；Reset 由主循环在启停时调。
 * ===================================================================== */

static float s_sfc_v = 0.0f;        /* 内部速度状态 v [rad/s] */

void App_Sfc_Reset(void)
{
    s_sfc_v = 0.0f;
}

float App_Sfc_Step(float f_nm, float dt_s)
{
    float v = s_sfc_v;
    float damp;
    float acc;
    uint8_t dead = 0u;

    /* 工程补充 1：输入死区。|f| < DZ 当 0，其余先减 DZ。
     * 不挡重力残差（实测 2.3 mN.m）的话，立方根本地斜率把 1 mN.m 放大成
     * 约 2750 counts/s，手不碰也会以 1.5 deg/s 慢慢爬。 */
    if (f_nm > SFC_F_DZ)       { f_nm -= SFC_F_DZ; }
    else if (f_nm < -SFC_F_DZ) { f_nm += SFC_F_DZ; }
    else                       { f_nm = 0.0f; dead = 1u; }

#if (SFC_FAST_N3 != 0)
    damp = SFC_MU * v * v * v;                  /* n=3: |v|^(n-1)·v = |v|2·v = v3（带符号） */
#else
    damp = SFC_MU * powf(fabsf(v), SFC_N - 1.0f) * v;
#endif
    acc = (f_nm - damp) / SFC_M;
    v  += acc * dt_s;

    /* 浮点兜底：状态异常（NaN/Inf/巨大）就清零，避免把坏值发给驱动器 */
    if (!(v > -1.0e3f) || !(v < 1.0e3f))
    {
        v = 0.0f;
    }

    /* 工程补充 2：零速吸住。f 已被死区清零、v 又很小（mu*v^3 几乎没阻尼）时
     * 直接把 v 清 0，否则松手后要拖几秒才停。 */
    if ((dead != 0u) && (fabsf(v) < SFC_V_ZERO))
    {
        v = 0.0f;
    }

    s_sfc_v = v;
    return SFC_G * v * SFC_RAD_TO_CNT;
}

float App_Sfc_GetVel(void)
{
    return s_sfc_v;
}
