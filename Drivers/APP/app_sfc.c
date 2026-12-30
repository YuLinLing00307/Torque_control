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

    s_sfc_v = v;
    return SFC_G * v * SFC_RAD_TO_CNT;
}

float App_Sfc_GetVel(void)
{
    return s_sfc_v;
}
