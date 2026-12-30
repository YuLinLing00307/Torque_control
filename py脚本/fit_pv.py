# -*- coding: utf-8 -*-
"""
PV 匀速往返扫描：按速度档分组，分箱 + 拟合 M / 零点 / 动摩擦 / 电流系数

用法：
    python fit_pv.py 串口日志.txt
    python fit_pv.py 串口日志.txt 2        # 2 = 分箱宽度（度），默认 2

日志里只要含 "PV," 开头的行就能跑，杂行自动跳过。
2026-11-27 15:45 起 PVS 一次跑三档速度（1800 / 3600 / 6000 counts/s），
本脚本按 V_set 列自动分组，每组独立拟合，最后再回归 f(v) = f_c + c*v。

模型（同一速度档内，每行一个采样点）：
    I_act/32 = M*sin(theta + delta) + s*f        s = +1 上行, -1 下行
    theta     = deg_mech（脚本里再减掉 delta 即是"真实机械角"）
    M         N.m        总重力矩
    delta     deg        机械零点修正（deg_mech + delta = 真实角）
    f         N.m        折算到关节侧的动摩擦（同档上下行取同一个）

为什么分箱：I_act 是电流瞬时值，单点噪声大（实测 0 度附近 21~120 乱跳，
std 2.15 N.m），分箱平均之后斜率才看得见。tau_raw 不用分箱也干净，用来交叉验证。
"""

import sys
import os
import math

import numpy as np

BIN_DEG = 2.0
COUNT_TO_DEG = 360.0 / 524288.0     # 1° = 1456.36 counts


def load(path):
    """三种行都能吃：
         PV,t,leg,V_set,V_act,cnt,deg,I,tau,tau_filt   原始串口（10 列）
         PV,t,leg,V_set,V_act,deg,I,tau                紧凑（8 列）
         t,leg,V_set,V_act,deg,I,tau                   无前缀（7 列）
       列名表头/杂行靠 int() 抛异常自动跳过。"""
    legs, deg, cur, tau, vact, vset = [], [], [], [], [], []
    with open(path, "r", encoding="utf-8", errors="ignore") as f:
        for ln in f:
            ln = ln.strip()
            if not ln:
                continue
            p = [x.strip() for x in ln.split(",")]
            if p[0] == "PV":              # 去掉可选前缀
                p = p[1:]
            try:
                if len(p) == 8:           # 带 cnt 列
                    legs.append(int(p[1])); vset.append(float(p[2])); vact.append(float(p[3]))
                    deg.append(float(p[5])); cur.append(float(p[6])); tau.append(float(p[7]))
                elif len(p) == 7:
                    legs.append(int(p[1])); vset.append(float(p[2])); vact.append(float(p[3]))
                    deg.append(float(p[4])); cur.append(float(p[5])); tau.append(float(p[6]))
                else:
                    continue
            except ValueError:
                continue
    return (np.array(legs), np.array(deg), np.array(cur),
            np.array(tau), np.array(vact), np.array(vset))


def binned(deg, cur, tau, legs, w):
    lo = math.floor(deg.min() / w) * w
    hi = math.ceil(deg.max() / w) * w
    rows = []
    x = lo
    while x < hi:
        m = (deg >= x) & (deg < x + w)
        mu = m & (legs == 0)
        md = m & (legs != 0)
        if mu.sum() >= 2 and md.sum() >= 2:
            rows.append((x + w / 2.0,
                         cur[mu].mean(), cur[md].mean(),
                         tau[mu].mean(), tau[md].mean()))
        x += w
    return rows


def fit(theta, s, y):
    """网格搜 delta，其余参数线性最小二乘：y = M*sin(theta+d) + s*f"""
    best = None
    for d in np.arange(-20.0, 20.01, 0.05):
        a = np.sin(np.radians(theta + d))
        A = np.column_stack([a, s])
        coef, _, _, _ = np.linalg.lstsq(A, y, rcond=None)
        r = y - A @ coef
        ss = float(np.sum(r * r))
        if best is None or ss < best[0]:
            best = (ss, coef[0], coef[1], d)
    ss, M, f, d = best
    return M, f, d, ss


def fit_one(vs, deg, cur, tau, legs, act, w):
    """单个速度档：分箱 → 两个拟合。样本不足返回 None"""
    rows = binned(deg, cur, tau, legs, w)
    if len(rows) < 4:
        return None

    th = np.array([r[0] for r in rows])
    iu = np.array([r[1] for r in rows])
    idn = np.array([r[2] for r in rows])
    tu = np.array([r[3] for r in rows])
    td = np.array([r[4] for r in rows])
    tq = (tu + td) / 2.0                       # 上下行 tau 平均，与摩擦无关

    d_up = iu / 32.0 - tq                    # 每个箱的摩擦估计
    d_dn = tq - idn / 32.0
    f_up = float(np.mean(d_up))
    f_dn = float(np.mean(d_dn))
    # f 的标准误：箱间散布 / sqrt(箱数)，上下行样本合并
    f_err = float(np.std(np.concatenate([d_up, d_dn]))) / math.sqrt(2.0 * len(th))

    yy = np.concatenate([iu / 32.0, idn / 32.0])
    sgn = np.concatenate([np.ones(len(th)), -np.ones(len(th))])
    tt = np.concatenate([th, th])
    M1, f1, d1, e1 = fit(tt, sgn, yy)
    rms1 = math.sqrt(e1 / len(yy))

    M2, _f2, d2, e2 = fit(th, np.zeros(len(th)), tq)
    rms2 = math.sqrt(e2 / len(th))

    return dict(v=vs, degs=vs * COUNT_TO_DEG, rows=rows, n=len(deg),
                vact=act.mean() if len(act) else 0.0,
                vstd=act.std() if len(act) else 0.0,
                f_up=f_up, f_dn=f_dn, f=(f_up + f_dn) / 2.0, f_err=f_err,
                M1=M1, f1=f1, d1=d1, rms1=rms1,
                M2=M2, d2=d2, rms2=rms2,
                cur_std=cur.std())


def show(r, w):
    print("=" * 78)
    print("速度档 %.0f counts/s = %.2f deg/s：%d 行，%d 个 %.1f° 箱"
          % (r["v"], abs(r["degs"]), r["n"], len(r["rows"]), w))
    print("  V_act 实测 %.0f ± %.0f counts/s   I_act 单点 std %.1f permil = %.2f N.m"
          % (r["vact"], r["vstd"], r["cur_std"], r["cur_std"] / 32.0))
    if r["vstd"] < 1.0:
        print("  [注意] V_act 方差为 0，这列可能填的是指令值（重建日志），不能当实测速度")

    print("  %-9s %-7s %-7s %-7s %-7s" % ("角度箱", "I_up", "I_dn", "tau", "f_up"))
    for c, cu, cd, q_u, q_d in r["rows"]:
        tq = (q_u + q_d) / 2.0
        print("  %+9.1f %7.1f %7.1f %7.2f %7.2f"
              % (c, cu, cd, tq, cu / 32.0 - tq))

    print("  动摩擦：上行 %.2f、下行 %.2f、合并 %.2f ± %.2f N.m"
          % (r["f_up"], r["f_dn"], r["f"], r["f_err"]))
    print("  【电流拟合】 M = %.3f  delta = %+.2f°  f = %.3f  rms = %.3f N.m"
          % (r["M1"], r["d1"], r["f1"], r["rms1"]))
    print("  【力矩拟合】 M = %.3f  delta = %+.2f°            rms = %.3f N.m"
          % (r["M2"], r["d2"], r["rms2"]))


def main():
    if len(sys.argv) < 2:
        print(__doc__)
        return
    path = sys.argv[1]
    if len(sys.argv) > 2:
        global BIN_DEG
        BIN_DEG = float(sys.argv[2])
    if not os.path.exists(path):
        print("找不到文件:", path)
        return

    legs, deg, cur, tau, vact, vset = load(path)
    if len(deg) == 0:
        print("日志里没有 PV 行")
        return

    groups = sorted(set(np.abs(vset[np.abs(vset) > 0.5]).astype(int)))
    print("=" * 78)
    print("采样 %d 行，角度 %.2f ~ %.2f deg，速度档 %s"
          % (len(deg), deg.min(), deg.max(),
             " / ".join("%d" % v for v in groups) if groups else "(全 0)"))

    # 公共角度区间：三档起止角不同（含 0° 附近界面死区多少不同），
    # 不裁齐会让 M 差 1%，看着像物理，其实是区间效应
    rng = []
    for v in groups:
        m = (np.abs(vset) == v)
        if m.sum() >= 8:
            rng.append((deg[m].min(), deg[m].max()))
    lo = max(a for a, _ in rng)
    hi = min(b for _, b in rng)
    use_cut = (hi - lo) > 10.0
    if use_cut:
        print("公共角度区间裁剪：%.2f ~ %.2f deg（各档起止角不同）" % (lo, hi))

    results = []
    for v in groups:
        m = (np.abs(vset) == v)
        if use_cut:
            m = m & (deg >= lo) & (deg <= hi)
        r = fit_one(float(v), deg[m], cur[m], tau[m], legs[m], vact[m], BIN_DEG)
        if r is None:
            print("=" * 78)
            print("速度档 %d counts/s：分箱后不足 4 个箱，跳过（把分箱宽度调大）" % v)
            continue
        show(r, BIN_DEG)
        results.append(r)

    if len(results) < 2:
        print()
        if results:
            print("[提示] 只有 1 个速度档，无法分离库仑/黏性摩擦；上面单档结果可直接用")
        return

    print()
    print("=" * 78)
    print("【多速度汇总】")
    print("  %-10s %-12s %-11s %-13s %-9s" %
          ("速度d/s", "M(电流侧)", "M(力矩侧)", "f", "rms_tau"))
    for r in results:
        print("  %-10.2f %-12.3f %-11.3f %.3f ± %.3f  %-9.3f"
              % (abs(r["degs"]), r["M1"], r["M2"], r["f"], r["f_err"], r["rms2"]))

    xs = np.array([abs(r["degs"]) for r in results])
    ys = np.array([r["f"] for r in results])
    A = np.column_stack([xs, np.ones(len(xs))])
    coef, _, _, _ = np.linalg.lstsq(A, ys, rcond=None)
    c, fc = float(coef[0]), float(coef[1])
    dof = len(xs) - 2
    if dof > 0:
        r_ = ys - A @ coef
        s2 = float(r_ @ r_) / dof
        cov = s2 * np.linalg.inv(A.T @ A)
        c_err = math.sqrt(max(cov[0, 0], 0.0))
        fc_err = math.sqrt(max(cov[1, 1], 0.0))
    else:
        c_err = fc_err = float("nan")

    # 三点残差法会低估：三档 f 是同一套系统偏差。用单档 f 标准误传播兜底
    if len(results) >= 2:
        dv = xs.max() - xs.min()
        if dv > 0.1:
            c_err_pt = float(np.mean([r["f_err"] for r in results])) * 2.0 / dv
            if (c_err != c_err) or (c_err_pt > c_err):
                c_err = c_err_pt

    print()
    print("  f(v) = f_c + c*v   ->   f_c = %.3f ± %.3f N.m，c = %.4f ± %.4f N.m/(°/s)"
          % (fc, fc_err, c, c_err))
    print("  v = %.1f °/s 时黏性项 %.3f N.m，占库仑项 %.0f%%"
          % (xs.mean(), c * xs.mean(),
             (100.0 * abs(c * xs.mean()) / abs(fc)) if fc else 0.0))
    Ms = [r["M2"] for r in results]
    print("  M 三档一致性：%.3f ~ %.3f N.m（极差 %.1f%%）"
          % (min(Ms), max(Ms), 100.0 * (max(Ms) - min(Ms)) / np.mean(Ms)))

    if dof <= 0 or not (c_err == c_err):
        print("  -> 速度档只有 2 个，无法给出 c 的置信度，只能给一条直线")
    elif abs(c) < 2.0 * c_err:
        print("  -> |c| < 2σ，黏性项分辨不出来（等同于 0）：按纯库仑处理，用单一 f")
        print("     要硬分就得拉大速度跨度：现在 %.1f 倍，f 只差 %.2f N.m，小于单档噪声 %.2f N.m"
              % (xs.max() / max(xs.min(), 1e-9), ys.max() - ys.min(),
                 2.0 * float(np.mean([r["f_err"] for r in results]))))
    elif abs(c * xs.max()) < 0.2 * abs(fc):
        print("  -> 黏性项可分辨但很小（< 库仑项的 20%），按单一 f 用误差不大")
    else:
        print("  -> 黏性项显著，摩擦随速度变化，必须按速度分开用")


if __name__ == "__main__":
    main()
