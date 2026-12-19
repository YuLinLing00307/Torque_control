# -*- coding: utf-8 -*-
"""
扫频测试画图与汇总：解析固件 APP_JOINT_SWEEP=1 跑完打出的串口日志。
支持两条通道（固件宏 SWEEP_CH_PT 选择，脚本按日志内容自动识别）：
    PV 速度通道 0x60FF -> 0x6064 / 0x6078   （默认口径，输出 bode_pos/bode_cur/vel_* 等）
    PT 力矩通道 0x6071 -> 0x6078 / 0x6064   （输出 bode_cur/cur_f*/cur_all/wave_f*/quality）

用法：
    python plot_sweep.py 日志.txt [-o 输出目录]

日志里固件会打两类东西：
1) 停机后的汇总表
       [SWEEP]    f[Hz]  v_pk[cts/s]  A_pos[cts]  w*Apos/Av  phi[deg] ...
       [SWEEP]      1.0        87382      13982.7      1.005     -91.1 ...
       [SWEEP]      1.0 Hz   pos +13908.7 counts   cur +1.8 permil   cur_pk 364 permil
2) 每个频点的原始反馈波形（固件 Task 在静置段吐出，越限停机时 Stop 补吐半截）
       RAWBEGIN,<idx>,<f_Hz>,<v_pk>,<n>,<div>
       RAWCSV,<j>,<pos-pos_ref>,<cur>      j 是采样窗拍号（500 Hz），每 div 拍一行
       RAWEND

日志里没有速度反馈通道（TPDO1 只映射 0x6041 / 0x6064 / 0x6078），所以速度反馈由
原始位置差分数值求导得到 v_fb = d(pos)/dt（counts/s），再在频点 f 上做单频正交
解调，和命令正弦 v_cmd = v_pk·sin(2πf t) 比幅值/相位。

输出：
- summary.csv         每个频点一行（固件表 + 由原始波形重算的幅相，用于交叉核对）
- bode_pos.png        位置 Bode：幅比 w*A/Av（纯积分=1）与相位（纯积分=-90°）
- bode_cur.png        电流基波幅值 / 相位 / 三次谐波比
- wave_f<idx>.png     每个有原始波形的频点：位置、电流时域波形 + 理想积分曲线
- vel_f<idx>.png      命令速度正弦 vs 速度反馈正弦（含差分原始值与单频拟合）
- vel_all.png         所有频点的命令/反馈对比总览（每格 4 个周期）
- quality.png         位置幅值 vs 底噪、等效延迟、电流基波 vs 峰值

传给 GitHub 时只需要本脚本和 .log，图可以现跑，也可以一起提交。
"""

import argparse
import csv
import re
import sys
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

# Windows 中文字体；没有的话 matplotlib 会回退，不影响数据
try:
    plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
except Exception:
    pass
plt.rcParams["axes.unicode_minus"] = False

# ---- 和固件 app_joint.h 里一致的常量（只用于参考线/换算，不参与实测值）----
COUNTS_PER_REV = 524288.0
COUNTS_PER_DEG = COUNTS_PER_REV / 360.0
DT = 0.002                 # 递推周期 2 ms = 500 Hz
TAU_REF = 0.0156           # 待核实的纯延迟参考 15.6 ms
PERMIL_PER_NM = 32.6       # 1 N.m ~ 32.6 permil（11-27 标定）
TAU_FRIC = 2.70            # 传动链动摩擦 N.m（电机要出的力矩；NJ70 在减速器后读不到）
I1_FRIC_PERMIL = 4.0 / np.pi * TAU_FRIC * PERMIL_PER_NM   # 方波基波 ~112 permil
NOISE_POS = 1.26           # 静止位置底噪 std [counts]（12-09 无激励实测）

RE_TABLE = re.compile(
    r"^\[SWEEP\]\s+([\d.]+)\s+(\d+)\s+([\d.]+)\s+([\d.]+)\s+(-?[\d.]+)\s+(-?[\d.]+)"
    r"\s+\|\s+([\d.]+)\s+(-?[\d.]+)\s+([\d.]+)\s*$"
)
# PT 通道汇总行：f  A_tau  A_cur  A_cur/A_tau  phi_I  Td_I | A_pos  phi_pos
RE_TABLE_PT = re.compile(
    r"^\[SWEEP\]\s+([\d.]+)\s+([\d.]+)\s+([\d.]+)\s+([\d.]+)\s+(-?[\d.]+)\s+(-?[\d.]+)"
    r"\s+\|\s+([\d.]+)\s+(-?[\d.]+)\s*$"
)
RE_DC = re.compile(
    r"^\[SWEEP\]\s+([\d.]+) Hz\s+pos\s+([+-][\d.]+) counts\s+cur\s+([+-][\d.]+) permil"
    r"\s+cur_pk\s+(\d+) permil"
)
RE_RAW_BEGIN = re.compile(r"^RAWBEGIN,(\d+),([\d.]+),(\d+),(\d+),(\d+)\s*$")
RE_RAW_CSV = re.compile(r"^RAWCSV,(\d+),(-?\d+),(-?\d+)\s*$")


def read_text(path):
    raw = Path(path).read_bytes()
    for enc in ("utf-8-sig", "utf-8", "gbk"):
        try:
            return raw.decode(enc)
        except UnicodeDecodeError:
            continue
    return raw.decode("utf-8", errors="ignore")


def parse_log(text, is_pt=False):
    """返回 (rows, raws)。rows: 每个频点的汇总 dict 列表；raws: idx -> dict。"""
    rows, raws = [], {}
    cur_raw = None

    for ln in text.splitlines():
        ln = ln.strip("\r\n ")
        if is_pt:
            m = RE_TABLE_PT.match(ln)
            if m:
                f, a_tau, a_cur, ratio, phi_i, td_i, a_pos, phi_p = (float(x) for x in m.groups())
                rows.append({
                    "f_hz": f, "a_tau": a_tau, "A_cur": a_cur, "ratio": ratio,
                    "phi_I_deg": phi_i, "td_i_ms": td_i, "A_pos": a_pos,
                    "phi_pos_deg": phi_p,
                })
                continue
        else:
            m = RE_TABLE.match(ln)
            if m:
                f, vpk, apos, ratio, phi, pred, acur, phii, i3 = (float(x) for x in m.groups())
                rows.append({
                    "f_hz": f, "v_pk": vpk, "A_pos": apos, "ratio": ratio,
                    "phi_deg": phi, "pred_deg": pred, "A_cur": acur,
                    "phi_I_deg": phii, "I3_pct": i3,
                })
                continue

        m = RE_DC.match(ln)
        if m and rows:
            f, pdc, cdc, cpk = (float(x) for x in m.groups())
            for r in rows:
                if abs(r["f_hz"] - f) < 1e-6:
                    r["pos_dc"] = pdc
                    r["cur_dc"] = cdc
                    r["cur_pk"] = cpk
                    break
            continue

        m = RE_RAW_BEGIN.match(ln)
        if m:
            idx, f, vpk, n, div = m.groups()
            cur_raw = {
                "idx": int(idx), "f": float(f), "v_pk": float(vpk),
                "n_exp": int(n), "div": int(div), "j": [], "pos": [], "cur": [],
            }
            raws[int(idx)] = cur_raw
            continue

        m = RE_RAW_CSV.match(ln)
        if m and cur_raw is not None:
            j, p, c = (int(x) for x in m.groups())
            cur_raw["j"].append(j)
            cur_raw["pos"].append(p)
            cur_raw["cur"].append(c)
            continue

        if ln.startswith("RAWEND"):
            cur_raw = None
            continue

    # 汇总表里没有直流列时补空
    for r in rows:
        r.setdefault("pos_dc", float("nan"))
        r.setdefault("cur_dc", float("nan"))
        r.setdefault("cur_pk", float("nan"))

    return rows, raws


def _demod(th, x):
    """单频正交解调（和固件同一定义）：x ≈ A·sin(θ + φ)。

    A = 2/N·|Σ x·e^{jθ}|，φ = atan2(Σ x·cos, Σ x·sin)（度，相对 sin，+ = 超前）。
    """
    n = len(x)
    sn, cs = np.sin(th), np.cos(th)
    a = float(np.hypot(2.0 / n * np.sum(x * sn), 2.0 / n * np.sum(x * cs)))
    phi = float(np.degrees(np.arctan2(np.sum(x * cs), np.sum(x * sn))))
    return a, phi


def demod_raw(raw):
    """用 PC 端对原始波形做一遍正交解调，和固件表里的 A/phi 对账。

    原始数据每 div 拍存 1 点，但 j 是原始 500 Hz 拍号，所以 θ 用 j 算。
    """
    j = np.asarray(raw["j"], dtype=float)
    p = np.asarray(raw["pos"], dtype=float)
    c = np.asarray(raw["cur"], dtype=float)
    th = 2.0 * np.pi * raw["f"] * j * DT
    px, pp = _demod(th, p)
    cx, cp = _demod(th, c)
    # 速度反馈：位置中心差分求导（counts/s），再在同一频率上解调。
    # 原始位置是每 div 拍（4 ms）一个点，中心差分在频率 f 上自带 sinc 增益衰减
    # sin(ω·Δ)/(ω·Δ)：40 Hz 时是 0.84，不补回来会把 Av_fb/Av 低估成 0.443（真值 0.530）。
    # 这里按已知频点 f 除以该因子；解调结果应与 ω·A_pos/Av 完全一致。
    dt_s = raw["div"] * DT
    w = 2.0 * np.pi * raw["f"]
    sinc_gain = float(np.sin(w * dt_s) / (w * dt_s))
    v = np.gradient(p, dt_s) / sinc_gain
    vx, vp = _demod(th, v)
    return {
        "A_pos_raw": px, "phi_raw": pp, "A_cur_raw": cx, "phi_I_raw": cp,
        "pos_dc_raw": float(np.mean(p)), "cur_dc_raw": float(np.mean(c)),
        "A_v_raw": vx, "phi_v_raw": vp, "v_fb": v,
    }


def wrap180(a):
    return (a + 180.0) % 360.0 - 180.0


def plot_bode_pos(rows, out_png):
    if not rows:
        return
    f = np.array([r["f_hz"] for r in rows])
    ratio = np.array([r["ratio"] for r in rows])
    phi = np.array([r["phi_deg"] for r in rows])
    pred = -90.0 - 360.0 * f * TAU_REF

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(7.2, 6.6),
                                   gridspec_kw={"height_ratios": [1, 1.15]})
    ax1.plot(f, ratio, "o-", color="#1f77b4", lw=1.6, ms=6, label="实测  ω·Apos/Av（= Av_fb/Av）")
    ax1.axhline(1.0, color="0.45", ls="--", lw=1.0, label="纯积分 = 1")
    ax1.set_xscale("log")
    ax1.set_ylabel("幅比  ω·Apos/Av")
    ax1.grid(True, which="both", ls=":", alpha=0.5)
    ax1.legend(loc="best", fontsize=9)
    ax1.set_title("PV 速度通道 0x60FF 正弦 → 0x6064 位置")

    ax2.plot(f, phi, "o-", color="#d62728", lw=1.6, ms=6, label="实测 φ（位置，相对速度正弦）")
    ax2.axhline(-90.0, color="0.45", ls="--", lw=1.0, label="纯积分 = −90°")
    ax2.plot(f, pred, ":", color="#1f77b4", lw=1.2,
             label=f"−90° − 360°·f·{TAU_REF*1000:.1f}ms")
    ax2.set_xscale("log")
    ax2.set_xlabel("频率 [Hz]")
    ax2.set_ylabel("φ [deg]  (+ = 超前)")
    ax2.set_ylim(-180, 60)
    ax2.grid(True, which="both", ls=":", alpha=0.5)
    ax2.legend(loc="best", fontsize=9)

    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def plot_bode_cur(rows, out_png):
    if not rows:
        return
    f = np.array([r["f_hz"] for r in rows])
    a_cur = np.array([r["A_cur"] for r in rows])
    phi_i = np.array([r["phi_I_deg"] for r in rows])
    i3 = np.array([r["I3_pct"] for r in rows])

    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(7.2, 8.8))
    ax[0].plot(f, a_cur, "o-", color="#2ca02c", lw=1.6, ms=6, label="实测电流基波 A_cur")
    ax[0].axhline(I1_FRIC_PERMIL, color="0.45", ls="--", lw=1.0,
                  label=f"纯摩擦方波基波 ≈ {I1_FRIC_PERMIL:.0f}‰ ({TAU_FRIC} N·m，NJ70 看不到)")
    ax[0].set_yscale("log")
    ax[0].set_ylabel("A_cur [permil]")
    ax[0].grid(True, which="both", ls=":", alpha=0.5)
    ax[0].legend(loc="best", fontsize=9)
    ax[0].set_title("PV 速度通道 0x60FF 正弦 → 0x6078 电流")

    ax[1].plot(f, phi_i, "o-", color="#9467bd", lw=1.6, ms=6, label="φ_I (相对速度正弦)")
    ax[1].axhline(0.0, color="0.6", ls=":", lw=0.8)
    ax[1].set_ylabel("φ_I [deg]")
    ax[1].grid(True, which="both", ls=":", alpha=0.5)
    ax[1].legend(loc="best", fontsize=9)

    ax[2].plot(f, i3, "o-", color="#8c564b", lw=1.6, ms=6, label="I3/I1 [%]")
    ax[2].axhline(100.0 / 3.0, color="0.45", ls="--", lw=1.0, label="方波 33%")
    ax[2].set_xscale("log")
    ax[2].set_xlabel("频率 [Hz]")
    ax[2].set_ylabel("三次谐波比 [%]")
    ax[2].grid(True, which="both", ls=":", alpha=0.5)
    ax[2].legend(loc="best", fontsize=9)

    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def plot_wave(raw, out_png, cur_lim=700.0, pt=False):
    j = np.asarray(raw["j"], dtype=float)
    t = j * DT
    pos = np.asarray(raw["pos"], dtype=float)
    cur = np.asarray(raw["cur"], dtype=float)
    f = raw["f"]
    av = raw["v_pk"]

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(8.0, 5.6))
    ax1.plot(t, pos, lw=0.8, color="#1f77b4", label="pos − pos_ref [counts]")
    if pt:
        # PT：±30 permil 小于静摩擦，臂应不动，位置基准线画 0
        ax1.axhline(0.0, color="0.45", ls="--", lw=1.0, label="臂应静止（0）")
        ax1.set_ylabel("位置偏差 [counts]")
        ax1.grid(True, ls=":", alpha=0.5)
        ax1.legend(loc="best", fontsize=8)
        ax1.set_title(f"PT 扫频原始波形  idx={raw['idx']}  f={f:g} Hz  A_tau={av:.1f} permil  N={len(j)}")
    else:
        w = 2.0 * np.pi * f
        # 理想积分：θ(t) = A/(2πf) * (1 − cos(2πf t))，这里 A 是速度峰值 [counts/s]
        ideal = av / w * (1.0 - np.cos(w * t))
        ax1.plot(t, ideal, lw=1.0, ls="--", color="#ff7f0e", alpha=0.85,
                 label="理想积分 A/ω·(1−cosωt)")
        ax1.set_ylabel("位置偏差 [counts]")
        ax1.grid(True, ls=":", alpha=0.5)
        ax1.legend(loc="best", fontsize=8)
        ax1.set_title(f"扫频原始波形  idx={raw['idx']}  f={f:g} Hz  v_pk={av:.0f} counts/s"
                      f"  ({av / COUNTS_PER_DEG:.1f} deg/s)  N={len(j)}")

    ax2.plot(t, cur, lw=0.8, color="#2ca02c", label="0x6078 电流 [permil]")
    ax2.axhline(cur_lim, color="#d62728", ls="--", lw=0.9, label=f"电流安全线 ±{cur_lim:.0f}‰")
    ax2.axhline(-cur_lim, color="#d62728", ls="--", lw=0.9)
    ax2.set_xlabel("时间（采样窗内） [s]")
    ax2.set_ylabel("电流 [permil]")
    ax2.grid(True, ls=":", alpha=0.5)
    ax2.legend(loc="best", fontsize=8)

    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def _vel_curves(raw):
    """返回 (j, t, v_cmd, v_fb_raw, v_fb_fit, A_v, phi_v, t_d_ms)。"""
    j = np.asarray(raw["j"], dtype=float)
    t = j * DT
    f = raw["f"]
    av = raw["v_pk"]
    th = 2.0 * np.pi * f * j * DT
    v = np.asarray(raw["v_fb"], dtype=float)
    a_v, phi_v = _demod(th, v)
    v_cmd = av * np.sin(th)
    v_fit = a_v * np.sin(th + np.radians(phi_v))
    t_d_ms = -phi_v / (360.0 * f) * 1000.0
    return j, t, v_cmd, v, v_fit, a_v, phi_v, t_d_ms


def plot_vel(raw, out_png):
    """命令速度正弦 vs 速度反馈正弦（全窗 + 放大 4 个周期）。

    命令和拟合正弦是解析式，用密采样画成光滑曲线；原始差分 v_fb 只存在于
    RAW 的 4 ms 采样点上，按点连浅色线（40 Hz 时每周期只有 6.25 个点）。
    """
    j, t, v_cmd, v_fb, v_fit, a_v, phi_v, t_d = _vel_curves(raw)
    f = raw["f"]
    av = raw["v_pk"]
    ratio = a_v / av
    t_end = float(t[-1])
    td = np.linspace(0.0, t_end, 1601)
    thd = 2.0 * np.pi * f * td
    cmd_d = av * np.sin(thd)
    fit_d = a_v * np.sin(thd + np.radians(phi_v))
    ncyc_total = max(1.0, f * t_end)
    zoom_cyc = 4.0 if ncyc_total > 4.5 else max(1.0, round(ncyc_total / 2.0))
    t_zoom = min(t_end, zoom_cyc / f)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.4, 6.2))
    for ax in (ax1, ax2):
        ax.plot(td, cmd_d, ls="--", color="0.25", lw=1.3, label="命令 v_cmd = v_pk·sin(2πf t)")
        ax.plot(t, v_fb, color="#1f77b4", lw=0.7, marker=".", ms=2.5, alpha=0.55,
                label="速度反馈 v_fb = d(pos)/dt（RAW 差分，4 ms 点）")
        ax.plot(td, fit_d, color="#d62728", lw=1.5,
                label=f"v_fb 单频拟合 A={a_v:.0f} cts/s, φ={phi_v:+.1f}°")
        ax.grid(True, ls=":", alpha=0.5)
        ax.set_ylabel("速度 [counts/s]")
        ax.set_xlim(0, t_zoom)
    ax1.set_title(f"速度指令 vs 速度反馈  idx={raw['idx']}  f={f:g} Hz  "
                  f"v_pk={av:.0f} cts/s ({av / COUNTS_PER_DEG:.2f} deg/s)")
    ax1.text(0.985, 0.95,
             f"幅比 Av_fb/Av = {ratio:.3f}\n相位 φ_v = {phi_v:+.1f}°\n等效延迟 T_d = {t_d:+.2f} ms",
             transform=ax1.transAxes, ha="right", va="top", fontsize=9,
             bbox=dict(boxstyle="round", fc="white", ec="0.7", alpha=0.9))
    ax1.legend(loc="lower left", fontsize=7.5, ncol=1)
    ax2.set_title(f"放大：前 {zoom_cyc:g} 个周期（0 ~ {t_zoom:.3g} s）", fontsize=10)
    ax2.set_xlabel("时间（采样窗内） [s]")

    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def plot_vel_all(rows, raws, out_png):
    """所有频点总览：每格 4 个周期，命令虚线 vs 反馈拟合实线（+ 原始差分浅色）。"""
    n = len(rows)
    if n == 0:
        return
    ncol = 2
    nrow = (n + ncol - 1) // ncol
    fig, axes = plt.subplots(nrow, ncol, figsize=(10.5, 2.05 * nrow + 0.6),
                             squeeze=False)
    for k, r in enumerate(rows):
        ax = axes[k // ncol][k % ncol]
        f = r["f_hz"]
        raw = None
        for rr in raws.values():
            if abs(rr["f"] - f) < 1e-6:
                raw = rr
                break
        if raw is None or "v_fb" not in raw:
            ax.text(0.5, 0.5, f"{f:g} Hz：日志无 RAW 块", ha="center", va="center",
                    transform=ax.transAxes, fontsize=9)
            ax.set_xticks([])
            ax.set_yticks([])
            ax.set_title(f"f = {f:g} Hz", fontsize=9)
            continue
        j, t, v_cmd, v_fb, v_fit, a_v, phi_v, t_d = _vel_curves(raw)
        t1 = min(4.0, 4.0 / f)
        td = np.linspace(0.0, t1, 401)
        thd = 2.0 * np.pi * f * td
        ax.plot(td, r["v_pk"] * np.sin(thd), ls="--", color="0.25", lw=1.0)
        ax.plot(td, a_v * np.sin(thd + np.radians(phi_v)), color="#d62728", lw=1.3)
        m = t <= t1 + 1e-9
        ax.plot(t[m], v_fb[m], color="#1f77b4", lw=0.6, marker=".", ms=2, alpha=0.45)
        ax.axhline(0, color="0.8", lw=0.6)
        ax.grid(True, ls=":", alpha=0.45)
        ax.set_xlim(0, t1)
        ax.set_title(f"f = {f:g} Hz   Av_fb/Av = {a_v / r['v_pk']:.3f}   φ_v = {phi_v:+.1f}°",
                     fontsize=9)
    for k in range(n, nrow * ncol):
        axes[k // ncol][k % ncol].axis("off")
    fig.suptitle("命令速度正弦（虚线） vs 速度反馈 v_fb = d(pos)/dt（红：单频拟合；浅蓝：原始差分）",
                 fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def plot_quality(rows, out_png):
    """数据质量总览：位置幅值 vs 底噪、等效延迟、电流基波 vs 峰值。"""
    if not rows:
        return
    f = np.array([r["f_hz"] for r in rows])
    apos = np.array([r["A_pos"] for r in rows])
    phi = np.array([r["phi_deg"] for r in rows])
    a_cur = np.array([r["A_cur"] for r in rows])
    c_pk = np.array([r["cur_pk"] for r in rows])
    td = (-90.0 - phi) / (360.0 * f) * 1000.0

    fig, ax = plt.subplots(3, 1, sharex=True, figsize=(7.4, 9.0))

    ax[0].loglog(f, apos, "o-", color="#1f77b4", lw=1.5, ms=6, label="实测位置幅值 A_pos")
    ax[0].axhline(NOISE_POS, color="0.45", ls="--", lw=1.0,
                  label=f"静止位置底噪 std = {NOISE_POS} counts（12-09 实测）")
    for x, y in zip(f, apos):
        ax[0].annotate(f"{y:.1f}", (x, y), textcoords="offset points", xytext=(0, 7),
                       ha="center", fontsize=7)
    ax[0].set_ylabel("A_pos [counts]")
    ax[0].grid(True, which="both", ls=":", alpha=0.5)
    ax[0].legend(loc="best", fontsize=8.5)
    ax[0].set_title("扫频数据质量：位置幅值 / 等效延迟 / 电流基波与峰值")

    ax[1].semilogx(f, td, "o-", color="#d62728", lw=1.5, ms=6, label="等效延迟 T_d = (−90° − φ) / 360°f")
    ax[1].set_ylabel("T_d [ms]")
    ax[1].grid(True, which="both", ls=":", alpha=0.5)
    ax[1].legend(loc="best", fontsize=8.5)

    ax[2].loglog(f, a_cur, "o-", color="#2ca02c", lw=1.5, ms=6, label="A_cur 电流基波")
    ax[2].loglog(f, c_pk, "s--", color="#ff7f0e", lw=1.3, ms=5, label="cur_pk 电流峰值 |cur−基线|")
    ax[2].axhline(I1_FRIC_PERMIL, color="0.45", ls="--", lw=1.0,
                  label=f"摩擦方波基波 ≈ {I1_FRIC_PERMIL:.0f}‰")
    ax[2].set_xlabel("频率 [Hz]")
    ax[2].set_ylabel("电流 [permil]")
    ax[2].grid(True, which="both", ls=":", alpha=0.5)
    ax[2].legend(loc="best", fontsize=8.5)

    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


# ======================= PT 力矩通道 =======================

def _cur_curves(raw):
    """PT：返回 (j, t, c_cmd, c_fb, c_fit, A_cur, phi_I, Td_I_ms)。"""
    j = np.asarray(raw["j"], dtype=float)
    t = j * DT
    f = raw["f"]
    a_tau = raw["v_pk"]          # RAWBEGIN 第 4 列：PT 下是力矩指令幅值 [permil]
    th = 2.0 * np.pi * f * j * DT
    c = np.asarray(raw["cur"], dtype=float)
    a_c, phi_c = _demod(th, c)
    c_cmd = a_tau * np.sin(th)
    c_fit = a_c * np.sin(th + np.radians(phi_c))
    td_ms = -phi_c / (360.0 * f) * 1000.0 if f > 0 else float("nan")
    return j, t, c_cmd, c, c_fit, a_c, phi_c, td_ms


def plot_bode_pt(rows, out_png):
    if not rows:
        return
    f = np.array([r["f_hz"] for r in rows])
    ratio = np.array([r["ratio"] for r in rows])
    phi = np.array([r["phi_I_deg"] for r in rows])
    td = np.array([-r["phi_I_deg"] / (360.0 * r["f_hz"]) * 1000.0 for r in rows])

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(7.4, 6.8))
    ax1.plot(f, ratio, "o-", color="#2ca02c", lw=1.6, ms=6, label="实测 A_cur/A_tau")
    ax1.axhline(1.0, color="0.45", ls="--", lw=1.0, label="1.0 = 完全跟随")
    ax1.axhline(0.707, color="#d62728", ls=":", lw=1.0, label="−3 dB = 0.707")
    ax1.set_xscale("log")
    ax1.set_ylabel("幅比 A_cur / A_tau")
    ax1.grid(True, which="both", ls=":", alpha=0.5)
    ax1.legend(loc="best", fontsize=9)
    ax1.set_title("PT 力矩通道 0x6071 正弦 → 0x6078 电流")

    ax2.plot(f, phi, "o-", color="#9467bd", lw=1.6, ms=6, label="实测 φ_I（相对力矩指令）")
    ax2.axhline(0.0, color="0.45", ls="--", lw=1.0, label="0° = 同相")
    ax2.axhline(-45.0, color="#d62728", ls=":", lw=1.0, label="一阶 −3 dB 点 = −45°")
    ax2.set_xscale("log")
    ax2.set_xlabel("频率 [Hz]")
    ax2.set_ylabel("φ_I [deg]  (+ = 超前)")
    ax2.grid(True, which="both", ls=":", alpha=0.5)
    ax2.legend(loc="best", fontsize=9)
    ax2b = ax2.twinx()
    ax2b.plot(f, td, "s--", color="#8c564b", lw=1.0, ms=4, alpha=0.7)
    ax2b.set_ylabel("等效延迟 T_d = −φ/360f [ms]", color="#8c564b")
    ax2b.tick_params(axis="y", colors="#8c564b")

    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def plot_cur(raw, out_png):
    """PT：力矩指令正弦 vs 电流反馈 0x6078（全窗 + 放大）。"""
    j, t, c_cmd, c_fb, c_fit, a_c, phi_c, td = _cur_curves(raw)
    f = raw["f"]
    a_tau = raw["v_pk"]
    ratio = a_c / a_tau if a_tau else float("nan")
    t_end = float(t[-1])
    td_d = np.linspace(0.0, t_end, 1601)
    thd = 2.0 * np.pi * f * td_d
    cmd_d = a_tau * np.sin(thd)
    fit_d = a_c * np.sin(thd + np.radians(phi_c))
    ncyc_total = max(1.0, f * t_end)
    zoom_cyc = 4.0 if ncyc_total > 4.5 else max(1.0, round(ncyc_total / 2.0))
    t_zoom = min(t_end, zoom_cyc / f)

    fig, (ax1, ax2) = plt.subplots(2, 1, figsize=(8.4, 6.2))
    for ax in (ax1, ax2):
        ax.plot(td_d, cmd_d, ls="--", color="0.25", lw=1.3, label="力矩指令 τ_cmd = A_tau·sin(2πf t)")
        ax.plot(t, c_fb, color="#1f77b4", lw=0.7, marker=".", ms=2.5, alpha=0.55,
                label="电流反馈 0x6078（RAW 4 ms 点）")
        ax.plot(td_d, fit_d, color="#d62728", lw=1.5,
                label=f"电流单频拟合 A={a_c:.1f}‰, φ={phi_c:+.1f}°")
        ax.grid(True, ls=":", alpha=0.5)
        ax.set_ylabel("力矩指令 / 电流 [permil]")
        ax.set_xlim(0, t_zoom)
    ax1.set_title(f"力矩指令 vs 电流反馈  idx={raw['idx']}  f={f:g} Hz  A_tau={a_tau:.1f}‰")
    ax1.text(0.985, 0.95,
             f"A_cur/A_tau = {ratio:.3f}\n相位 φ_I = {phi_c:+.1f}°\n等效延迟 T_d = {td:+.2f} ms",
             transform=ax1.transAxes, ha="right", va="top", fontsize=9,
             bbox=dict(boxstyle="round", fc="white", ec="0.7", alpha=0.9))
    ax1.legend(loc="lower left", fontsize=7.5)
    ax2.set_title(f"放大：前 {zoom_cyc:g} 个周期（0 ~ {t_zoom:.3g} s）", fontsize=10)
    ax2.set_xlabel("时间（采样窗内） [s]")
    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def plot_cur_all(rows, raws, out_png):
    n = len(rows)
    if n == 0:
        return
    ncol = 2
    nrow = (n + ncol - 1) // ncol
    fig, axes = plt.subplots(nrow, ncol, figsize=(10.5, 2.05 * nrow + 0.6), squeeze=False)
    for k, r in enumerate(rows):
        ax = axes[k // ncol][k % ncol]
        f = r["f_hz"]
        raw = next((rr for rr in raws.values() if abs(rr["f"] - f) < 1e-6), None)
        if raw is None:
            ax.text(0.5, 0.5, f"{f:g} Hz：日志无 RAW 块", ha="center", va="center",
                    transform=ax.transAxes, fontsize=8)
            ax.set_xticks([])
            ax.set_yticks([])
            ax.set_title(f"f = {f:g} Hz", fontsize=9)
            continue
        j, t, c_cmd, c_fb, c_fit, a_c, phi_c, td = _cur_curves(raw)
        t1 = min(4.0, 4.0 / f)
        td_d = np.linspace(0.0, t1, 401)
        thd = 2.0 * np.pi * f * td_d
        ax.plot(td_d, r["a_tau"] * np.sin(thd), ls="--", color="0.25", lw=1.0)
        ax.plot(td_d, a_c * np.sin(thd + np.radians(phi_c)), color="#d62728", lw=1.3)
        m = t <= t1 + 1e-9
        ax.plot(t[m], c_fb[m], color="#1f77b4", lw=0.6, marker=".", ms=2, alpha=0.45)
        ax.axhline(0, color="0.8", lw=0.6)
        ax.grid(True, ls=":", alpha=0.45)
        ax.set_xlim(0, t1)
        ax.set_title(f"f = {f:g} Hz   A_cur/A_tau = {a_c / r['a_tau']:.3f}   φ_I = {phi_c:+.1f}°",
                     fontsize=9)
    for k in range(n, nrow * ncol):
        axes[k // ncol][k % ncol].axis("off")
    fig.suptitle("PT：力矩指令正弦（虚线） vs 电流反馈 0x6078（红：单频拟合；浅蓝：RAW）", fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def plot_quality_pt(rows, out_png):
    if not rows:
        return
    f = np.array([r["f_hz"] for r in rows])
    apos = np.array([r["A_pos"] for r in rows])
    a_cur = np.array([r["A_cur"] for r in rows])
    c_pk = np.array([r["cur_pk"] for r in rows])
    a_tau = np.array([r["a_tau"] for r in rows])

    fig, ax = plt.subplots(2, 1, sharex=True, figsize=(7.4, 6.4))
    ax[0].loglog(f, apos, "o-", color="#1f77b4", lw=1.5, ms=6, label="实测位置幅值 A_pos（臂应不动）")
    ax[0].axhline(NOISE_POS, color="0.45", ls="--", lw=1.0, label=f"静止位置底噪 std = {NOISE_POS} counts")
    ax[0].axhline(5.0 * COUNTS_PER_DEG, color="#d62728", ls=":", lw=1.0, label="位置安全线 5°")
    for x, y in zip(f, apos):
        ax[0].annotate(f"{y:.1f}", (x, y), textcoords="offset points", xytext=(0, 7), ha="center", fontsize=7)
    ax[0].set_ylabel("A_pos [counts]")
    ax[0].grid(True, which="both", ls=":", alpha=0.5)
    ax[0].legend(loc="best", fontsize=8)
    ax[0].set_title("PT 数据质量：臂是否被推动 / 电流基波与峰值")

    ax[1].loglog(f, a_cur, "o-", color="#2ca02c", lw=1.5, ms=6, label="A_cur 电流基波")
    ax[1].loglog(f, c_pk, "s--", color="#ff7f0e", lw=1.3, ms=5, label="cur_pk 电流峰值 |cur−基线|")
    ax[1].loglog(f, a_tau, "^:", color="0.45", lw=1.2, ms=5, label="A_tau 指令幅值")
    ax[1].set_xlabel("频率 [Hz]")
    ax[1].set_ylabel("电流 / 指令 [permil]")
    ax[1].grid(True, which="both", ls=":", alpha=0.5)
    ax[1].legend(loc="best", fontsize=8)
    fig.tight_layout()
    fig.savefig(out_png, dpi=150)
    plt.close(fig)


def run_pt(rows, raws, outdir):
    for idx, raw in sorted(raws.items()):
        if len(raw["j"]) >= 8:
            raw.update(demod_raw(raw))
    cols = ["f_hz", "a_tau", "A_cur", "ratio", "phi_I_deg", "td_i_ms",
            "A_pos", "phi_pos_deg", "pos_dc", "cur_dc", "cur_pk",
            "A_pos_raw", "phi_raw", "A_cur_raw", "phi_I_raw"]
    with open(outdir / "summary.csv", "w", newline="", encoding="utf-8") as fp:
        w = csv.writer(fp)
        w.writerow(cols)
        for r in rows:
            raw = next((rr for rr in raws.values() if abs(rr["f"] - r["f_hz"]) < 1e-6), None)
            line = []
            for k in cols:
                if k in r:
                    v = r[k]
                    line.append(f"{v:.4f}" if isinstance(v, float) else v)
                elif raw is not None and k in raw:
                    line.append(f"{raw[k]:.4f}")
                else:
                    line.append("")
            w.writerow(line)

    plot_bode_pt(rows, outdir / "bode_cur.png")
    for idx, raw in sorted(raws.items()):
        if len(raw["j"]) >= 8:
            plot_wave(raw, outdir / f"wave_f{idx}.png", pt=True)
            plot_cur(raw, outdir / f"cur_f{idx}.png")
    plot_cur_all(rows, raws, outdir / "cur_all.png")
    plot_quality_pt(rows, outdir / "quality.png")

    print(f"[PT 力矩通道] 频点汇总 {len(rows)} 个，原始波形块 {len(raws)} 个 -> {outdir}")
    for r in rows:
        print(f"  {r['f_hz']:5.1f} Hz  A_tau {r['a_tau']:6.1f}‰  A_cur {r['A_cur']:6.1f}‰"
              f"  A_cur/A_tau {r['ratio']:.3f}  φ_I {r['phi_I_deg']:+7.2f}°"
              f"  Td_I {r['td_i_ms']:+6.2f} ms  A_pos {r['A_pos']:6.1f} cts  φ_pos {r['phi_pos_deg']:+7.2f}°")
    missing = [r["f_hz"] for r in rows
               if not any(abs(rr["f"] - r["f_hz"]) < 1e-6 for rr in raws.values())]
    if missing:
        print("  注意：日志里缺这些频点的 RAW 块：" + ", ".join(f"{f:g} Hz" for f in missing))
    for idx, raw in sorted(raws.items()):
        if "A_cur_raw" in raw:
            r = next((r for r in rows if abs(r["f_hz"] - raw["f"]) < 1e-6), None)
            if r is not None:
                print(f"  [RAW idx={idx} f={raw['f']:g} Hz] A_cur {raw['A_cur_raw']:.1f} vs 表 {r['A_cur']:.1f}"
                      f"   φ_I {raw['phi_I_raw']:.2f} vs 表 {r['phi_I_deg']:.2f}"
                      f"   A_pos {raw['A_pos_raw']:.1f} vs 表 {r['A_pos']:.1f}")
    return 0


def main(argv=None):
    ap = argparse.ArgumentParser(description="扫频测试日志解析与画图")
    ap.add_argument("log", help="串口日志文本（UTF-8 或 GBK）")
    ap.add_argument("-o", "--outdir", default=None, help="输出目录（默认 <日志名>_out）")
    args = ap.parse_args(argv)

    log_path = Path(args.log)
    outdir = Path(args.outdir) if args.outdir else log_path.with_name(log_path.stem + "_out")
    outdir.mkdir(parents=True, exist_ok=True)

    text = read_text(log_path)
    is_pt = ("PT 力矩通道" in text) or ("0x6071 正弦力矩" in text)
    rows, raws = parse_log(text, is_pt=is_pt)

    if not rows:
        print("没解析到 [SWEEP] 汇总行（是不是日志里没有跑完的扫频段？）")
        return 1

    if is_pt:
        return run_pt(rows, raws, outdir)

    # 原始波形复核（含速度反馈差分 + 单频解调）
    for idx, raw in sorted(raws.items()):
        if len(raw["j"]) < 8:
            continue
        d = demod_raw(raw)
        raw.update(d)

    # summary.csv
    base_cols = ["f_hz", "v_pk", "A_pos", "ratio", "phi_deg", "pred_deg",
                 "A_cur", "phi_I_deg", "I3_pct", "pos_dc", "cur_dc", "cur_pk"]
    raw_cols = ["A_pos_raw", "phi_raw", "A_cur_raw", "phi_I_raw",
                "A_v_raw", "phi_v_raw"]
    extra_cols = ["ratio_v", "delay_ms"]
    with open(outdir / "summary.csv", "w", newline="", encoding="utf-8") as fp:
        w = csv.writer(fp)
        w.writerow(base_cols + extra_cols + raw_cols)
        for r in rows:
            raw = None
            for rr in raws.values():
                if abs(rr["f"] - r["f_hz"]) < 1e-6:
                    raw = rr
                    break
            if raw is not None and "A_v_raw" in raw:
                ratio_v = raw["A_v_raw"] / r["v_pk"]
                delay_ms = -raw["phi_v_raw"] / (360.0 * r["f_hz"]) * 1000.0
            else:
                ratio_v, delay_ms = "", ""
            line = []
            for k in base_cols:
                val = r.get(k, "")
                line.append(f"{val:.4f}" if isinstance(val, float) else val)
            line.append(f"{ratio_v:.4f}" if ratio_v != "" else "")
            line.append(f"{delay_ms:.4f}" if delay_ms != "" else "")
            for k in raw_cols:
                line.append(f"{raw[k]:.4f}" if (raw is not None and k in raw) else "")
            w.writerow(line)

    plot_bode_pos(rows, outdir / "bode_pos.png")
    plot_bode_cur(rows, outdir / "bode_cur.png")
    for idx, raw in sorted(raws.items()):
        if len(raw["j"]) >= 8:
            plot_wave(raw, outdir / f"wave_f{idx}.png")
            plot_vel(raw, outdir / f"vel_f{idx}.png")
    plot_vel_all(rows, raws, outdir / "vel_all.png")
    plot_quality(rows, outdir / "quality.png")

    print(f"频点汇总 {len(rows)} 个，原始波形块 {len(raws)} 个 -> {outdir}")
    for r in rows:
        ms = (-90.0 - r["phi_deg"]) / (360.0 * r["f_hz"]) * 1000.0
        line = (f"  {r['f_hz']:5.1f} Hz  A_pos {r['A_pos']:9.1f}  ratio {r['ratio']:.3f}"
                f"  phi {r['phi_deg']:7.2f}  → T_d {ms:+6.2f} ms"
                f"  A_cur {r['A_cur']:6.1f}  phi_I {r['phi_I_deg']:6.1f}")
        for raw in raws.values():
            if abs(raw["f"] - r["f_hz"]) < 1e-6 and "A_v_raw" in raw:
                line += (f" | v_fb/Av {raw['A_v_raw'] / r['v_pk']:.3f}"
                         f"  phi_v {raw['phi_v_raw']:+6.2f}°"
                         f"  T_d_v {-raw['phi_v_raw'] / (360.0 * r['f_hz']) * 1000.0:+5.2f} ms")
        print(line)
    missing = [r["f_hz"] for r in rows
               if not any(abs(rr["f"] - r["f_hz"]) < 1e-6 for rr in raws.values())]
    if missing:
        print("  注意：日志里缺这些频点的 RAW 块：" +
              ", ".join(f"{f:g} Hz" for f in missing))
    if raws:
        for idx, raw in sorted(raws.items()):
            if "A_pos_raw" in raw:
                r = next((r for r in rows if abs(r["f_hz"] - raw["f"]) < 1e-6), None)
                if r is not None:
                    print(f"  [RAW idx={idx} f={raw['f']:g} Hz] "
                          f"A_pos {raw['A_pos_raw']:.1f} vs 表 {r['A_pos']:.1f}"
                          f"   phi {raw['phi_raw']:.2f} vs 表 {r['phi_deg']:.2f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
