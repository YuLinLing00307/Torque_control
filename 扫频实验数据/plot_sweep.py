# -*- coding: utf-8 -*-
"""
扫频测试画图与汇总：解析固件 APP_JOINT_SWEEP=1 跑完打出的串口日志。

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

输出：
- summary.csv         每个频点一行（汇总 + 由原始波形重算的幅相，用于交叉核对）
- bode_pos.png        位置 Bode：幅比 w*A/Av（纯积分=1）与相位（纯积分=-90°）
- bode_cur.png        电流基波幅值 / 相位 / 三次谐波比
- wave_f<idx>.png     每个有原始波形的频点：位置、电流时域波形 + 理想积分曲线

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
TAU_FRIC = 2.70            # 传动链动摩擦 N.m（传感器侧）
I1_FRIC_PERMIL = 4.0 / np.pi * TAU_FRIC * PERMIL_PER_NM   # 方波基波 ~112 permil

RE_TABLE = re.compile(
    r"^\[SWEEP\]\s+([\d.]+)\s+(\d+)\s+([\d.]+)\s+([\d.]+)\s+(-?[\d.]+)\s+(-?[\d.]+)"
    r"\s+\|\s+([\d.]+)\s+(-?[\d.]+)\s+([\d.]+)\s*$"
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


def parse_log(text):
    """返回 (rows, raws)。rows: 每个频点的汇总 dict 列表；raws: idx -> dict。"""
    rows, raws = [], {}
    cur_raw = None

    for ln in text.splitlines():
        ln = ln.strip("\r\n ")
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


def demod_raw(raw):
    """用 PC 端对原始波形做一遍正交解调，和固件表里的 A/phi 对账。

    和固件完全同一套定义：x = x0 * sin(2π f j DT)，A = 2/N * |Σx·e^{jθ}|，
    phi = atan2(Σx·sin, Σx·cos)，相对速度正弦，+ = 超前。
    注意原始数据是每 div 拍存 1 点，但 j 是原始 500 Hz 拍号，所以 θ 用 j 算。
    """
    j = np.asarray(raw["j"], dtype=float)
    p = np.asarray(raw["pos"], dtype=float)
    c = np.asarray(raw["cur"], dtype=float)
    f = raw["f"]
    th = 2.0 * np.pi * f * j * DT
    sn, cs = np.sin(th), np.cos(th)
    n = len(j)
    # 窗长用完整 4 s 对应的点数（n_exp * div / 2）？固件是用整个 2000 拍求和，
    # 这里抽点是 2 拍 1 点，求和后系数不变（少了奇数点，对整周期频点影响 <1e-3）。
    px = np.hypot(2.0 / n * np.sum(p * sn), 2.0 / n * np.sum(p * cs))
    pp = np.degrees(np.arctan2(np.sum(p * cs), np.sum(p * sn)))
    cx = np.hypot(2.0 / n * np.sum(c * sn), 2.0 / n * np.sum(c * cs))
    cp = np.degrees(np.arctan2(np.sum(c * cs), np.sum(c * sn)))
    return {"A_pos_raw": px, "phi_raw": pp, "A_cur_raw": cx, "phi_I_raw": cp,
            "pos_dc_raw": float(np.mean(p)), "cur_dc_raw": float(np.mean(c))}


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
    ax1.plot(f, ratio, "o-", color="#1f77b4", lw=1.6, ms=6, label="实测  ω·Apos/Av")
    ax1.axhline(1.0, color="0.45", ls="--", lw=1.0, label="纯积分 = 1")
    ax1.set_xscale("log")
    ax1.set_ylabel("幅比  ω·Apos/Av")
    ax1.grid(True, which="both", ls=":", alpha=0.5)
    ax1.legend(loc="best", fontsize=9)
    ax1.set_title("PV 速度通道 0x60FF 正弦 → 0x6064 位置")

    ax2.plot(f, phi, "o-", color="#d62728", lw=1.6, ms=6, label="实测 φ")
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
                  label=f"纯摩擦方波基波 ≈ {I1_FRIC_PERMIL:.0f}‰ ({TAU_FRIC} N·m)")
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


def plot_wave(raw, out_png, cur_lim=700.0):
    j = np.asarray(raw["j"], dtype=float)
    t = j * DT
    pos = np.asarray(raw["pos"], dtype=float)
    cur = np.asarray(raw["cur"], dtype=float)
    f = raw["f"]
    av = raw["v_pk"]
    w = 2.0 * np.pi * f
    # 理想积分：θ(t) = A/(2πf) * (1 − cos(2πf t))，这里 A 是速度峰值 [counts/s]
    ideal = av / w * (1.0 - np.cos(w * t))

    fig, (ax1, ax2) = plt.subplots(2, 1, sharex=True, figsize=(8.0, 5.6))
    ax1.plot(t, pos, lw=0.8, color="#1f77b4", label="pos − pos_ref [counts]")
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


def main(argv=None):
    ap = argparse.ArgumentParser(description="扫频测试日志解析与画图")
    ap.add_argument("log", help="串口日志文本（UTF-8 或 GBK）")
    ap.add_argument("-o", "--outdir", default=None, help="输出目录（默认 <日志名>_out）")
    args = ap.parse_args(argv)

    log_path = Path(args.log)
    outdir = Path(args.outdir) if args.outdir else log_path.with_name(log_path.stem + "_out")
    outdir.mkdir(parents=True, exist_ok=True)

    text = read_text(log_path)
    rows, raws = parse_log(text)

    if not rows:
        print("没解析到 [SWEEP] 汇总行（是不是日志里没有跑完的扫频段？）")
        return 1

    # 原始波形复核
    for idx, raw in sorted(raws.items()):
        if len(raw["j"]) < 8:
            continue
        d = demod_raw(raw)
        raw.update(d)

    # summary.csv
    cols = ["f_hz", "v_pk", "A_pos", "ratio", "phi_deg", "pred_deg",
            "A_cur", "phi_I_deg", "I3_pct", "pos_dc", "cur_dc", "cur_pk",
            "A_pos_raw", "phi_raw", "A_cur_raw", "phi_I_raw"]
    with open(outdir / "summary.csv", "w", newline="", encoding="utf-8") as fp:
        w = csv.writer(fp)
        w.writerow(cols)
        for r in rows:
            raw = None
            for idx, rr in raws.items():
                if abs(rr["f"] - r["f_hz"]) < 1e-6:
                    raw = rr
                    break
            w.writerow([
                f"{r[k]:.4f}" if isinstance(r.get(k, None), float) else r.get(k, "")
                for k in cols if k not in ("A_pos_raw", "phi_raw", "A_cur_raw", "phi_I_raw")
            ] + [
                f"{raw[k]:.4f}" if (raw and k in raw) else ""
                for k in ("A_pos_raw", "phi_raw", "A_cur_raw", "phi_I_raw")
            ])

    plot_bode_pos(rows, outdir / "bode_pos.png")
    plot_bode_cur(rows, outdir / "bode_cur.png")
    for idx, raw in sorted(raws.items()):
        if len(raw["j"]) >= 8:
            plot_wave(raw, outdir / f"wave_f{idx}.png")

    print(f"频点汇总 {len(rows)} 个，原始波形块 {len(raws)} 个 -> {outdir}")
    for r in rows:
        ms = (-90.0 - r["phi_deg"]) / (360.0 * r["f_hz"]) * 1000.0
        print(f"  {r['f_hz']:5.1f} Hz  A_pos {r['A_pos']:9.1f}  ratio {r['ratio']:.3f}"
              f"  phi {r['phi_deg']:7.2f}  → 等效延迟 {ms:+6.2f} ms"
              f"  A_cur {r['A_cur']:6.1f}  phi_I {r['phi_I_deg']:6.1f}")
    if raws:
        for idx, raw in sorted(raws.items()):
            if "A_pos_raw" in raw:
                print(f"  [RAW idx={idx} f={raw['f']:g} Hz] "
                      f"A_pos {raw['A_pos_raw']:.1f} vs 表 {next((r['A_pos'] for r in rows if abs(r['f_hz']-raw['f'])<1e-6), float('nan')):.1f}"
                      f"   phi {raw['phi_raw']:.2f} vs 表 {next((r['phi_deg'] for r in rows if abs(r['f_hz']-raw['f'])<1e-6), float('nan')):.2f}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
