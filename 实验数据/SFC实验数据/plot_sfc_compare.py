# -*- coding: utf-8 -*-
"""
SFC 复现分支：两轮手推日志对比（SFC n=3  vs  L-AC 线性 n=1）。

用法：
    python plot_sfc_compare.py 日志1.log [日志2.log ...] [-o 输出目录]

日志是固件 APP_SFC 运行 1 Hz 摘要 + 停机 2000 行(4 ms/行) 波形回放。
算法（n / m / mu / g / 死区 / 零速吸住）从日志启动头里读，不在脚本里写死。

输出：
    compare_vf.png      同一张图上两轮的 v–f 散点 + 各自稳态理论曲线
    verify_model.png    每轮：实测速度 vs 用记录的 f 重放模型得到的速度
    （终端打印：量程统计、v–f 分箱对照表、模型复现误差）
"""
import argparse
import math
import re
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["font.sans-serif"] = ["Microsoft YaHei", "SimHei", "DejaVu Sans"]
plt.rcParams["axes.unicode_minus"] = False

R_CNT = 83443.0     # rad/s -> counts/s（与 app_sfc.h SFC_RAD_TO_CNT 一致）
VEL_MAX = 125000.0  # PVFC_VEL_MAX

RE_HEAD = re.compile(
    r"\[ADM\]\s+(SFC|L-AC\(线性\))\s+n=([\d.]+)\s+m=([\d.]+)\s+mu=([\d.]+)\s+g=([\d.]+)")
RE_DZ = re.compile(r"\[ADM\]\s+输入死区\s+([\d.]+)\s+N\.m\s+\+\s+零速吸住\s+([\d.]+)\s+rad/s")


def parse_log(path):
    """返回 dict(算法参数, 回放行, 1 Hz 摘要行)"""
    p = dict(path=str(path), kind="?", n=3.0, m=1.0, mu=4141.0, g=4.015,
             dz=0.03, vz=0.02, rows=[], sums=[])
    for line in open(path, encoding="utf-8", errors="replace"):
        m = RE_HEAD.search(line)
        if m:
            p["kind"] = m.group(1)
            p["n"], p["m"], p["mu"], p["g"] = (float(x) for x in m.groups()[1:])
            continue
        m = RE_DZ.search(line)
        if m:
            p["dz"], p["vz"] = float(m.group(1)), float(m.group(2))
            continue
        if not line.startswith("[SFC]"):
            continue
        body = line[5:].strip()
        toks = body.split()
        if "deg" in body:      # 1 Hz 摘要（只用来核对，不参与拟合）
            try:
                p["sums"].append(dict(t=float(toks[0].rstrip("s")),
                                      raw=float(toks[2]), f=float(toks[6]),
                                      vel=int(toks[8]), pos=int(toks[10])))
            except (IndexError, ValueError):
                pass
            continue
        if len(toks) == 6 and toks[0].isdigit():   # 回放：t_ms raw f vel pos I
            p["rows"].append((int(toks[0]), float(toks[1]), float(toks[2]),
                              int(toks[3]), int(toks[4]), int(toks[5])))
    return p


def f_eff(f, dz):
    if f > dz:
        return f - dz
    if f < -dz:
        return f + dz
    return 0.0


def v_static(f, p):
    """稳态映射：v = g * sign(fe) * |fe/mu|^(1/n) * 83443，再限 ±VEL_MAX"""
    fe = f_eff(f, p["dz"])
    if fe == 0.0:
        return 0.0
    v = p["g"] * math.copysign(abs(fe / p["mu"]) ** (1.0 / p["n"]), fe) * R_CNT
    return max(-VEL_MAX, min(VEL_MAX, v))


def sim_model(rows, p, dt=0.004):
    """按记录的 f（4 ms 一行）重放式(20)，含死区/零速吸住/限速，返回 vel_cmd"""
    out = []
    v = 0.0
    for _, _, f, _, _, _ in rows:
        fe = f_eff(f, p["dz"])
        dead = (fe == 0.0)
        damp = p["mu"] * (abs(v) ** (p["n"] - 1.0)) * v
        v += (fe - damp) / p["m"] * dt
        if not (-1e3 < v < 1e3):
            v = 0.0
        if dead and abs(v) < p["vz"]:
            v = 0.0
        vc = p["g"] * v * R_CNT
        out.append(max(-VEL_MAX, min(VEL_MAX, vc)))
    return np.array(out)


def stats(p):
    rows = p["rows"]
    a_f = np.array([abs(r[2]) for r in rows])
    a_v = np.array([abs(r[3]) for r in rows])
    a_i = np.array([abs(r[5]) for r in rows])
    a_p = np.array([r[4] for r in rows])
    sv = sim_model(rows, p)
    meas = np.array([r[3] for r in rows], dtype=float)
    err = meas - sv
    s = dict(
        n=len(rows), dur=(rows[-1][0] - rows[0][0]) / 1000.0,
        f_mean=a_f.mean(), f_p90=np.percentile(a_f, 90), f_max=a_f.max(),
        v_max=a_v.max(), v_clip=int((a_v >= VEL_MAX - 100).sum()),
        i_med=np.median(a_i), i_max=a_i.max(),
        i_gt800=int((a_i > 800).sum()),
        pos_min=a_p.min(), pos_max=a_p.max(),
        hit_limit=int((np.abs(a_p) >= 65400).sum()),
        r=np.corrcoef(meas, sv)[0, 1] if meas.std() > 0 else 0.0,
        rms=float(np.sqrt((err ** 2).mean())),
        rel_med=float(np.median(np.abs(err[np.abs(sv) > 2000]) /
                                np.abs(sv[np.abs(sv) > 2000]))),
    )
    return s, sv


def bin_table(runs, edges):
    """按 |f| 分箱：各自实测 |v| 中位数、实测/理论比"""
    lines = []
    hdr = "|f| 区间 [N·m] | " + " | ".join(
        f"{r['name']}: n / 中位|v| / 实测÷理论" for r in runs)
    lines.append(hdr)
    lines.append("---" * (1 + len(runs)))
    for lo, hi in edges:
        cells = []
        for r in runs:
            p = r["p"]
            sel = [(abs(x[2]), abs(x[3])) for x in p["rows"]
                   if lo <= abs(x[2]) < hi and abs(x[3]) < VEL_MAX - 100 and abs(x[3]) > 500]
            if sel:
                vs = sorted(v for _, v in sel)
                rat = sorted(v / max(1.0, abs(v_static(f, p))) for f, v in sel)
                cells.append(f"{len(sel)} / {vs[len(vs)//2]:.0f} / {rat[len(rat)//2]:.2f}")
            else:
                cells.append("0 / - / -")
        lines.append(f"[{lo:.1f}, {hi:.1f}) | " + " | ".join(cells))
    return lines


def make_figs(runs, outdir):
    colors = {"SFC": "#1f5fa8", "L-AC(线性)": "#c0392b"}
    # ---- 图 1：v–f 散点 + 理论曲线 ----
    fig, ax = plt.subplots(figsize=(8.2, 5.4))
    for r in runs:
        p = r["p"]
        c = colors.get(p["kind"], "#444444")
        rows = p["rows"]
        f = np.array([x[2] for x in rows])
        v = np.array([x[3] for x in rows])
        ax.scatter(f, v, s=5, alpha=0.25, color=c, linewidths=0, label=f"{r['name']} 实测（{p['kind']}）")
        ff = np.linspace(-14, 14, 1401)
        vv = np.array([v_static(x, p) for x in ff])
        ax.plot(ff, vv, color=c, lw=2.0, label=f"{r['name']} 稳态理论")
    ax.axhline(VEL_MAX, color="gray", ls="--", lw=1)
    ax.axhline(-VEL_MAX, color="gray", ls="--", lw=1)
    ax.axhline(0, color="k", lw=0.6)
    ax.axvline(0, color="k", lw=0.6)
    ax.set_xlabel("外力矩 f [N·m]（已扣重力，死区前）")
    ax.set_ylabel("速度指令 vel [counts/s]")
    ax.set_title("SFC vs L-AC 线性：同一力下的速度（散点=4 ms 实测，线=稳态映射）")
    ax.grid(alpha=0.3)
    ax.legend(fontsize=8, loc="upper left")
    fig.tight_layout()
    fig.savefig(outdir / "compare_vf.png", dpi=150)
    plt.close(fig)

    # ---- 图 2：实测 vs 模型重放 ----
    fig, axes = plt.subplots(len(runs), 1, figsize=(9.5, 3.4 * len(runs)), sharex=False)
    if len(runs) == 1:
        axes = [axes]
    for ax, r in zip(axes, runs):
        p = r["p"]
        rows = p["rows"]
        t = np.array([x[0] for x in rows]) / 1000.0
        f = np.array([x[2] for x in rows])
        v = np.array([x[3] for x in rows])
        sv = r["sv"]
        ax.plot(t, v, color="#1f5fa8", lw=0.9, label="实测 vel")
        ax.plot(t, sv, color="#d35400", lw=0.9, ls="--", label="模型重放 vel")
        ax.set_ylabel("vel [counts/s]")
        ax.set_title(f"{r['name']}：{p['kind']} n={p['n']:g} μ={p['mu']:g} g={p['g']:g}  "
                     f"r={r['st']['r']:.4f} rms={r['st']['rms']:.0f} c/s", fontsize=10)
        ax.grid(alpha=0.3)
        ax2 = ax.twinx()
        ax2.plot(t, f, color="#7f8c8d", lw=0.7, alpha=0.7, label="f [N·m]")
        ax2.set_ylabel("f [N·m]", color="#7f8c8d")
        h1, l1 = ax.get_legend_handles_labels()
        h2, l2 = ax2.get_legend_handles_labels()
        ax.legend(h1 + h2, l1 + l2, fontsize=8, loc="upper left")
    axes[-1].set_xlabel("回放时间 t [s]（4 ms/行，窗口=最后 8 s）")
    fig.tight_layout()
    fig.savefig(outdir / "verify_model.png", dpi=150)
    plt.close(fig)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("logs", nargs="+")
    ap.add_argument("-o", "--outdir", default=str(Path(__file__).resolve().parent))
    args = ap.parse_args()
    outdir = Path(args.outdir)
    outdir.mkdir(parents=True, exist_ok=True)

    runs = []
    for lp in args.logs:
        p = parse_log(lp)
        if not p["rows"]:
            print(f"跳过 {lp}：没有 [SFC] 回放行")
            continue
        st, sv = stats(p)
        name = Path(lp).stem.replace("2026-12-31_", "")
        runs.append(dict(name=name, p=p, st=st, sv=sv))
    if not runs:
        return

    print("== 两轮量程统计（回放窗口）==")
    print("run | 算法 | 时长 | mean|f| | p90|f| | max|f| | max|vel| | 贴 125000 行 | 中位|I| | max|I| | |I|>800 | pos范围 | 贴±45°行")
    for r in runs:
        s, p = r["st"], r["p"]
        print(f"{r['name']} | {p['kind']} n={p['n']:g} | {s['dur']:.1f}s | {s['f_mean']:.2f} | {s['f_p90']:.2f} | "
              f"{s['f_max']:.2f} | {s['v_max']:.0f} | {s['v_clip']} | {s['i_med']:.0f} | {s['i_max']} | "
              f"{s['i_gt800']} | {s['pos_min']/1456.36:+.1f}~{s['pos_max']/1456.36:+.1f} deg | {s['hit_limit']}")

    print("\n== 模型复现（实测 vel vs 用记录 f 重放）==")
    for r in runs:
        s = r["st"]
        print(f"{r['name']}: r={s['r']:.5f}  rms={s['rms']:.0f} counts/s  "
              f"（|v|>2000 行相对误差中位 {s['rel_med']*100:.2f}%）")

    print("\n== 同一力下的速度：分箱实测 + 模型稳态理论 ==")
    edges = [(0.5, 1), (1, 2), (2, 3), (3, 4), (4, 6), (6, 8), (8, 10), (10, 14)]
    for l in bin_table(runs, edges):
        print(l)
    print("\n稳态理论对照（同 f，单位 counts/s）：")
    print("f [N·m] | " + " | ".join(r["name"] for r in runs))
    for f in (0.5, 1, 1.5, 2, 3, 4, 6, 8, 10, 12):
        print(f"{f:4.1f} | " + " | ".join(f"{v_static(f, r['p']):8.0f}" for r in runs))

    make_figs(runs, outdir)
    print(f"\n图已写到 {outdir}/compare_vf.png、verify_model.png")


if __name__ == "__main__":
    main()
