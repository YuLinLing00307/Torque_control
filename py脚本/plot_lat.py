# -*- coding: utf-8 -*-
"""
延迟测试画图：解析串口日志里的 LATCSV 行，画 命令速度 vs 位置差分速度。

用法：
    python plot_lat.py 串口日志.txt
    python plot_lat.py 串口日志.txt -o out.png

固件在延迟测试跑完后会打印：
    LATCSV,d,cmd,fdb,cur
    LATCSV,0,-15000,234356,-35
    ...
d 是注入后的毫秒数，cmd 是 0x60FF 指令，fdb 是 0x6064 位置，cur 是 0x6078。
位置每 2 ms 才变一次（TPDO 一帧），连续相同的行是采样保持，画图前先去掉。
"""

import re
import sys
import argparse
from pathlib import Path

import numpy as np
import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

plt.rcParams["axes.unicode_minus"] = False

COUNTS_PER_REV = 524288.0
DEG_PER_COUNT = 360.0 / COUNTS_PER_REV


def read_rows(path):
    raw = Path(path).read_bytes()
    try:
        text = raw.decode("utf-8")
    except UnicodeDecodeError:
        text = raw.decode("gbk", errors="ignore")
    rows = []
    for ln in text.splitlines():
        m = re.match(r"\s*LATCSV,(\d+),(-?\d+),(-?\d+),(-?\d+)\s*$", ln)
        if m:
            rows.append(tuple(int(x) for x in m.groups()))
    if len(rows) < 5:
        raise SystemExit("没找到 LATCSV 行（需要先烧录带 CSV 输出的固件并抓串口日志）")
    rows.sort(key=lambda r: r[0])
    return np.array(rows, dtype=float)


def compute(rows):
    d = rows[:, 0]             # ms
    cmd = rows[:, 1]           # counts/s
    pos = rows[:, 2]           # counts
    cur = rows[:, 3]           # permil

    # TPDO 每 2 ms 来一帧，行里连续重复的是采样保持。先找新帧落在哪一拍
    # （奇/偶），再按这个相位每 2 ms 取一行，保证相邻样本永远差 2 ms。
    chg = {0: 0, 1: 0}
    for i in range(1, len(rows)):
        if (pos[i] != pos[i - 1]) or (cur[i] != cur[i - 1]):
            chg[int(d[i]) & 1] += 1
    parity = 1 if chg[1] >= chg[0] else 0
    idx = [i for i in range(len(rows)) if (int(d[i]) & 1) == parity]
    if len(idx) < 3:                      # 没动过的极端情况，退回逐行
        idx = list(range(len(rows)))
    t = d[np.array(idx)]
    p = pos[np.array(idx)]

    # 区间速度：t_i 处的速度是 (t_{i-1}, t_i] 这段的平均
    dt = np.diff(t) / 1000.0
    v_raw = np.diff(p) / np.maximum(dt, 1e-6)
    v_t = t[1:]
    v_deg = v_raw * DEG_PER_COUNT

    # 阶跃幅值与方向：取 cmd 绝对值最大的那一拍
    kpk = int(np.argmax(np.abs(cmd)))
    vss = float(cmd[kpk])
    step_on = float(d[kpk])
    step_off = None
    for i in range(kpk, len(cmd)):
        if cmd[i] == 0.0:
            step_off = float(d[i])
            break

    # 阈值穿越（10% / 50% / 90%），带符号
    sgn = 1.0 if vss >= 0 else -1.0
    av = v_raw * sgn / abs(vss)      # 归一化到 0..1
    t10 = t50 = t90 = float("nan")
    onset_est = float("nan")
    if len(av) > 0:
        for frac, name in ((0.10, 10), (0.50, 50), (0.90, 90)):
            hit = np.where(av >= frac)[0]
            if len(hit) == 0:
                continue
            i = int(hit[0])
            if i == 0:
                tc = float(v_t[0])
            else:
                a0, a1 = av[i - 1], av[i]
                den = a1 - a0
                tc = float(v_t[i]) if abs(den) < 1e-9 else float(
                    v_t[i - 1] + (frac - a0) / den * (v_t[i] - v_t[i - 1]))
            if name == 10:
                t10 = tc
                dt_seg = float(v_t[i] - (v_t[i - 1] if i > 0 else 0.0))
                if i > 0 and a1 < 0.99:
                    # 首帧只走了一部分：假设这段内线性加速，
                    # 反推起步时刻落在这一帧内的位置
                    onset_est = float(v_t[i] - dt_seg * a1)
                elif i > 0:
                    # 首帧就是满速，说明起步不晚于这段的起点
                    onset_est = float(v_t[i] - dt_seg)
                else:
                    onset_est = float(v_t[i])
            elif name == 50:
                t50 = tc
            else:
                t90 = tc
    return {
        "d": d, "cmd": cmd, "cur": cur,
        "t": t, "pos": p, "v_t": v_t, "v_raw": v_raw, "v_deg": v_deg,
        "vss": vss, "step_on": step_on, "step_off": step_off,
        "t10": t10, "t50": t50, "t90": t90, "onset_est": onset_est,
    }


def plot(r, out_path):
    cmd_deg = r["cmd"] * DEG_PER_COUNT
    v_deg = r["v_deg"]
    t = r["v_t"]
    d = r["d"]

    fig, axes = plt.subplots(3, 1, figsize=(9.5, 8.5),
                             gridspec_kw={"height_ratios": [1.15, 1.15, 0.8]})
    ax1, ax2, ax3 = axes

    # (a) 全窗口
    ax1.step(d, cmd_deg, where="post", color="k", ls="--", lw=1.2, label="cmd 0x60FF")
    ax1.plot(t, v_deg, color="#1f77b4", lw=1.2, label="v from d(pos)/dt")
    ax1.axhline(0, color="0.8", lw=0.8)
    ax1.set_xlim(0, max(d.max(), 1))
    ax1.set_ylabel("velocity [deg/s]")
    ax1.set_title("(a) step response: command vs measured velocity (position difference)")
    ax1.grid(alpha=0.3)
    ax1.legend(loc="lower right", fontsize=8)

    # (b) 上升沿放大
    xmax = 25.0
    if np.isfinite(r["t90"]):
        xmax = min(max(25.0, r["t90"] + 8.0), max(d.max(), 1))
    ax2.step(d, cmd_deg, where="post", color="k", ls="--", lw=1.2, label="cmd 0x60FF")
    ax2.plot(t, v_deg, color="#1f77b4", marker="o", ms=3, lw=1.0, label="measured")
    ax2.set_xlim(-1.0, xmax)
    ax2.set_xlabel("time after step [ms]")
    ax2.set_ylabel("velocity [deg/s]")
    ax2.set_title("(b) zoom of rising edge")
    ax2.grid(alpha=0.3)
    ax2.legend(loc="lower right", fontsize=8)
    if np.isfinite(r["t50"]):
        ax2.axvline(r["t50"], color="#d62728", ls=":", lw=1.0)
        ax2.annotate("50%% at %.1f ms" % r["t50"],
                     xy=(r["t50"], 0.5 * r["vss"] * DEG_PER_COUNT),
                     xytext=(r["t50"] + 1.0, 0.35 * r["vss"] * DEG_PER_COUNT),
                     color="#d62728", fontsize=8)
    if np.isfinite(r["onset_est"]):
        ax2.axvline(r["onset_est"], color="#2ca02c", ls=":", lw=1.0)
        ax2.annotate("onset ~ %.1f ms" % r["onset_est"],
                     xy=(r["onset_est"], 0.02 * r["vss"] * DEG_PER_COUNT),
                     xytext=(max(0.2, r["onset_est"] + 1.0),
                             0.12 * r["vss"] * DEG_PER_COUNT),
                     color="#2ca02c", fontsize=8)
    ax2.axvline(0.0, color="0.4", lw=0.8)

    # (c) 电流回读，对照用
    ax3.step(d, r["cur"], where="post", color="#ff7f0e", lw=1.0)
    ax3.set_xlim(0, max(d.max(), 1))
    ax3.set_xlabel("time after step [ms]")
    ax3.set_ylabel("0x6078 [permil]")
    ax3.set_title("(c) 0x6078 torque actual (reference only, noisy)")
    ax3.grid(alpha=0.3)

    fig.tight_layout()
    fig.savefig(out_path, dpi=160)
    plt.close(fig)
    print("saved:", out_path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("log", help="串口日志 txt")
    ap.add_argument("-o", "--out", default=None)
    args = ap.parse_args()
    rows = read_rows(args.log)
    r = compute(rows)
    out = args.out
    if out is None:
        out = str(Path(args.log).with_name(Path(args.log).stem + "_lat.png"))
    plot(r, out)

    print("step  = %+.1f counts/s (%+.2f deg/s)" %
          (r["vss"], r["vss"] * DEG_PER_COUNT))
    print("v(frames) n=%d" % len(r["v_t"]))
    print("t10=%.1f ms  t50=%.1f ms  t90=%.1f ms  onset~%.1f ms" %
          (r["t10"], r["t50"], r["t90"], r["onset_est"]))
    print("说明：位置每 2 ms 更新一帧，单帧分辨率 2 ms，t10/t50 含这一帧的保持；"
          "onset 用首帧部分速度反推到帧内位置。")


if __name__ == "__main__":
    main()
