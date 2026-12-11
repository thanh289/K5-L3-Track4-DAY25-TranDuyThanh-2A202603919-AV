"""Generate figures from ``src/av/results/*.csv`` for the Day 25 AV report."""
from __future__ import annotations

import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
RES_DIR = HERE.parent / "results"


def read_csv(name: str) -> list[dict[str, str]]:
    with open(RES_DIR / name, newline="", encoding="utf-8") as f:
        return list(csv.DictReader(f))


def plot_delay_sweep() -> Path:
    rows = read_csv("delay_sweep.csv")
    speeds = [15.0, 23.0, 30.0]
    series = [
        ("pure_pursuit", False, "Pure Pursuit", "#1f77b4", "-"),
        ("stanley", False, "Stanley", "#d62728", "--"),
        ("mpc", False, "MPC (không bù trễ)", "#ff7f0e", "-."),
        ("mpc", True, "MPC (+ bù trễ)", "#2ca02c", "-"),
    ]

    fig, axes = plt.subplots(1, 3, figsize=(12.5, 4.2), sharey=True)
    for ax, v in zip(axes, speeds):
        for kind, is_comp, label, color, ls in series:
            sub = [
                r for r in rows
                if r["kind"] == kind
                and float(r["v_set"]) == v
                and ((r["comp_delay"] != "" and float(r["comp_delay"]) > 0) == is_comp)
            ]
            # For MPC+comp, connect from tau=0.0 point of MPC so curve starts at 0 s
            if kind == "mpc" and is_comp:
                base0 = [
                    r for r in rows
                    if r["kind"] == "mpc" and float(r["v_set"]) == v
                    and float(r["delay"]) == 0.0 and r["comp_delay"] == ""
                ]
                sub = base0 + sub
            sub.sort(key=lambda r: float(r["delay"]))
            xs = [float(r["delay"]) for r in sub]
            ys = [float(r["cte_rms"]) for r in sub]
            ok = [int(r["completed"]) == 1 for r in sub]

            ax.plot(xs, ys, linestyle=ls, color=color, linewidth=1.8, label=label)
            for x, y, passed in zip(xs, ys, ok):
                if passed:
                    ax.scatter([x], [y], color=color, marker="o", s=38, zorder=4)
                else:
                    ax.scatter([x], [y], color=color, marker="X", s=65, edgecolor="black", linewidth=0.6, zorder=5)

        ax.set_title(f"Tốc độ đặt v = {v:.0f} m/s", fontsize=11)
        ax.set_xlabel("Trễ actuator τ (s)")
        ax.set_xticks([0.0, 0.1, 0.2, 0.3])
        ax.grid(True, linestyle=":", alpha=0.6)

    axes[0].set_ylabel("Sai số bám đường CTE rms (m)")
    handles, labels = axes[0].get_legend_handles_labels()
    # Add marker legend entries
    ok_handle = plt.Line2D([0], [0], marker="o", color="gray", linestyle="None", markersize=6, label="Hoàn thành (goal)")
    fail_handle = plt.Line2D([0], [0], marker="X", color="gray", markeredgecolor="black", linestyle="None", markersize=7, label="Hỏng (off_road)")
    fig.legend(
        handles + [ok_handle, fail_handle],
        labels + ["Hoàn thành (goal)", "Hỏng (off_road)"],
        loc="lower center",
        ncol=6,
        frameon=True,
        fontsize=9,
        bbox_to_anchor=(0.5, -0.02),
    )
    fig.suptitle("TN A: CTE rms theo độ trễ actuator τ (đường trống, AI20K-AV-SIM)", fontsize=12, fontweight="bold")
    fig.tight_layout(rect=[0.0, 0.08, 1.0, 0.94])
    out = HERE / "delay_sweep_cte.png"
    fig.savefig(out, dpi=150, bbox_inches="tight")
    plt.close(fig)
    return out


def plot_eval_safety() -> Path:
    rows = read_csv("eval.csv")
    delays = [0.0, 0.1, 0.2, 0.3]

    def agg(safety_flag: int, col: str):
        meds, comp = [], []
        for d in delays:
            sub = [r for r in rows if int(r["safety"]) == safety_flag and float(r["delay"]) == d]
            meds.append(float(np.median([float(r[col]) for r in sub])))
            comp.append(sum(int(r["completed"]) for r in sub))
        return meds, comp

    cte_no, ok_no = agg(0, "cte_rms")
    cte_sf, ok_sf = agg(1, "cte_rms")
    jrk_no, _ = agg(0, "jerk_max_settled")
    jrk_sf, _ = agg(1, "jerk_max_settled")

    x = np.arange(len(delays))
    w = 0.35

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.2, 4.4))

    b1 = ax1.bar(x - w / 2, cte_no, width=w, color="#d62728", alpha=0.85, label="Controller (không filter)")
    b2 = ax1.bar(x + w / 2, cte_sf, width=w, color="#2ca02c", alpha=0.85, label="Controller + Safety filter")
    ax1.axhline(0.30, color="black", linestyle="--", linewidth=1.1, label="Ngưỡng CTE rms = 0,30 m")
    for bar, n_ok in zip(b1, ok_no):
        ax1.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 0.012, f"{n_ok}/4",
                 ha="center", va="bottom", fontsize=8.5, fontweight="bold", color="#8c1515")
    for bar, n_ok in zip(b2, ok_sf):
        ax1.text(bar.get_x() + bar.get_width() / 2, bar.get_height() + 0.012, f"{n_ok}/4",
                 ha="center", va="bottom", fontsize=8.5, fontweight="bold", color="#1b6e1b")
    ax1.set_xticks(x)
    ax1.set_xticklabels([f"{d:.1f} s" for d in delays])
    ax1.set_xlabel("Trễ actuator τ (s)")
    ax1.set_ylabel("Trung vị CTE rms (m)")
    ax1.set_ylim(0, 0.46)
    ax1.set_title("Sai số bám đường & tỉ lệ hoàn thành (4 seed eval)")
    ax1.grid(True, axis="y", linestyle=":", alpha=0.6)
    ax1.legend(fontsize=8.5, loc="upper left")

    b3 = ax2.bar(x - w / 2, jrk_no, width=w, color="#d62728", alpha=0.85, label="Controller (không filter)")
    b4 = ax2.bar(x + w / 2, jrk_sf, width=w, color="#2ca02c", alpha=0.85, label="Controller + Safety filter")
    ax2.axhline(8.0, color="black", linestyle="--", linewidth=1.1, label="Ngưỡng jerk = 8 m/s³")
    ax2.set_yscale("log")
    for bar in list(b3) + list(b4):
        h = bar.get_height()
        ax2.text(bar.get_x() + bar.get_width() / 2, h * 1.12, f"{h:.1f}",
                 ha="center", va="bottom", fontsize=8)
    ax2.set_xticks(x)
    ax2.set_xticklabels([f"{d:.1f} s" for d in delays])
    ax2.set_xlabel("Trễ actuator τ (s)")
    ax2.set_ylabel("Trung vị jerk_max_settled (m/s³, thang log)")
    ax2.set_ylim(1, 550)
    ax2.set_title("Độ êm (jerk_max_settled) có và không có Safety filter")
    ax2.grid(True, axis="y", linestyle=":", alpha=0.6)
    ax2.legend(fontsize=8.5, loc="upper left")

    fig.suptitle("TN B: Controller (k_lat=2.5, k_soft=1.0) trên 4 seed eval có xe khác", fontsize=12, fontweight="bold")
    fig.tight_layout(rect=[0.0, 0.0, 1.0, 0.94])
    out = HERE / "eval_safety_comparison.png"
    fig.savefig(out, dpi=150, bbox_inches="tight")
    plt.close(fig)
    return out


if __name__ == "__main__":
    p1 = plot_delay_sweep()
    p2 = plot_eval_safety()
    for p in (p1, p2):
        print(f"Saved {p.name}: {p.stat().st_size / 1024:.1f} KB")
