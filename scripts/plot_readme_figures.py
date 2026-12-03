#!/usr/bin/env python3
"""Generate publication-grade matplotlib figures for SafeAge-ROS2 READMEs directly from results/."""
from __future__ import annotations

import csv
import json
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
RESULTS = ROOT / "results"
ASSETS = ROOT / "assets"

C_SLATE = "#64748b"
C_BLUE = "#0284c7"
C_AMBER = "#d97706"
C_GREEN = "#16a34a"
C_TEAL = "#0f766e"
C_RED = "#dc2626"
C_DARK = "#0f172a"
C_GRID = "#e2e8f0"
C_BG = "#ffffff"


def setup_style() -> None:
    plt.rcParams.update({
        "font.family": "sans-serif",
        "font.sans-serif": ["DejaVu Sans", "Arial", "Helvetica"],
        "axes.facecolor": C_BG,
        "figure.facecolor": C_BG,
        "axes.edgecolor": "#cbd5e1",
        "axes.linewidth": 0.9,
        "axes.grid": True,
        "grid.color": C_GRID,
        "grid.linewidth": 0.7,
        "grid.linestyle": "--",
        "axes.axisbelow": True,
        "axes.titlesize": 12.2,
        "axes.titleweight": "bold",
        "axes.labelsize": 10.2,
        "axes.labelcolor": C_DARK,
        "xtick.color": "#334155",
        "ytick.color": "#334155",
        "xtick.labelsize": 9.5,
        "ytick.labelsize": 9.5,
        "legend.frameon": True,
        "legend.facecolor": "#f8fafc",
        "legend.edgecolor": "#e2e8f0",
        "legend.fontsize": 8.6,
    })


def style_ax(ax: plt.Axes, grid_axis: str = "x") -> None:
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    ax.grid(False)
    ax.grid(True, axis=grid_axis, color=C_GRID, linestyle="--", linewidth=0.75)


def load_summary() -> dict[tuple[str, str, str], dict[str, str]]:
    out = {}
    with (RESULTS / "final/summary.csv").open() as f:
        for row in csv.DictReader(f):
            out[(row["scene"], row["regime"], row["policy"])] = row
    return out


def plot_safety_and_throughput() -> None:
    s = load_summary()
    policies = [
        ("Static-WorstCase-CBF", "Static Worst-Case\nCBF", C_SLATE),
        ("B-NoReservation", "No Exit Reservation\n(ablation)", C_AMBER),
        ("Vanilla-CBF+FIFO", "Vanilla CBF\n+ FIFO", "#94a3b8"),
        ("Vanilla-CBF+EDF", "Vanilla CBF\n+ EDF", C_BLUE),
        ("B-Full", "SafeAge-ROS2\n(full reservations)", C_GREEN),
    ]

    labels = [p[1] for p in policies]
    colors = [p[2] for p in policies]
    y = np.arange(len(policies))

    cross_safe = [float(s[("crossing", "ALL", p[0])]["safe_completed"]) * 100.0 for p in policies]
    cross_cnt = [round(float(s[("crossing", "ALL", p[0])]["safe_completed"]) * 80) for p in policies]

    all_safe = [float(s[("ALL", "ALL", p[0])]["safe_completed"]) * 100.0 for p in policies]
    all_cnt = [round(float(s[("ALL", "ALL", p[0])]["safe_completed"]) * 240) for p in policies]
    all_thr = [float(s[("ALL", "ALL", p[0])]["throughput_agents_min"]) for p in policies]

    fig, (ax1, ax2) = plt.subplots(
        1, 2, figsize=(12.4, 5.0), gridspec_kw={"width_ratios": [1.05, 1.1], "wspace": 0.16}
    )
    fig.patch.set_facecolor(C_BG)

    # Panel A: Crossing ablation
    b1 = ax1.barh(y, cross_safe, height=0.56, color=colors, alpha=0.92)
    for bar, pct, cnt, (key, _, _) in zip(b1, cross_safe, cross_cnt, policies):
        bold = key == "B-Full"
        col = C_GREEN if bold else C_DARK
        ax1.text(
            pct + 1.8, bar.get_y() + bar.get_height() / 2,
            f"{cnt}/80 ({pct:.1f}%)", va="center", ha="left",
            fontsize=9.1, fontweight="bold" if bold else "normal", color=col
        )

    ax1.annotate(
        "48/80 deadlocks eliminated\n(32/80 → 80/80 safe)",
        xy=(cross_safe[4], y[4] - 0.28),
        xytext=(92, y[0] + 0.35),
        ha="center",
        fontsize=8.6,
        fontweight="bold",
        color=C_GREEN,
        bbox=dict(boxstyle="round,pad=0.32", facecolor="#f0fdf4", edgecolor="#86efac", lw=1.0),
        arrowprops=dict(arrowstyle="->", color=C_GREEN, lw=1.35, connectionstyle="arc3,rad=0.14"),
    )

    ax1.set_yticks(y)
    ax1.set_yticklabels(labels)
    ax1.set_xlim(0, 132)
    ax1.set_xlabel("Safe fleet completions without deadlock (%)")
    ax1.set_title("A. Shared Crossings (80 Matched Missions)", pad=12, loc="left")
    style_ax(ax1, grid_axis="x")

    # Panel B: All 240 held-out fleets + throughput annotation
    b2 = ax2.barh(y, all_safe, height=0.56, color=colors, alpha=0.92)
    for bar, pct, cnt, thr, (key, _, _) in zip(b2, all_safe, all_cnt, all_thr, policies):
        bold = key == "B-Full"
        col = C_GREEN if bold else C_DARK
        ax2.text(
            pct + 1.8, bar.get_y() + bar.get_height() / 2,
            f"{cnt}/240 ({pct:.1f}%) · {thr:.1f} ag/min", va="center", ha="left",
            fontsize=9.0, fontweight="bold" if bold else "normal", color=col
        )

    ax2.set_yticks(y)
    ax2.set_yticklabels(["" for _ in labels])
    ax2.set_xlim(0, 156)
    ax2.set_xlabel("Safe fleet completions (%) and mean throughput")
    ax2.set_title("B. All 240 Held-Out Missions (3 Maps × 4 Radios)", pad=12, loc="left")
    style_ax(ax2, grid_axis="x")

    fig.suptitle(
        "Wireless Multi-Robot Safety Control: Eliminating Crossing Deadlocks Without Losing Throughput",
        fontsize=13.2, fontweight="bold", color=C_DARK, y=0.99
    )
    plt.subplots_adjust(top=0.83, bottom=0.14, left=0.16, right=0.98)
    fig.savefig(ASSETS / "fig_safety_and_throughput.png", dpi=260, bbox_inches="tight")
    plt.close(fig)


def plot_scene_radio_matrix() -> None:
    s = load_summary()
    scenes = ["crossing", "corridor", "bottleneck"]
    scene_labels = ["Crossing", "Corridor", "Bottleneck"]
    regimes = ["light", "bursty", "outage", "shifted-multipath"]
    regime_labels = ["Light\nLoss", "Bursty\nDrops", "Radio\nOutage", "Shifted\nMultipath"]

    mat_full = np.zeros((3, 4))
    mat_nores = np.zeros((3, 4))
    for i, sc in enumerate(scenes):
        for j, rg in enumerate(regimes):
            mat_full[i, j] = float(s[(sc, rg, "B-Full")]["safe_completed"]) * 100.0
            mat_nores[i, j] = float(s[(sc, rg, "B-NoReservation")]["safe_completed"]) * 100.0

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(11.8, 4.4), gridspec_kw={"wspace": 0.22})
    fig.patch.set_facecolor(C_BG)

    for ax, mat, title in (
        (ax1, mat_full, "A. SafeAge-ROS2 (With Exit Reservations)"),
        (ax2, mat_nores, "B. Ablation (Without Exit Reservations)"),
    ):
        im = ax.imshow(mat, cmap="YlGn", vmin=20, vmax=100, aspect="auto")
        ax.set_xticks(np.arange(len(regimes)))
        ax.set_xticklabels(regime_labels)
        ax.set_yticks(np.arange(len(scenes)))
        ax.set_yticklabels(scene_labels)
        ax.set_title(title, pad=10, loc="left")
        ax.grid(False)
        for spine in ax.spines.values():
            spine.set_visible(False)

        for i in range(len(scenes)):
            for j in range(len(regimes)):
                val = mat[i, j]
                cnt = round(val / 100.0 * 20)
                txt_col = "#ffffff" if val >= 78 else C_DARK
                ax.text(
                    j, i, f"{val:.0f}%\n({cnt}/20)",
                    ha="center", va="center", fontsize=9.8, fontweight="bold", color=txt_col
                )

    cbar = fig.colorbar(im, ax=[ax1, ax2], fraction=0.024, pad=0.03)
    cbar.set_label("Safe fleet completion (%)", fontsize=9.8)

    fig.suptitle(
        "Safe Completion Across All 12 Map × Wireless Regimes (20 Paired Seeds per Cell)",
        fontsize=13.0, fontweight="bold", color=C_DARK, y=0.99
    )
    plt.subplots_adjust(top=0.80, bottom=0.14, left=0.09, right=0.88)
    fig.savefig(ASSETS / "fig_scene_radio_matrix.png", dpi=260, bbox_inches="tight")
    plt.close(fig)


def plot_realtime_latency() -> None:
    val = json.loads((RESULTS / "final/native/validation.json").read_text())
    tr = json.loads((RESULTS / "actuation/transport.json").read_text())

    # Panel A: Native C++17 kernel latency (us)
    profs = {(p["n"], p["profile"]): p for p in val["profiles"]}
    k_labels = ["4 Robots\n(Idle)", "4 Robots\n(Loaded)", "64 Robots\n(Idle)", "64 Robots\n(Loaded)"]
    k_keys = [
        (4, "ambient"),
        (4, "competing_two_busy_processes"),
        (64, "ambient"),
        (64, "competing_two_busy_processes"),
    ]
    p50_us = [profs[k]["p50_ns"] / 1000.0 for k in k_keys]
    p99_us = [profs[k]["p99_ns"] / 1000.0 for k in k_keys]

    # Panel B: End-to-end closed-loop dispatch latency (ms) vs 40 ms control period
    apps = {(a["scene"], a["profile"]): a for a in val["application_profiles"]}
    c_labels = ["Crossing\nMap", "Corridor\nMap", "Bottleneck\nMap"]
    c_scenes = ["crossing", "corridor", "bottleneck"]
    idle_ms = [apps[(sc, "ambient")]["p99_ns"] / 1e6 for sc in c_scenes]
    load_ms = [apps[(sc, "competing_two_busy_processes")]["p99_ns"] / 1e6 for sc in c_scenes]

    fig, (ax1, ax2) = plt.subplots(
        1, 2, figsize=(12.2, 5.0), gridspec_kw={"wspace": 0.24}
    )
    fig.patch.set_facecolor(C_BG)

    x = np.arange(4)
    w = 0.34
    b1 = ax1.bar(x - w / 2, p50_us, w, label="Median (P50)", color=C_TEAL)
    b2 = ax1.bar(x + w / 2, p99_us, w, label="Tail (P99)", color=C_BLUE)
    for bars, col, bold in ((b1, C_TEAL, False), (b2, C_BLUE, True)):
        for bar in bars:
            v = bar.get_height()
            ax1.text(
                bar.get_x() + bar.get_width() / 2, v + 2.2,
                f"{v:.1f} µs", ha="center", va="bottom",
                fontsize=8.3, fontweight="bold" if bold else "normal", color=col
            )

    ax1.set_ylim(0, 125)
    ax1.set_xticks(x)
    ax1.set_xticklabels(k_labels)
    ax1.set_ylabel("Execution time (µs · 0 B heap)")
    ax1.set_title("A. Zero-Alloc C++17 Kernel (1,000 µs Budget)", pad=36, loc="left")
    style_ax(ax1, grid_axis="y")
    ax1.legend(loc="lower left", bbox_to_anchor=(0.0, 1.01), ncol=2, fontsize=8.4)
    ax1.annotate(
        "10.5 KiB code · 0/8,000 misses",
        xy=(3 + w / 2, p99_us[3] + 10),
        xytext=(1.55, 102),
        ha="center",
        fontsize=8.6,
        fontweight="bold",
        color=C_BLUE,
        bbox=dict(boxstyle="round,pad=0.3", facecolor="#eff6ff", edgecolor="#93c5fd", lw=1.0),
        arrowprops=dict(arrowstyle="->", color=C_BLUE, lw=1.25),
    )

    x2 = np.arange(3)
    c1 = ax2.bar(x2 - w / 2, idle_ms, w, label="Idle host (P99)", color=C_TEAL)
    c2 = ax2.bar(x2 + w / 2, load_ms, w, label="Competing load (P99)", color=C_AMBER)
    ax2.axhline(40.0, color=C_RED, linestyle=":", linewidth=1.4, label="40 ms control period")

    for bars, col, bold in ((c1, C_TEAL, False), (c2, "#b45309", True)):
        for bar in bars:
            v = bar.get_height()
            ax2.text(
                bar.get_x() + bar.get_width() / 2, v + 0.9,
                f"{v:.1f} ms", ha="center", va="bottom",
                fontsize=8.8, fontweight="bold" if bold else "normal", color=col
            )

    ax2.set_ylim(0, 46)
    ax2.set_xticks(x2)
    ax2.set_xticklabels(c_labels)
    ax2.set_ylabel("Closed-loop tick P99 latency (ms)")
    ax2.set_title("B. Full Closed-Loop Dispatch (Codec + Watchdog)", pad=36, loc="left")
    style_ax(ax2, grid_axis="y")
    ax2.legend(loc="lower left", bbox_to_anchor=(0.0, 1.01), ncol=3, fontsize=8.0, columnspacing=0.9)

    fig.suptitle(
        "Real-Time Execution Footprint: Zero-Allocation C++17 Core & Closed-Loop Dispatch",
        fontsize=13.0, fontweight="bold", color=C_DARK, y=0.99
    )
    plt.subplots_adjust(top=0.76, bottom=0.14, left=0.08, right=0.98)
    fig.savefig(ASSETS / "fig_realtime_latency.png", dpi=260, bbox_inches="tight")
    plt.close(fig)


def main() -> None:
    setup_style()
    ASSETS.mkdir(exist_ok=True, parents=True)
    plot_safety_and_throughput()
    plot_scene_radio_matrix()
    plot_realtime_latency()
    print("Generated 3 matplotlib figures in", ASSETS)


if __name__ == "__main__":
    main()
