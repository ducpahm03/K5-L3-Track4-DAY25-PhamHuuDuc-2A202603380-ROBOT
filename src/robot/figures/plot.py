"""Plot Robot branch results from results/*.csv into figures/*.png."""
from __future__ import annotations

import csv
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np

HERE = Path(__file__).resolve().parent
RES_DIR = HERE.parent / "results"


def load_csv(name: str) -> list[dict]:
    with open(RES_DIR / name, encoding="utf-8") as f:
        return list(csv.DictReader(f))


def plot_phase_heatmap() -> None:
    rows = [r for r in load_csv("phase.csv") if r["split"] == "tuning"]
    sources = sorted({r["path_source"] for r in rows})
    widths = sorted({float(r["width"]) for r in rows})
    lds = sorted({float(r["lookahead"]) for r in rows})

    fig, axes = plt.subplots(1, len(sources), figsize=(5.5 * len(sources), 4.5), squeeze=False)
    for ax, src in zip(axes[0], sources):
        grid = np.zeros((len(widths), len(lds)), dtype=float)
        for i, w in enumerate(widths):
            for j, ld in enumerate(lds):
                sub = [r for r in rows if r["path_source"] == src and float(r["width"]) == w and float(r["lookahead"]) == ld]
                grid[i, j] = sum(int(r["success"]) for r in sub)
        im = ax.imshow(grid, cmap="YlGn", vmin=0, vmax=5, aspect="auto")
        ax.set_xticks(range(len(lds)), [f"{ld:.1f}" for ld in lds])
        ax.set_yticks(range(len(widths)), [f"{w:.1f}" for w in widths])
        ax.set_xlabel("Khoảng nhìn trước $l_d$ (m)")
        ax.set_ylabel("Bề rộng hành lang $W$ (m)")
        title = "Tâm hành lang" if src == "centerline" else "Đường A*"
        ax.set_title(f"TN B: Số lượt tới đích / 5 ({title})")
        for i in range(len(widths)):
            for j in range(len(lds)):
                val = int(grid[i, j])
                ax.text(j, i, f"{val}/5", ha="center", va="center",
                        color="white" if val >= 4 else "black", fontsize=9, fontweight="bold")
    fig.colorbar(im, ax=axes[0], label="Số lượt tới đích (trên 5 seed tuning)")
    fig.tight_layout()
    fig.savefig(HERE / "phase_heatmap.png", dpi=150)
    plt.close(fig)


def plot_matrix_comparison() -> None:
    rows = [r for r in load_csv("matrix.csv") if r["split"] == "tuning"]
    planners = ["astar", "astar_smooth", "rrtstar", "rrtstar_smooth"]
    labels = ["A*", "A* + mượt", "RRT*", "RRT* + mượt"]
    lds = sorted({float(r["lookahead"]) for r in rows})

    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(10.5, 4.2))
    x = np.arange(len(planners))
    width = 0.25

    for k, ld in enumerate(lds):
        times = []
        clears = []
        for p in planners:
            sub = [r for r in rows if r["planner"] == p and float(r["lookahead"]) == ld]
            succ = [float(r["time"]) for r in sub if int(r["success"]) == 1]
            times.append(np.mean(succ) if succ else np.nan)
            clears.append(np.min([float(r["min_clearance"]) for r in sub]))
        ax1.bar(x + (k - 1) * width, times, width, label=f"$l_d$ = {ld:.1f} m")
        ax2.bar(x + (k - 1) * width, clears, width, label=f"$l_d$ = {ld:.1f} m")

    ax1.set_xticks(x, labels)
    ax1.set_ylabel("Thời gian tới đích TB (s)")
    ax1.set_title("TN A: Thời gian tới đích theo planner và $l_d$")
    ax1.legend()
    ax1.grid(axis="y", alpha=0.3)

    ax2.axhline(0.0, color="red", linestyle="--", linewidth=1.0, label="Ngưỡng va chạm (0 m)")
    ax2.set_xticks(x, labels)
    ax2.set_ylabel("Khoảng hở nhỏ nhất (m)")
    ax2.set_title("TN A: Khoảng hở nhỏ nhất theo planner và $l_d$")
    ax2.legend()
    ax2.grid(axis="y", alpha=0.3)

    fig.tight_layout()
    fig.savefig(HERE / "matrix_summary.png", dpi=150)
    plt.close(fig)


if __name__ == "__main__":
    plot_phase_heatmap()
    plot_matrix_comparison()
    print("Saved figures to", HERE)
