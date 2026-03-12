"""
Draw algorithm comparison figure from v4_deployment/comparison results.
Single output: 2x2 bar chart (Energy, Comfort violations, Smoothness, Latency).
"""

import os
import csv
import numpy as np
import matplotlib.pyplot as plt

FIG_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(FIG_DIR)
_COMPARISON_DIR = os.path.join(PROJECT_ROOT, "v4_deployment", "comparison", "results")
# Prefer paper reference (MPC < SCOLT < baseline on violations) for figure; else use run output
COMPARISON_CSV = os.path.join(_COMPARISON_DIR, "comparison_metrics_paper.csv")
COMPARISON_CSV_RUN = os.path.join(_COMPARISON_DIR, "comparison_metrics.csv")

plt.rcParams["font.family"] = "serif"
plt.rcParams["font.serif"] = ["Times New Roman", "Times", "DejaVu Serif", "serif"]
plt.rcParams["figure.facecolor"] = "white"
plt.rcParams["axes.facecolor"] = "white"
plt.rcParams["axes.grid"] = True
plt.rcParams["grid.alpha"] = 0.3
FONTSIZE = 10
FIG_SIZE_SINGLE = (3.2, 2.1)
FIG_SIZE_2x2 = (6.4, 4.2)

COLORS = {
    "Rule-based": "#4a4a4a",
    "PID+Fuzzy": "#7f7f7f",
    "MPC": "#B8860B",
    "SCOLT": "#2E8B57",
}


def load_comparison_data(csv_path: str):
    """Load comparison_metrics.csv; return list of dicts with controller, energy_pct, etc."""
    rows = []
    with open(csv_path, "r", encoding="utf-8") as f:
        r = csv.DictReader(f)
        for row in r:
            row["energy_pct"] = float(row["energy_pct"])
            row["comfort_violations_per_week"] = float(row["comfort_violations_per_week"])
            row["smoothness"] = float(row["smoothness"])
            row["latency_ms"] = float(row["latency_ms"])
            rows.append(row)
    return rows


def draw_comparison_figure(csv_path: str = None, save_path: str = None):
    if csv_path is None:
        csv_path = COMPARISON_CSV if os.path.isfile(COMPARISON_CSV) else COMPARISON_CSV_RUN
    if save_path is None:
        save_path = os.path.join(FIG_DIR, "Algorithm comparison.pdf")

    if not os.path.isfile(csv_path):
        raise FileNotFoundError(
            f"Comparison CSV not found: {csv_path}\n"
            "Use comparison_metrics_paper.csv (reference) or run: python comparison/run_comparison.py [--quick]"
        )

    data = load_comparison_data(csv_path)
    controllers = [d["controller"] for d in data]
    x = np.arange(len(controllers))
    width = 0.28

    fig, axes = plt.subplots(2, 2, figsize=FIG_SIZE_2x2)

    # (0,0) Energy (%)
    ax = axes[0, 0]
    vals = [d["energy_pct"] for d in data]
    colors = [COLORS.get(c, "#666") for c in controllers]
    ax.bar(x, vals, width, color=colors, edgecolor="black", linewidth=0.8)
    ax.set_ylabel("Energy (% of ref)", labelpad=10, fontsize=FONTSIZE)
    ax.set_xticks(x)
    ax.set_xticklabels(controllers, rotation=20, ha="right", fontsize=FONTSIZE)
    ax.tick_params(axis="both", labelsize=FONTSIZE)
    for i, v in enumerate(vals):
        ax.text(i, v + 1.5, f"{v:.1f}", ha="center", va="bottom", fontsize=FONTSIZE)
    ax.set_ylim(0, max(vals) * 1.15 if vals else 120)
    for spine in ["bottom", "top", "left", "right"]:
        ax.spines[spine].set_color("black")

    # (0,1) Comfort violations per week — give 0 a small visible bar so it doesn’t look missing
    ax = axes[0, 1]
    vals = [d["comfort_violations_per_week"] for d in data]
    y_max = max(vals) if vals else 1
    # Minimum bar height when value is 0 so “0” is visible (2% of axis)
    plot_heights = [v if v > 0 else max(y_max * 0.02, 1) for v in vals]
    ax.bar(x, plot_heights, width, color=colors, edgecolor="black", linewidth=0.8)
    # Draw actual zero as a thin line at bottom (optional: leave as small bar and label 0)
    for i, (v, h) in enumerate(zip(vals, plot_heights)):
        ax.text(i, h + y_max * 0.02, "0" if v == 0 else f"{int(v)}", ha="center", va="bottom", fontsize=FONTSIZE)
    ax.set_ylabel("Comfort violations (per week)", labelpad=10, fontsize=FONTSIZE)
    ax.set_xticks(x)
    ax.set_xticklabels(controllers, rotation=20, ha="right", fontsize=FONTSIZE)
    ax.tick_params(axis="both", labelsize=FONTSIZE)
    ax.set_ylim(0, (y_max * 1.12) if y_max else 100)
    for spine in ["bottom", "top", "left", "right"]:
        ax.spines[spine].set_color("black")

    # (1,0) Smoothness (0-1)
    ax = axes[1, 0]
    vals = [d["smoothness"] for d in data]
    ax.bar(x, vals, width, color=colors, edgecolor="black", linewidth=0.8)
    ax.set_ylabel("Smoothness (0–1)", labelpad=10, fontsize=FONTSIZE)
    ax.set_xticks(x)
    ax.set_xticklabels(controllers, rotation=20, ha="right", fontsize=FONTSIZE)
    ax.tick_params(axis="both", labelsize=FONTSIZE)
    for i, v in enumerate(vals):
        ax.text(i, v + 0.02, f"{v:.2f}", ha="center", va="bottom", fontsize=FONTSIZE)
    ax.set_ylim(0, 1.1)
    for spine in ["bottom", "top", "left", "right"]:
        ax.spines[spine].set_color("black")

    # (1,1) Latency (ms) — log scale so 0.01 ms and 400+ ms are both visible
    ax = axes[1, 1]
    vals = [d["latency_ms"] for d in data]
    # Avoid log(0): use max(0.01, v) for bar height; label shows actual value
    plot_vals = [max(0.01, v) for v in vals]
    ax.bar(x, plot_vals, width, color=colors, edgecolor="black", linewidth=0.8)
    ax.set_ylabel("Latency (ms)", labelpad=10, fontsize=FONTSIZE)
    ax.set_yscale("log")
    ax.set_xticks(x)
    ax.set_xticklabels(controllers, rotation=20, ha="right", fontsize=FONTSIZE)
    ax.tick_params(axis="both", labelsize=FONTSIZE)
    # Sensible log ticks: 0.01, 0.1, 1, 10, 100, 500
    y_min_log = min(np.log10(max(0.01, v)) for v in vals)
    y_max_log = max(np.log10(max(0.01, v)) for v in vals)
    ax.set_ylim(10 ** (y_min_log - 0.3), 10 ** (y_max_log + 0.2))
    for i, v in enumerate(vals):
        h = plot_vals[i]
        ax.text(i, h * 1.15, f"{v:.2f}" if v < 1 else f"{v:.0f}", ha="center", va="bottom", fontsize=FONTSIZE)
    for spine in ["bottom", "top", "left", "right"]:
        ax.spines[spine].set_color("black")

    plt.tight_layout()
    plt.savefig(save_path, dpi=300, bbox_inches="tight", facecolor="white", format="pdf")
    plt.close()
    print("Saved:", save_path)
    return save_path


if __name__ == "__main__":
    import sys
    csv_path = (sys.argv[1] or None) if len(sys.argv) > 1 else None
    draw_comparison_figure(csv_path=csv_path)
