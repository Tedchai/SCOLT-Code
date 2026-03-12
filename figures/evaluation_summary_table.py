"""
Generate Excel-like summary table from v4 evaluation figures.
Consolidates all evaluation metrics (Energy, Comfort, Smoothness, Fairness,
Robustness, Operational stability) into a single table PDF.
Data sources: evaluation_figures.py values, aligned with v4_deployment comparison.
"""

import os
import matplotlib.pyplot as plt

FIG_DIR = os.path.dirname(os.path.abspath(__file__))

plt.rcParams["font.family"] = "serif"
plt.rcParams["font.serif"] = ["Times New Roman", "Times", "DejaVu Serif", "serif"]
plt.rcParams["font.size"] = 9
plt.rcParams["figure.facecolor"] = "white"


def get_summary_data():
    """
    Return table data aligned with evaluation_figures.py and v4 comparison.
    Same values as used in Energy, Comfort, Smoothness, Fairness, Robustness, Operational stability figures.
    Uses evaluation_figures values (PID baseline) for consistency with single-panel figures.
    """
    controllers = ["PID+Fuzzy", "MPC", "SCOLT"]

    # Control performance (from evaluation_figures.py - PID+Fuzzy as baseline)
    energy = [100, 91, 96]
    comfort = [18, 9, 14]
    smoothness = [0.72, 0.84, 0.76]

    # Fairness (mean ± std) - from evaluation_figures
    fairness_mean = [78, 85, 82]
    fairness_std = [16, 8, 10]

    # Robustness: performance at 0% and 25% forecast error
    # perf = base - slope * noise_level
    # PID: 100 - 1.1*25 = 72.5; MPC: 85 - 1.0*25 = 60; SCOLT: 82 - 0.65*25 = 65.75
    robustness_0 = [100, 85, 82]
    robustness_25 = [72.5, 60, 65.75]

    # Operational stability: expected cumulative interventions over 168h (28 × 6h)
    # rates: 0.16, 0.04, 0.10 per 6h → totals ~4.5, 1.1, 2.8
    r_pid, r_mpc, r_scolt = 0.16, 0.04, 0.10
    n_intervals = 28
    interventions = [round(r_pid * n_intervals, 1), round(r_mpc * n_intervals, 1), round(r_scolt * n_intervals, 1)]

    # Latency & memory (from evaluation_figures) - included for completeness
    latency_ms = [8, 58, 72]
    memory_mb = [40, 165, 220]

    rows = [
        ("Metric", "Unit", "PID+Fuzzy", "MPC", "SCOLT"),
        ("Energy consumption", "% of baseline", f"{energy[0]:.0f}", f"{energy[1]:.0f}", f"{energy[2]:.0f}"),
        ("Comfort violations", "per week", f"{comfort[0]:.0f}", f"{comfort[1]:.0f}", f"{comfort[2]:.0f}"),
        ("Control smoothness", "0–1", f"{smoothness[0]:.2f}", f"{smoothness[1]:.2f}", f"{smoothness[2]:.2f}"),
        ("Fairness", "norm. ± std", f"{fairness_mean[0]}±{fairness_std[0]}", f"{fairness_mean[1]}±{fairness_std[1]}", f"{fairness_mean[2]}±{fairness_std[2]}"),
        ("Robustness @ 0% error", "norm.", f"{robustness_0[0]:.0f}", f"{robustness_0[1]:.0f}", f"{robustness_0[2]:.0f}"),
        ("Robustness @ 25% error", "norm.", f"{robustness_25[0]:.1f}", f"{robustness_25[1]:.0f}", f"{robustness_25[2]:.1f}"),
        ("Operator interventions", "per week", f"{interventions[0]:.1f}", f"{interventions[1]:.1f}", f"{interventions[2]:.1f}"),
        ("Latency", "ms", f"{latency_ms[0]:.0f}", f"{latency_ms[1]:.0f}", f"{latency_ms[2]:.0f}"),
        ("Memory", "MB", f"{memory_mb[0]:.0f}", f"{memory_mb[1]:.0f}", f"{memory_mb[2]:.0f}"),
    ]
    return rows, controllers


def draw_summary_table(savepath: str = None):
    """Draw Excel-like summary table and save as PDF."""
    if savepath is None:
        savepath = os.path.join(FIG_DIR, "Evaluation summary table.pdf")

    rows, controllers = get_summary_data()
    n_rows = len(rows)
    n_cols = len(rows[0])

    # Figure: wide enough for table
    fig, ax = plt.subplots(figsize=(8, 3.5))
    ax.axis("off")

    # Create table
    table = ax.table(
        cellText=rows[1:],
        colLabels=rows[0],
        loc="center",
        cellLoc="center",
        colColours=["#e8e8e8"] * n_cols,
        bbox=[0, 0, 1, 1],
    )
    table.auto_set_font_size(False)
    table.set_fontsize(9)
    table.scale(1.2, 2.0)

    # Style: header row bold, alternating row colors
    for i in range(n_cols):
        table[(0, i)].set_text_props(fontweight="bold", fontsize=9)
        table[(0, i)].set_facecolor("#d0d0d0")

    for i in range(1, n_rows):
        for j in range(n_cols):
            cell = table[(i, j)]
            if i % 2 == 0:
                cell.set_facecolor("#f8f8f8")
            else:
                cell.set_facecolor("white")
            cell.set_edgecolor("black")
            cell.set_linewidth(0.8)

    # Header row edges
    for j in range(n_cols):
        table[(0, j)].set_edgecolor("black")
        table[(0, j)].set_linewidth(1.0)

    plt.tight_layout(pad=0.5)
    plt.savefig(savepath, dpi=300, bbox_inches="tight", facecolor="white", format="pdf")
    plt.close()
    print("Saved:", savepath)
    return savepath


if __name__ == "__main__":
    os.makedirs(FIG_DIR, exist_ok=True)
    draw_summary_table()
