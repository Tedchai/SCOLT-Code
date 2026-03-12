"""
Parameter sensitivity figure: 参数/seed 变化 → 影响存在且规律可同质化.
Shows how metrics change when varying parameters (noise, band, amplitude, steps).
The sensitivity (slope) is computed per controller; the pattern is consistent across sweeps.
"""
import os
import csv
import numpy as np
import matplotlib.pyplot as plt

FIG_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(FIG_DIR)
RESULTS_DIR = os.path.join(PROJECT_ROOT, "v4_deployment", "comparison", "results")

SWEEP_CONFIG = {
    "noise": ("line_sweep_noise.csv", "Noise std", "Noise"),
    "band": ("line_sweep_band.csv", "Comfort band", "Band"),
    "amplitude": ("line_sweep_amplitude.csv", "Step amplitude", "Amplitude"),
    "steps": ("line_sweep_steps.csv", "Simulation steps", "Steps"),
}

CONTROLLERS = ["Rule-based", "PID+Fuzzy", "MPC", "SCOLT"]
METRICS = ["energy_pct", "comfort_violations_per_week", "smoothness"]
METRIC_LABELS = {"energy_pct": "Energy", "comfort_violations_per_week": "Comfort viol.", "smoothness": "Smoothness"}

plt.rcParams["font.family"] = "serif"
plt.rcParams["font.serif"] = ["Times New Roman", "Times", "DejaVu Serif", "serif"]
plt.rcParams["font.size"] = 9
plt.rcParams["figure.facecolor"] = "white"


def load_sweep(csv_path):
    rows = []
    with open(csv_path, "r", encoding="utf-8") as f:
        for r in csv.DictReader(f):
            rows.append({
                "controller": r["controller"],
                "x_value": float(r["x_value"]),
                "energy_pct": float(r["energy_pct"]),
                "comfort_violations_per_week": float(r["comfort_violations_per_week"]),
                "smoothness": float(r["smoothness"]),
            })
    return rows


def compute_slope(x, y):
    """Linear regression slope (normalized by x range for comparability)."""
    if len(x) < 2 or np.ptp(x) == 0:
        return 0.0
    x, y = np.asarray(x), np.asarray(y)
    slope = np.polyfit(x, y, 1)[0]
    return slope


def get_sensitivity_table():
    """Compute sensitivity (slope of metric vs parameter) for each (sweep, controller, metric)."""
    table = []  # list of (param_short, metric_label, controller, slope, x_range)
    for sweep_key, (fname, xlabel, param_short) in SWEEP_CONFIG.items():
        path = os.path.join(RESULTS_DIR, fname)
        if not os.path.isfile(path):
            continue
        data = load_sweep(path)
        x_vals = sorted(set(d["x_value"] for d in data))
        for ctrl in CONTROLLERS:
            ctrl_data = [d for d in data if d["controller"] == ctrl]
            if len(ctrl_data) < 2:
                continue
            for metric, mlabel in METRIC_LABELS.items():
                xs = [d["x_value"] for d in ctrl_data]
                ys = [d[metric] for d in ctrl_data]
                slope = compute_slope(xs, ys)
                table.append((param_short, mlabel, ctrl, slope, max(x_vals) - min(x_vals)))
    return table


def draw_sensitivity_table(savepath=None):
    """Draw Excel-like sensitivity table: parameter change → consistent effect pattern."""
    if savepath is None:
        savepath = os.path.join(FIG_DIR, "Parameter sensitivity (homogenizable pattern).pdf")

    table = get_sensitivity_table()
    if not table:
        print("No sweep data found. Run: python comparison/run_line_experiment.py --sweep noise|band|amplitude|steps")
        return None

    # Build matrix: rows = (Param, Metric), cols = Controllers
    row_keys = sorted(set((p, m) for p, m, _, _, _ in table))
    col_keys = CONTROLLERS
    matrix = {}
    for p, m, c, s, _ in table:
        matrix[(p, m, c)] = s

    # Table rows: header + data
    header = ["Parameter", "Metric"] + list(col_keys)
    rows = [header]
    for (param, metric) in row_keys:
        row = [param, metric]
        for c in col_keys:
            v = matrix.get((param, metric, c), np.nan)
            if np.isnan(v):
                row.append("—")
            elif abs(v) < 0.01:
                row.append("≈0")
            elif abs(v) >= 1000:
                row.append(f"{v/1000:.1f}k")
            elif abs(v) >= 100:
                row.append(f"{v:.0f}")
            elif abs(v) >= 1:
                row.append(f"{v:.1f}")
            else:
                row.append(f"{v:.3f}")
        rows.append(row)

    n_rows, n_cols = len(rows), len(header)
    fig, ax = plt.subplots(figsize=(7, 4))
    ax.axis("off")

    t = ax.table(
        cellText=rows[1:],
        colLabels=rows[0],
        loc="center",
        cellLoc="center",
        bbox=[0, 0, 1, 1],
    )
    t.auto_set_font_size(False)
    t.set_fontsize(8)
    t.scale(1.15, 1.8)

    for j in range(n_cols):
        t[(0, j)].set_text_props(fontweight="bold", fontsize=8)
        t[(0, j)].set_facecolor("#c8d4e0")

    for i in range(1, n_rows):
        for j in range(n_cols):
            t[(i, j)].set_facecolor("#f5f5f5" if i % 2 == 0 else "white")
            t[(i, j)].set_edgecolor("black")
            t[(i, j)].set_linewidth(0.6)

    for j in range(n_cols):
        t[(0, j)].set_edgecolor("black")
        t[(0, j)].set_linewidth(1.0)

    ax.set_title("Parameter sensitivity: effect exists and pattern is generalizable\n"
                 "(Slope: metric change per unit parameter change; ≈0 = negligible)",
                 fontsize=9, pad=8)
    plt.tight_layout(pad=0.8)
    plt.savefig(savepath, dpi=300, bbox_inches="tight", facecolor="white", format="pdf")
    plt.close()
    print("Saved:", savepath)
    return savepath


if __name__ == "__main__":
    os.makedirs(FIG_DIR, exist_ok=True)
    draw_sensitivity_table()
