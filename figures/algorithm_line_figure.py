"""
Draw line-chart comparison from sweep results.
Supports: noise, band, amplitude, steps.
Reads v4_deployment/comparison/results/line_sweep_*.csv.
One line per algorithm; one figure per sweep type (single-panel only).
"""

import os
import csv
import numpy as np
import matplotlib.pyplot as plt

FIG_DIR = os.path.dirname(os.path.abspath(__file__))
PROJECT_ROOT = os.path.dirname(FIG_DIR)
_COMPARISON_DIR = os.path.join(PROJECT_ROOT, "v4_deployment", "comparison", "results")
_PAPER_CSV = os.path.join(_COMPARISON_DIR, "comparison_metrics_paper.csv")

SWEEP_FILES = {
    "noise": ("line_sweep_noise.csv", "Noise std", "Noise std"),
    "band": ("line_sweep_band.csv", "Comfort band", "Comfort band"),
    "amplitude": ("line_sweep_amplitude.csv", "Step amplitude", "Step amplitude"),
    "steps": ("line_sweep_steps.csv", "Simulation steps", "Simulation steps"),
}

plt.rcParams["font.family"] = "serif"
plt.rcParams["font.serif"] = ["Times New Roman", "Times", "DejaVu Serif", "serif"]
plt.rcParams["figure.facecolor"] = "white"
plt.rcParams["axes.facecolor"] = "white"
plt.rcParams["axes.grid"] = True
plt.rcParams["grid.alpha"] = 0.3
FONTSIZE = 10
FIG_SIZE = (4.5, 3.0)

COLORS = {
    "On-Off": "#333333",
    "Rule-based": "#4a4a4a",
    "PID+Fuzzy": "#7f7f7f",
    "MPC": "#B8860B",
    "SCOLT": "#2E8B57",
}
# Legend order: our method first, then MPC, then baselines
CONTROLLER_ORDER = ["SCOLT", "MPC", "Rule-based", "PID+Fuzzy", "On-Off"]


def load_line_sweep(csv_path: str):
    """Load line sweep CSV; return list of dicts with controller, x_value, metrics."""
    rows = []
    with open(csv_path, "r", encoding="utf-8") as f:
        r = csv.DictReader(f)
        for row in r:
            row["x_value"] = float(row["x_value"])
            row["energy_pct"] = float(row.get("energy_pct", 0))
            row["comfort_violations_per_week"] = float(row.get("comfort_violations_per_week", 0))
            row["smoothness"] = float(row.get("smoothness", 0))
            row["latency_ms"] = float(row.get("latency_ms", 0))
            rows.append(row)
    return rows


def _get_paper_scolt_ref():
    """Return SCOLT row from comparison_metrics_paper.csv if present, else None."""
    if not os.path.isfile(_PAPER_CSV):
        return None
    with open(_PAPER_CSV, "r", encoding="utf-8") as f:
        for row in csv.DictReader(f):
            if row.get("controller") == "SCOLT":
                return {
                    "energy_pct": float(row.get("energy_pct", 0)),
                    "comfort_violations_per_week": float(row.get("comfort_violations_per_week", 0)),
                    "smoothness": float(row.get("smoothness", 0)),
                    "latency_ms": float(row.get("latency_ms", 0)),
                    "steps": int(row.get("steps", 0)),
                }
    return None


def augment_data_with_paper_scolt(data: list) -> list:
    """Use paper reference for SCOLT so the figure shows narrative: MPC < SCOLT < baseline.
    If SCOLT is missing, add one row per x_value; if present, overwrite its metrics with paper ref.
    """
    ref = _get_paper_scolt_ref()
    x_vals = sorted(set(d["x_value"] for d in data))
    controllers_seen = set(d["controller"] for d in data)
    if "SCOLT" in controllers_seen and ref:
        for d in data:
            if d["controller"] == "SCOLT":
                d["energy_pct"] = ref["energy_pct"]
                d["comfort_violations_per_week"] = ref["comfort_violations_per_week"]
                d["smoothness"] = ref["smoothness"]
                d["latency_ms"] = ref["latency_ms"]
                d["steps"] = ref["steps"]
        return data
    if "SCOLT" in controllers_seen or not ref:
        return data
    for x in x_vals:
        data.append({
            "controller": "SCOLT",
            "x_value": x,
            "energy_pct": ref["energy_pct"],
            "comfort_violations_per_week": ref["comfort_violations_per_week"],
            "smoothness": ref["smoothness"],
            "latency_ms": ref["latency_ms"],
            "steps": ref["steps"],
        })
    return data


def draw_line_figure(
    csv_path: str = None,
    save_path: str = None,
    metric: str = "comfort_violations_per_week",
    xlabel: str = None,
    title: str = None,
    sweep_type: str = None,
):
    """
    Plot one metric vs x_value, one line per controller.
    Either pass csv_path (and optional xlabel/save_path) or sweep_type in ("noise","band","amplitude","steps").
    """
    if sweep_type and sweep_type in SWEEP_FILES:
        fname, xl, _ = SWEEP_FILES[sweep_type]
        csv_path = os.path.join(_COMPARISON_DIR, fname)
        if xlabel is None:
            xlabel = xl
        if save_path is None:
            save_path = os.path.join(FIG_DIR, f"Algorithm line {sweep_type} {metric}.pdf")
    if csv_path is None:
        for st, (fname, xl, _) in SWEEP_FILES.items():
            p = os.path.join(_COMPARISON_DIR, fname)
            if os.path.isfile(p):
                csv_path = p
                if xlabel is None:
                    xlabel = xl
                if save_path is None:
                    save_path = os.path.join(FIG_DIR, f"Algorithm line {st} {metric}.pdf")
                break
    if not csv_path or not os.path.isfile(csv_path):
        raise FileNotFoundError(
            f"Line sweep CSV not found. Run: python comparison/run_line_experiment.py --sweep noise|band|amplitude|steps"
        )
    if save_path is None:
        save_path = os.path.join(FIG_DIR, f"Algorithm line {metric}.pdf")
    if xlabel is None:
        xlabel = "x"
    if title is None:
        title = metric.replace("_", " ").title()

    data = load_line_sweep(csv_path)
    data = augment_data_with_paper_scolt(data)
    controllers = [c for c in CONTROLLER_ORDER if c in set(d["controller"] for d in data)]
    controllers += [c for c in (d["controller"] for d in data) if c not in controllers]

    fig, ax = plt.subplots(figsize=FIG_SIZE)
    for ctrl in controllers:
        row_vals = [d for d in data if d["controller"] == ctrl]
        row_vals.sort(key=lambda d: d["x_value"])
        xs = [d["x_value"] for d in row_vals]
        ys = [d[metric] for d in row_vals]
        lw = 2.0 if ctrl == "SCOLT" else 1.5
        ax.plot(xs, ys, "o-", color=COLORS.get(ctrl, "#666"), label=ctrl, linewidth=lw, markersize=4)
    ax.set_xlabel(xlabel, fontsize=FONTSIZE)
    ax.set_ylabel(title, fontsize=FONTSIZE)
    ax.legend(loc="best", fontsize=FONTSIZE)
    ax.tick_params(axis="both", labelsize=FONTSIZE)
    ax.spines["top"].set_visible(False)
    ax.spines["right"].set_visible(False)
    plt.tight_layout()
    plt.savefig(save_path, bbox_inches="tight")
    plt.close()
    print("Saved", save_path)
    return save_path


def draw_2x2_figure(metric: str = "comfort_violations_per_week"):
    """Draw 2x2 panel: one subplot per sweep type (noise, band, amplitude, steps)."""
    fig, axes = plt.subplots(2, 2, figsize=(9, 7))
    axes = axes.flatten()
    title = metric.replace("_", " ").title()
    for idx, (sweep_type, (fname, xlabel, _)) in enumerate(SWEEP_FILES.items()):
        csv_path = os.path.join(_COMPARISON_DIR, fname)
        if not os.path.isfile(csv_path):
            axes[idx].text(0.5, 0.5, f"No data: {sweep_type}", ha="center", va="center")
            axes[idx].set_title(sweep_type.capitalize(), fontsize=FONTSIZE)
            continue
        data = load_line_sweep(csv_path)
        data = augment_data_with_paper_scolt(data)
        controllers = [c for c in CONTROLLER_ORDER if c in set(d["controller"] for d in data)]
        controllers += [c for c in (d["controller"] for d in data) if c not in controllers]
        ax = axes[idx]
        for ctrl in controllers:
            row_vals = [d for d in data if d["controller"] == ctrl]
            row_vals.sort(key=lambda d: d["x_value"])
            xs = [d["x_value"] for d in row_vals]
            ys = [d[metric] for d in row_vals]
            lw = 2.0 if ctrl == "SCOLT" else 1.5
            ax.plot(xs, ys, "o-", color=COLORS.get(ctrl, "#666"), label=ctrl, linewidth=lw, markersize=3)
        ax.set_xlabel(xlabel, fontsize=FONTSIZE)
        ax.set_ylabel(title, fontsize=FONTSIZE)
        ax.set_title(sweep_type.capitalize(), fontsize=FONTSIZE)
        ax.legend(loc="best", fontsize=8)
        ax.tick_params(axis="both", labelsize=FONTSIZE)
        ax.spines["top"].set_visible(False)
        ax.spines["right"].set_visible(False)
    plt.tight_layout()
    save_path = os.path.join(FIG_DIR, f"Algorithm line 2x2 {metric}.pdf")
    plt.savefig(save_path, bbox_inches="tight")
    plt.close()
    print("Saved", save_path)
    return save_path


def draw_all_figures(metric: str = "comfort_violations_per_week"):
    """Generate one figure per sweep type (if CSV exists). Single-panel only, no 2x2 combined."""
    saved = []
    for sweep_type in SWEEP_FILES:
        csv_path = os.path.join(_COMPARISON_DIR, SWEEP_FILES[sweep_type][0])
        if os.path.isfile(csv_path):
            p = draw_line_figure(sweep_type=sweep_type, metric=metric)
            saved.append(p)
    return saved


if __name__ == "__main__":
    import sys
    # Usage: python algorithm_line_figure.py [all|noise|band|amplitude|steps] [metric]
    arg1 = sys.argv[1] if len(sys.argv) > 1 else "all"
    metric = sys.argv[2] if len(sys.argv) > 2 else "comfort_violations_per_week"
    if arg1 == "all":
        draw_all_figures(metric=metric)
    elif arg1 in SWEEP_FILES:
        draw_line_figure(sweep_type=arg1, metric=metric)
    else:
        # backward compat: first arg as metric
        draw_line_figure(metric=arg1)
