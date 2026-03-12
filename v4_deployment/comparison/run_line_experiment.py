"""
Sweep experiments for line-chart comparison.
Run over a varying X (e.g. noise_std or comfort_band), one metric per Y, output CSV for plotting.
Usage:
  python run_line_experiment.py --sweep noise   # X = noise_std
  python run_line_experiment.py --sweep band   # X = comfort_band
Output: results/line_sweep_noise.csv or line_sweep_band.csv (algorithm, x_value, energy_pct, comfort_violations_per_week, smoothness, latency_ms)
"""

import os
import sys
import csv
import argparse
import numpy as np
from typing import List, Dict, Any

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
_V4_ROOT = os.path.dirname(_SCRIPT_DIR)
_PROJECT_ROOT = os.path.dirname(_V4_ROOT)
for _p in [_PROJECT_ROOT, _V4_ROOT, _SCRIPT_DIR]:
    if _p not in sys.path:
        sys.path.insert(0, _p)

from plant import ComparisonPlant
from rule_based import RuleBasedController, RuleBasedConfig
from on_off import OnOffController, OnOffConfig
from run_comparison import (
    make_setpoint_profile,
    make_setpoint_profile_with_amplitude,
    run_controller,
)

try:
    from baselines.adaptive_pid_enhanced import EnhancedAdaptivePID, EnhancedAdaptivePIDConfig
    _HAS_PID = True
except Exception:
    _HAS_PID = False
try:
    from baselines.mpc_enhanced import EnhancedMPC, EnhancedMPCConfig, StateSpaceModel
    _HAS_MPC = True
except Exception:
    _HAS_MPC = False
try:
    from controllers.scolt_controller import SCOLTController, SCOLTConfig
    _HAS_SCOLT = True
except Exception:
    _HAS_SCOLT = False


def run_sweep_noise(n_steps: int = 300, noise_values: List[float] = None, include_scolt: bool = True):
    """Sweep noise_std; fixed comfort_band. Returns rows for CSV."""
    if noise_values is None:
        noise_values = [0.0, 0.002, 0.005, 0.01, 0.02, 0.04]
    dt = 1.0
    comfort_band = 0.03
    setpoint_profile = make_setpoint_profile(n_steps, dt)
    rows = []
    for noise_std in noise_values:
        plant = ComparisonPlant(dt=dt, theta=0.0, noise_std=noise_std, seed=42)
        _run_all_controllers(plant, setpoint_profile, comfort_band, noise_std, rows, include_scolt=include_scolt)
    return rows


def run_sweep_band(n_steps: int = 300, band_values: List[float] = None, include_scolt: bool = True):
    """Sweep comfort_band; fixed noise. Returns rows for CSV."""
    if band_values is None:
        band_values = [0.02, 0.03, 0.04, 0.05, 0.06, 0.08]
    dt = 1.0
    noise_std = 0.002
    setpoint_profile = make_setpoint_profile(n_steps, dt)
    plant = ComparisonPlant(dt=dt, theta=0.0, noise_std=noise_std, seed=42)
    rows = []
    for comfort_band in band_values:
        _run_all_controllers(plant, setpoint_profile, comfort_band, comfort_band, rows, include_scolt=include_scolt)
    return rows


def _run_all_controllers(plant, setpoint_profile, comfort_band, x_value, rows, include_scolt: bool = True):
    """Append one row per controller for current plant/profile/band; set x_value on each row."""
    ctrl = OnOffController(OnOffConfig(dt=plant.dt))
    r = run_controller("On-Off", ctrl, plant, setpoint_profile, load=0.5, comfort_band=comfort_band)
    r["x_value"] = x_value
    rows.append(r)
    ctrl = RuleBasedController(RuleBasedConfig(dt=plant.dt, deadband=0.05))
    r = run_controller("Rule-based", ctrl, plant, setpoint_profile, load=0.5, comfort_band=comfort_band)
    r["x_value"] = x_value
    rows.append(r)
    if _HAS_PID:
        try:
            ctrl = EnhancedAdaptivePID(EnhancedAdaptivePIDConfig(dt=plant.dt))
            r = run_controller("PID+Fuzzy", ctrl, plant, setpoint_profile, load=0.5, comfort_band=comfort_band)
            r["x_value"] = x_value
            rows.append(r)
        except Exception:
            pass
    if _HAS_MPC:
        try:
            model = StateSpaceModel(dt=plant.dt)
            ctrl = EnhancedMPC(EnhancedMPCConfig(model=model))
            r = run_controller("MPC", ctrl, plant, setpoint_profile, load=0.5, comfort_band=comfort_band)
            r["x_value"] = x_value
            rows.append(r)
        except Exception:
            pass
    if include_scolt and _HAS_SCOLT:
        try:
            ctrl = SCOLTController(SCOLTConfig(dt=plant.dt))
            r = run_controller("SCOLT", ctrl, plant, setpoint_profile, load=0.5, comfort_band=comfort_band)
            r["x_value"] = x_value
            rows.append(r)
        except Exception:
            pass


def run_sweep_amplitude(n_steps: int = 300, amplitude_values: List[float] = None, include_scolt: bool = True):
    """Sweep setpoint step amplitude; fixed noise and comfort_band. Returns rows for CSV."""
    if amplitude_values is None:
        amplitude_values = [0.05, 0.1, 0.15, 0.2, 0.25, 0.3]
    dt = 1.0
    comfort_band = 0.03
    noise_std = 0.002
    plant = ComparisonPlant(dt=dt, theta=0.0, noise_std=noise_std, seed=42)
    rows = []
    for amp in amplitude_values:
        setpoint_profile = make_setpoint_profile_with_amplitude(n_steps, dt, amplitude=amp)
        _run_all_controllers(plant, setpoint_profile, comfort_band, amp, rows, include_scolt=include_scolt)
    return rows


def run_sweep_steps(step_values: List[int] = None, comfort_band: float = 0.03, include_scolt: bool = True):
    """Sweep simulation length (steps); metrics are per-week so comparable. Returns rows for CSV."""
    if step_values is None:
        step_values = [300, 600, 900, 1200]
    dt = 1.0
    noise_std = 0.002
    rows = []
    for n_steps in step_values:
        plant = ComparisonPlant(dt=dt, theta=0.0, noise_std=noise_std, seed=42)
        setpoint_profile = make_setpoint_profile(n_steps, dt)
        _run_all_controllers(plant, setpoint_profile, comfort_band, float(n_steps), rows, include_scolt=include_scolt)
    return rows


def main():
    ap = argparse.ArgumentParser(description="Sweep for line-chart comparison")
    ap.add_argument("--sweep", choices=["noise", "band", "amplitude", "steps"], default="noise")
    ap.add_argument("--steps", type=int, default=300, help="Base steps for noise/band/amplitude sweeps")
    ap.add_argument("--no-scolt", action="store_true", help="Skip SCOLT (faster; needs API for SCOLT)")
    args = ap.parse_args()
    include_scolt = not args.no_scolt
    out_dir = os.path.join(_SCRIPT_DIR, "results")
    os.makedirs(out_dir, exist_ok=True)

    if args.sweep == "noise":
        rows = run_sweep_noise(n_steps=args.steps, include_scolt=include_scolt)
        out_path = os.path.join(out_dir, "line_sweep_noise.csv")
    elif args.sweep == "band":
        rows = run_sweep_band(n_steps=args.steps, include_scolt=include_scolt)
        out_path = os.path.join(out_dir, "line_sweep_band.csv")
    elif args.sweep == "amplitude":
        rows = run_sweep_amplitude(n_steps=args.steps, include_scolt=include_scolt)
        out_path = os.path.join(out_dir, "line_sweep_amplitude.csv")
    else:
        rows = run_sweep_steps(include_scolt=include_scolt)
        out_path = os.path.join(out_dir, "line_sweep_steps.csv")

    if not rows:
        print("No results.")
        return
    keys = ["controller", "x_value", "energy_pct", "comfort_violations_per_week", "smoothness", "latency_ms", "steps"]
    with open(out_path, "w", encoding="utf-8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=keys, extrasaction="ignore")
        w.writeheader()
        w.writerows(rows)
    print("Wrote", out_path)


if __name__ == "__main__":
    main()
