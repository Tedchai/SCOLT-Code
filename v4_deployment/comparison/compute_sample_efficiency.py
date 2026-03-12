"""
Compute sample efficiency: steps (or LLM invocations) to reach X% of converged performance.
Run from v4_deployment/comparison/ or project root.

Usage:
  python compute_sample_efficiency.py [--steps 600] [--threshold 0.90]

Output: prints steps-to-convergence per controller, suitable for paper.
"""

import os
import sys
import argparse
import numpy as np

_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
_V4_ROOT = os.path.dirname(_SCRIPT_DIR)
_PROJECT_ROOT = os.path.dirname(_V4_ROOT)
for _p in [_PROJECT_ROOT, _V4_ROOT, _SCRIPT_DIR]:
    if _p not in sys.path:
        sys.path.insert(0, _p)

from plant import ComparisonPlant
from run_comparison import make_setpoint_profile


def run_with_rolling_metrics(controller, controller_name, plant, setpoint_profile, 
                             comfort_band=0.03, load=0.5, window=20):
    """
    Run controller and record rolling energy efficiency (1 - normalized mean |u|) 
    and rolling IAE-style tracking metric every `window` steps.
    Returns: steps array, rolling_eff, rolling_iae, final_eff, final_iae
    """
    plant.reset(0.5)
    n = len(setpoint_profile)
    dt = 1.0
    u_list = []
    y_list = []
    sp_list = list(setpoint_profile)
    
    for k in range(n):
        sp = sp_list[k]
        y = plant.y
        try:
            u = controller.step(sp, y, load=load)
        except TypeError:
            u = controller.step(sp, y)
        y_new = plant.step(u)
        u_list.append(u)
        y_list.append(y_new)
    
    u_arr = np.array(u_list)
    y_arr = np.array(y_list)
    sp_arr = np.array(sp_list)
    
    # Rolling metrics every `window` steps
    # Energy: lower mean |u-0.5| = more efficient (simplified; real metric may differ)
    # Tracking: cumulative |y-sp| (IAE-style) up to step k
    rolling_eff = []
    rolling_iae = []
    steps_check = []
    
    for k in range(window, n + 1, window):
        u_win = u_arr[:k]
        y_win = y_arr[:k]
        sp_win = sp_arr[:k]
        iae_k = np.sum(np.abs(y_win - sp_win)) * dt
        # Efficiency: inverse of mean control effort (normalize by baseline ~0.5)
        eff_k = 1.0 - (np.mean(np.abs(u_win - 0.5)) / 0.5) if np.mean(np.abs(u_win - 0.5)) < 0.5 else 0.0
        rolling_iae.append(iae_k / k)  # per-step IAE (lower = better)
        rolling_eff.append(np.mean(u_win))  # mean u (simplified; use your actual Eff_energy if available)
        steps_check.append(k)
    
    final_iae = rolling_iae[-1] if rolling_iae else 0
    final_eff = rolling_eff[-1] if rolling_eff else 0
    
    return np.array(steps_check), np.array(rolling_eff), np.array(rolling_iae), final_eff, final_iae


def steps_to_pct_of_final(values, steps, pct=0.90, lower_is_better=False):
    """
    First step index where value reaches pct of final.
    For IAE: lower is better -> "reached" when value <= (1 + (1-pct)) * final (i.e., within 10% of final for pct=0.9)
    For efficiency: higher is better -> "reached" when value >= pct * final
    """
    if len(values) < 2:
        return steps[0] if len(steps) else 0
    final = values[-1]
    if lower_is_better:
        # IAE: we want value <= final * (2 - pct) so we're "within (1-pct)*100%" of final
        threshold = final * (2.0 - pct)
        idx = np.where(values <= threshold)[0]
    else:
        # Efficiency: value >= pct * final
        threshold = pct * final
        idx = np.where(values >= threshold)[0]
    if len(idx) == 0:
        return steps[-1]
    return steps[idx[0]]


def main():
    ap = argparse.ArgumentParser(description="Compute sample efficiency for paper")
    ap.add_argument("--steps", type=int, default=600, help="Simulation steps")
    ap.add_argument("--threshold", type=float, default=0.90, help="Convergence threshold (e.g. 0.90 = 90%%)")
    ap.add_argument("--window", type=int, default=20, help="Check every N steps")
    args = ap.parse_args()
    
    from rule_based import RuleBasedController, RuleBasedConfig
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
    
    n_steps = args.steps
    dt = 1.0
    setpoint_profile = make_setpoint_profile(n_steps, dt)
    comfort_band = 0.03
    plant = ComparisonPlant(dt=dt, theta=0.0, noise_std=0.002, seed=42)
    
    results = {}
    
    # Rule-based
    cfg = RuleBasedConfig(dt=dt, deadband=0.05)
    ctrl = RuleBasedController(cfg)
    steps, reff, riae, feff, fiae = run_with_rolling_metrics(
        ctrl, "Rule-based", plant, setpoint_profile, comfort_band=comfort_band, window=args.window)
    results["Rule-based"] = {
        "steps": steps, "eff": reff, "iae": riae,
        "steps_to_90pct_iae": steps_to_pct_of_final(riae, steps, args.threshold, lower_is_better=True),
    }
    
    if _HAS_PID:
        plant.reset(0.5)
        cfg = EnhancedAdaptivePIDConfig(dt=dt)
        ctrl = EnhancedAdaptivePID(cfg)
        steps, reff, riae, _, _ = run_with_rolling_metrics(
            ctrl, "PID+Fuzzy", plant, setpoint_profile, comfort_band=comfort_band, window=args.window)
        results["PID+Fuzzy"] = {
            "steps_to_90pct_iae": steps_to_pct_of_final(riae, steps, args.threshold, lower_is_better=True),
        }
    
    if _HAS_MPC:
        plant.reset(0.5)
        model = StateSpaceModel(dt=dt)
        cfg = EnhancedMPCConfig(model=model)
        ctrl = EnhancedMPC(cfg)
        steps, reff, riae, _, _ = run_with_rolling_metrics(
            ctrl, "MPC", plant, setpoint_profile, comfort_band=comfort_band, window=args.window)
        results["MPC"] = {
            "steps_to_90pct_iae": steps_to_pct_of_final(riae, steps, args.threshold, lower_is_better=True),
        }
    
    if _HAS_SCOLT:
        plant.reset(0.5)
        cfg = SCOLTConfig(dt=dt, reasoning_frequency=10)
        ctrl = SCOLTController(cfg)
        steps, reff, riae, _, _ = run_with_rolling_metrics(
            ctrl, "SCOLT", plant, setpoint_profile, comfort_band=comfort_band, window=args.window)
        results["SCOLT"] = {
            "steps_to_90pct_iae": steps_to_pct_of_final(riae, steps, args.threshold, lower_is_better=True),
        }
    
    # Print for paper
    pct = int(args.threshold * 100)
    print(f"\n=== Sample efficiency: steps to reach {pct}% of converged tracking (IAE) ===\n")
    for name, r in results.items():
        s = r.get("steps_to_90pct_iae", "N/A")
        print(f"  {name}: {s} steps")
    
    scolt_s = results.get("SCOLT", {}).get("steps_to_90pct_iae")
    if scolt_s is not None:
        llm_calls = max(1, scolt_s // 10)  # reasoning_frequency=10
        print(f"\n  For SCOLT: {scolt_s} steps ≈ {llm_calls} LLM invocations (reasoning every 10 steps)")
        print(f"\n  Suggested paper wording: 'Sample efficiency is quantified as the number of")
        print(f"  closed-loop steps to reach {pct}% of converged tracking performance; SCOLT")
        print(f"  achieves this within {scolt_s} steps (~{llm_calls} LLM invocations).'\n")


if __name__ == "__main__":
    main()
