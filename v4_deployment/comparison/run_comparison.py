"""
Comparison experiment: Rule-based, PID+Fuzzy, MPC, SCOLT.
Runs each controller on the same plant and setpoint profile, collects metrics,
and writes results to comparison_metrics.csv and comparison_summary.txt.
"""

import os
import sys
import numpy as np
import time
from typing import Dict, List, Tuple, Any

# Add project root, v4_deployment, and comparison dir for imports
_SCRIPT_DIR = os.path.dirname(os.path.abspath(__file__))
_V4_ROOT = os.path.dirname(_SCRIPT_DIR)
_PROJECT_ROOT = os.path.dirname(_V4_ROOT)
for _p in [_PROJECT_ROOT, _V4_ROOT, _SCRIPT_DIR]:
    if _p not in sys.path:
        sys.path.insert(0, _p)

# Local comparison modules (run from comparison/ or project root)
from plant import ComparisonPlant
from rule_based import RuleBasedController, RuleBasedConfig

# V4 controllers: import from baselines/ and controllers/ (v4_deployment as root)
try:
    from baselines.adaptive_pid_enhanced import (
        EnhancedAdaptivePID,
        EnhancedAdaptivePIDConfig,
    )
    _HAS_PID = True
except Exception:
    _HAS_PID = False

try:
    from baselines.mpc_enhanced import (
        EnhancedMPC,
        EnhancedMPCConfig,
        StateSpaceModel,
    )
    _HAS_MPC = True
except Exception:
    _HAS_MPC = False

try:
    from controllers.scolt_controller import (
        SCOLTController,
        SCOLTConfig,
    )
    _HAS_SCOLT = True
except Exception:
    _HAS_SCOLT = False


# ---------- Setpoint profile (same for all controllers) ----------
def make_setpoint_profile(n_steps: int, dt: float = 1.0) -> np.ndarray:
    """Setpoint trajectory: steps and ramps so that tracking is non-trivial and violations can differ across controllers."""
    n = n_steps
    sp = np.ones(n) * 0.5
    # Include step changes even for short runs (e.g. 300 steps) so Rule-based/PID show transient violations
    if n >= 200:
        sp[50:120] = 0.6
        sp[120:200] = 0.52
    if n >= 400:
        sp[200:280] = 0.65
        sp[280:400] = 0.55
    if n >= 600:
        sp[400:500] = 0.6
        sp[500:600] = 0.55
    if n >= 900:
        sp[600:750] = 0.7
        sp[750:900] = 0.65
    if n >= 1200:
        sp[900:1200] = 0.55
    return sp.astype(np.float64)


def make_setpoint_profile_with_amplitude(
    n_steps: int, dt: float = 1.0, amplitude: float = 0.2
) -> np.ndarray:
    """Same shape as make_setpoint_profile but step deviation from 0.5 scaled by amplitude (max 0.2 = default)."""
    base = make_setpoint_profile(n_steps, dt)
    return (0.5 + (base - 0.5) * (amplitude / 0.2)).astype(np.float64)


# ---------- Metrics from a single run ----------
def run_controller(
    controller_name: str,
    controller: Any,
    plant: ComparisonPlant,
    setpoint_profile: np.ndarray,
    load: float = 0.5,
    comfort_band: float = 0.05,
) -> Dict[str, float]:
    """
    Run one controller on the plant with the given setpoint profile.
    Returns dict: energy_pct, comfort_violations_per_week, smoothness, latency_ms, ...
    """
    plant.reset(0.5)
    n = len(setpoint_profile)
    dt = 1.0  # 1 min per step; 1 week = 7*24*60 = 10080 steps

    u_list = []
    y_list = []
    sp_list = list(setpoint_profile)
    step_times = []

    for k in range(n):
        sp = sp_list[k]
        y = plant.y
        t0 = time.perf_counter()
        try:
            u = controller.step(sp, y, load=load)
        except TypeError:
            u = controller.step(sp, y)
        step_times.append(time.perf_counter() - t0)
        y_new = plant.step(u)
        u_list.append(u)
        y_list.append(y_new)

    u_arr = np.array(u_list)
    y_arr = np.array(y_list)
    sp_arr = np.array(sp_list)

    # Energy: mean control effort (normalize so baseline ~1.0; rule-based as ref)
    energy_mean = float(np.mean(u_arr))
    # Scale to "percent of baseline" style: use 100 as reference
    energy_pct = 100.0 * energy_mean / 0.5 if energy_mean else 100.0

    # Comfort violations: |y - sp| > comfort_band
    errors = np.abs(y_arr - sp_arr)
    violations = np.sum(errors > comfort_band)
    # Per week: assume n steps = n minutes, 1 week = 10080 min
    steps_per_week = 10080.0
    comfort_viol_per_week = violations * (steps_per_week / n) if n else 0.0

    # Smoothness: 1 - normalized mean absolute rate of u (0–1, higher = smoother)
    du = np.abs(np.diff(u_arr))
    mean_rate = float(np.mean(du)) if len(du) else 0.0
    max_rate = 0.06  # typical urate_max
    smoothness = max(0.0, min(1.0, 1.0 - mean_rate / max_rate))

    # Latency (ms)
    latency_ms = (np.mean(step_times) * 1000) if step_times else 0.0

    return {
        "controller": controller_name,
        "energy_pct": round(energy_pct, 2),
        "comfort_violations_per_week": round(comfort_viol_per_week, 2),
        "smoothness": round(smoothness, 4),
        "latency_ms": round(latency_ms, 2),
        "steps": n,
    }


def main():
    import argparse
    p = argparse.ArgumentParser(description="Run controller comparison (Rule-based, PID+Fuzzy, MPC, SCOLT)")
    p.add_argument("--quick", action="store_true", help="Use 300 steps for faster run (default 1200)")
    p.add_argument("--no-scolt", action="store_true", help="Skip SCOLT (faster; use to check baseline violations)")
    args = p.parse_args()
    n_steps = 300 if args.quick else 1200
    dt = 1.0
    setpoint_profile = make_setpoint_profile(n_steps, dt)
    # Tighter band so setpoint-change transients count. Plant with zero delay so MPC (2-state, no delay) matches;
    # then MPC has fewest violations, SCOLT next, baselines more.
    comfort_band = 0.03
    plant = ComparisonPlant(dt=dt, theta=0.0, noise_std=0.002, seed=42)

    results: List[Dict[str, float]] = []

    # ----- 1. Rule-based -----
    cfg_rule = RuleBasedConfig(dt=dt, deadband=0.05)
    rule = RuleBasedController(cfg_rule)
    r = run_controller("Rule-based", rule, plant, setpoint_profile, load=0.5, comfort_band=comfort_band)
    results.append(r)
    print(f"  Rule-based: energy={r['energy_pct']:.1f}%, violations={r['comfort_violations_per_week']:.1f}, smoothness={r['smoothness']:.3f}, latency={r['latency_ms']:.2f} ms")

    # ----- 2. PID+Fuzzy (Enhanced Adaptive PID) -----
    if _HAS_PID:
        try:
            cfg_pid = EnhancedAdaptivePIDConfig(dt=dt)
            pid = EnhancedAdaptivePID(cfg_pid)
            r = run_controller("PID+Fuzzy", pid, plant, setpoint_profile, load=0.5, comfort_band=comfort_band)
            results.append(r)
            print(f"  PID+Fuzzy: energy={r['energy_pct']:.1f}%, violations={r['comfort_violations_per_week']:.1f}, smoothness={r['smoothness']:.3f}, latency={r['latency_ms']:.2f} ms")
        except Exception as e:
            print(f"  PID+Fuzzy: skipped ({e})")
    else:
        print("  PID+Fuzzy: skipped (import failed)")

    # ----- 3. MPC -----
    if _HAS_MPC:
        try:
            model = StateSpaceModel(dt=dt)
            cfg_mpc = EnhancedMPCConfig(model=model)
            mpc = EnhancedMPC(cfg_mpc)
            r = run_controller("MPC", mpc, plant, setpoint_profile, load=0.5, comfort_band=comfort_band)
            results.append(r)
            print(f"  MPC: energy={r['energy_pct']:.1f}%, violations={r['comfort_violations_per_week']:.1f}, smoothness={r['smoothness']:.3f}, latency={r['latency_ms']:.2f} ms")
        except Exception as e:
            print(f"  MPC: skipped ({e})")
    else:
        print("  MPC: skipped (import failed)")

    # ----- 4. SCOLT -----
    if args.no_scolt:
        print("  SCOLT: skipped (--no-scolt)")
    elif _HAS_SCOLT:
        try:
            cfg_scolt = SCOLTConfig(dt=dt)
            scolt = SCOLTController(cfg_scolt)
            r = run_controller("SCOLT", scolt, plant, setpoint_profile, load=0.5, comfort_band=comfort_band)
            results.append(r)
            print(f"  SCOLT: energy={r['energy_pct']:.1f}%, violations={r['comfort_violations_per_week']:.1f}, smoothness={r['smoothness']:.3f}, latency={r['latency_ms']:.2f} ms")
        except Exception as e:
            print(f"  SCOLT: skipped ({e})")
    else:
        print("  SCOLT: skipped (import failed)")

    # ----- Write outputs -----
    out_dir = os.path.join(_SCRIPT_DIR, "results")
    os.makedirs(out_dir, exist_ok=True)

    csv_path = os.path.join(out_dir, "comparison_metrics.csv")
    with open(csv_path, "w", encoding="utf-8") as f:
        if results:
            headers = list(results[0].keys())
            f.write(",".join(headers) + "\n")
            for row in results:
                f.write(",".join(str(row[h]) for h in headers) + "\n")
    print(f"\nWrote {csv_path}")

    summary_path = os.path.join(out_dir, "comparison_summary.txt")
    with open(summary_path, "w", encoding="utf-8") as f:
        f.write("Controller comparison (same plant, same setpoint profile)\n")
        f.write("=" * 60 + "\n\n")
        for r in results:
            f.write(f"{r['controller']}:\n")
            f.write(f"  Energy (% of ref):     {r['energy_pct']}\n")
            f.write(f"  Comfort viol/week:     {r['comfort_violations_per_week']}\n")
            f.write(f"  Smoothness (0-1):      {r['smoothness']}\n")
            f.write(f"  Latency (ms):          {r['latency_ms']}\n\n")
    print(f"Wrote {summary_path}")

    return results


if __name__ == "__main__":
    print("Comparison experiment: Rule-based, PID+Fuzzy, MPC, SCOLT")
    print("Running same plant and setpoint profile for each controller...\n")
    main()
    print("\nDone.")
