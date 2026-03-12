"""
Rule-based baseline controller (minimal compute).
Designed to align with parameter bands and logic from PID参数整定.xls:
- Tiered deadbands and output levels (hold / moderate / full) for fair comparison.
- No optimization, no learning; same step(setpoint, process_value, ...) as other controllers.
"""

import time
import numpy as np
from dataclasses import dataclass
from typing import Dict, Optional


@dataclass
class RuleBasedConfig:
    """Configuration for rule-based controller (tunable to match PID参数整定.xls bands)."""
    dt: float = 1.0
    umin: float = 0.0
    umax: float = 1.0
    # Inner deadband: no action if |error| <= deadband
    deadband: float = 0.03
    # Outer band: |error| > deadband_large -> full heating/cooling
    deadband_large: float = 0.12
    # Output levels (heating = process_value below setpoint)
    u_hold: float = 0.5
    u_heat_moderate: float = 0.62   # small positive error
    u_heat_full: float = 0.78
    u_cool_moderate: float = 0.38
    u_cool_full: float = 0.22
    # Rate limit (max change per step)
    rate_limit: float = 0.08


class RuleBasedController:
    """
    Rule-based controller with tiered bands (aligned with PID参数整定.xls logic).
    - |error| <= deadband -> hold
    - deadband < |error| <= deadband_large -> moderate heat/cool
    - |error| > deadband_large -> full heat/cool
    """

    def __init__(self, config: Optional[RuleBasedConfig] = None):
        self.c = config or RuleBasedConfig()
        self.output = self.c.u_hold
        self.output_prev = self.c.u_hold
        self.performance_stats = {
            "total_steps": 0,
            "total_time": 0.0,
        }

    def step(
        self,
        setpoint: float,
        process_value: float,
        load: float = 0.5,
        measured_disturbance: float = 0.0,
    ) -> float:
        """Compute control output for one time step (rule-based tiers only)."""
        start_time = time.perf_counter()

        error = setpoint - process_value
        abs_err = abs(error)

        if abs_err <= self.c.deadband:
            u_desired = self.c.u_hold
        elif error > 0:
            # Heating: process_value below setpoint
            u_desired = self.c.u_heat_full if abs_err > self.c.deadband_large else self.c.u_heat_moderate
        else:
            # Cooling: process_value above setpoint
            u_desired = self.c.u_cool_full if abs_err > self.c.deadband_large else self.c.u_cool_moderate

        u_desired = np.clip(u_desired, self.c.umin, self.c.umax)

        max_change = self.c.rate_limit * self.c.dt
        delta = np.clip(u_desired - self.output_prev, -max_change, max_change)
        self.output = float(np.clip(self.output_prev + delta, self.c.umin, self.c.umax))
        self.output_prev = self.output

        self.performance_stats["total_steps"] += 1
        self.performance_stats["total_time"] += time.perf_counter() - start_time

        return self.output

    def get_performance_stats(self) -> Dict:
        """Return stats for comparison (latency, etc.)."""
        stats = self.performance_stats.copy()
        if stats["total_steps"] > 0:
            stats["avg_step_time_ms"] = (
                stats["total_time"] / stats["total_steps"]
            ) * 1000
        return stats
