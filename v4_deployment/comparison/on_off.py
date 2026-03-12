"""
On-Off controller: the most basic baseline (two levels only).
- If error > 0 (process_value below setpoint): u = u_max (heat).
- If error <= 0: u = u_min (cool).
No deadband, no PID, no tiers. Distinct from Rule-based (which has deadband and optional tiers)
and PID+Fuzzy (which has continuous PID + fuzzy tuning).
"""

import time
import numpy as np
from dataclasses import dataclass
from typing import Dict


@dataclass
class OnOffConfig:
    dt: float = 1.0
    umin: float = 0.2
    umax: float = 0.8
    rate_limit: float = 0.1


class OnOffController:
    """On-Off: u = u_max if setpoint > process_value else u_min."""

    def __init__(self, config: OnOffConfig = None):
        self.c = config or OnOffConfig()
        self.output = (self.c.umin + self.c.umax) / 2
        self.output_prev = self.output
        self.performance_stats = {"total_steps": 0, "total_time": 0.0}

    def step(
        self,
        setpoint: float,
        process_value: float,
        load: float = 0.5,
        measured_disturbance: float = 0.0,
    ) -> float:
        start_time = time.perf_counter()
        error = setpoint - process_value
        u_desired = self.c.umax if error > 0 else self.c.umin
        delta = np.clip(u_desired - self.output_prev, -self.c.rate_limit * self.c.dt, self.c.rate_limit * self.c.dt)
        self.output = float(np.clip(self.output_prev + delta, self.c.umin, self.c.umax))
        self.output_prev = self.output
        self.performance_stats["total_steps"] += 1
        self.performance_stats["total_time"] += time.perf_counter() - start_time
        return self.output

    def get_performance_stats(self) -> Dict:
        stats = self.performance_stats.copy()
        if stats["total_steps"] > 0:
            stats["avg_step_time_ms"] = (stats["total_time"] / stats["total_steps"]) * 1000
        return stats
