"""
Simple plant model for controller comparison.
SOPDT (second-order plus dead time) style, same as used in MPC/baselines.
Deterministic or with optional noise for robustness tests.
"""

import numpy as np


class ComparisonPlant:
    """Plant model for fair comparison: same dynamics for all controllers."""

    def __init__(
        self,
        k: float = 1.0,
        tau1: float = 80.0,
        tau2: float = 40.0,
        theta: float = 6.0,
        dt: float = 1.0,
        noise_std: float = 0.0,
        seed: int = None,
    ):
        self.k = k
        self.tau1 = tau1
        self.tau2 = tau2
        self.theta = theta
        self.dt = dt
        self.noise_std = noise_std
        self._rng = np.random.default_rng(seed)

        self.x1 = 0.5
        self.x2 = 0.5
        self.y = 0.5
        delay_steps = max(0, int(round(theta / dt)))
        self._u_buffer = [0.5] * delay_steps if delay_steps > 0 else []

    def step(self, u: float) -> float:
        """One simulation step. u in [0,1], returns process value y."""
        u = np.clip(u, 0.0, 1.0)
        if len(self._u_buffer) == 0:
            u_delayed = u
        else:
            self._u_buffer.append(u)
            u_delayed = self._u_buffer.pop(0)

        self.x1 += self.dt * (self.k * u_delayed - self.x1) / self.tau1
        self.x2 += self.dt * (self.x1 - self.x2) / self.tau2

        y = self.x2
        if self.noise_std > 0:
            y += self._rng.normal(0, self.noise_std)
        self.y = np.clip(y, 0.0, 1.2)
        return float(self.y)

    def reset(self, y0: float = 0.5):
        """Reset to initial condition."""
        self.x1 = y0
        self.x2 = y0
        self.y = y0
        n = len(self._u_buffer)
        self._u_buffer = [float(np.clip(y0, 0.0, 1.0))] * n if n > 0 else []
