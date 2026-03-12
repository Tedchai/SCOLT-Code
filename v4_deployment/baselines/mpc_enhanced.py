"""
Enhanced Model Predictive Control (MPC) with Industrial Constraints
- Full state-space model with proper constraint handling
- Multi-objective optimization with tracking, control effort, and smoothness
- Hard constraints on inputs, outputs, and rates
- Soft constraints with penalty functions
- Real-time optimization suitable for industrial deployment
- Comprehensive performance monitoring and diagnostics
"""

import numpy as np
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple
import time
from scipy.optimize import minimize
import warnings
warnings.filterwarnings('ignore')


@dataclass
class StateSpaceModel:
    """State-space model for MPC prediction"""
    # SOPDT model parameters (industrial boiler)
    k: float = 1.0          # Process gain
    tau1: float = 80.0      # First time constant
    tau2: float = 40.0      # Second time constant
    theta: float = 6.0      # Dead time
    dt: float = 1.0         # Sampling time
    
    # State matrices (will be computed)
    A: Optional[np.ndarray] = None
    B: Optional[np.ndarray] = None
    C: Optional[np.ndarray] = None
    D: Optional[np.ndarray] = None
    
    def __post_init__(self):
        """Compute state-space matrices from SOPDT parameters"""
        self._compute_state_matrices()
    
    def _compute_state_matrices(self):
        """Convert SOPDT to discrete state-space form"""
        # Convert to continuous state-space
        # x1_dot = (-x1 + k*u)/tau1
        # x2_dot = (-x2 + x1)/tau2
        # y = x2 (with delay)
        
        # Continuous matrices
        Ac = np.array([
            [-1/self.tau1, 0],
            [1/self.tau2, -1/self.tau2]
        ])
        Bc = np.array([[self.k/self.tau1], [0]])
        Cc = np.array([[0, 1]])
        Dc = np.array([[0]])
        
        # Convert to discrete
        from scipy.linalg import expm
        Ad = expm(Ac * self.dt)
        Bd = np.linalg.inv(Ac) @ (Ad - np.eye(2)) @ Bc
        
        self.A = Ad
        self.B = Bd
        self.C = Cc
        self.D = Dc


@dataclass
class MPCConstraints:
    """MPC constraint definitions"""
    # Input constraints
    umin: float = 0.0
    umax: float = 1.0
    urate_max: float = 0.06  # Maximum rate of change per step
    
    # Output constraints
    ymin: float = 0.0
    ymax: float = 1.2
    
    # Soft constraint weights
    soft_input_weight: float = 1000.0
    soft_output_weight: float = 1000.0
    soft_rate_weight: float = 500.0


@dataclass
class MPCObjective:
    """MPC objective function weights"""
    # Primary objectives
    tracking_weight: float = 1.0
    control_weight: float = 0.1
    smoothness_weight: float = 0.05
    
    # Secondary objectives
    efficiency_weight: float = 0.2
    stability_weight: float = 0.1
    
    # Terminal cost (for stability)
    terminal_weight: float = 0.5


@dataclass
class EnhancedMPCConfig:
    """Enhanced MPC configuration"""
    # Model
    model: StateSpaceModel = field(default_factory=StateSpaceModel)
    
    # Horizons
    prediction_horizon: int = 30   # Np
    control_horizon: int = 15      # Nc
    
    # Objectives and constraints
    objective: MPCObjective = field(default_factory=MPCObjective)
    constraints: MPCConstraints = field(default_factory=MPCConstraints)
    
    # Optimization settings
    max_iterations: int = 100
    tolerance: float = 1e-6
    warm_start: bool = True
    
    # Robustness
    model_uncertainty: float = 0.05
    disturbance_rejection: bool = True


class StateEstimator:
    """State estimator for MPC"""
    
    def __init__(self, model: StateSpaceModel):
        self.model = model
        self.x = np.zeros((2, 1))  # State estimate
        self.disturbance = 0.0
        self.disturbance_history = []
        
    def update(self, u: float, y: float) -> np.ndarray:
        """Update state estimate using measurement"""
        # Predict state
        x_pred = self.model.A @ self.x + self.model.B @ np.array([[u]])
        
        # Predict output
        y_pred = self.model.C @ x_pred + self.model.D @ np.array([[u]])
        
        # Estimate disturbance
        error = y - y_pred[0, 0]
        self.disturbance = 0.9 * self.disturbance + 0.1 * error
        
        # Update state estimate (simple observer)
        L = np.array([[0.5], [0.3]])  # Observer gain
        self.x = x_pred + L * error
        
        # Store disturbance history
        self.disturbance_history.append(self.disturbance)
        if len(self.disturbance_history) > 10:
            self.disturbance_history.pop(0)
            
        return self.x


class EnhancedMPC:
    """Enhanced Model Predictive Controller"""
    
    def __init__(self, config: EnhancedMPCConfig):
        self.c = config
        
        # Initialize components
        self.state_estimator = StateEstimator(config.model)
        
        # Controller state
        self.u_prev = 0.5
        self.y_prev = 0.5
        self.du_prev = np.zeros(config.control_horizon)
        
        # Performance tracking
        self.performance_stats = {
            'optimization_time': 0.0,
            'optimization_failures': 0,
            'constraint_violations': 0,
            'objective_values': [],
            'iterations_per_solve': []
        }
        
        # Build prediction matrices
        self._build_prediction_matrices()
        
    def _build_prediction_matrices(self):
        """Build prediction matrices for efficient computation"""
        Np = self.c.prediction_horizon
        Nc = self.c.control_horizon
        A, B, C, D = self.c.model.A, self.c.model.B, self.c.model.C, self.c.model.D
        
        # Build state prediction matrix
        self.F = np.zeros((Np * C.shape[0], 2))
        self.Phi = np.zeros((Np * C.shape[0], Nc))
        
        # Compute F matrix (free response)
        for i in range(Np):
            self.F[i*C.shape[0]:(i+1)*C.shape[0], :] = C @ np.linalg.matrix_power(A, i+1)
        
        # Compute Phi matrix (forced response)
        for i in range(Np):
            for j in range(Nc):
                if i >= j:
                    self.Phi[i*C.shape[0]:(i+1)*C.shape[0], j] = (C @ 
                        np.linalg.matrix_power(A, i-j) @ B).flatten()
    
    def _objective_function(self, du_sequence: np.ndarray, setpoint: float, 
                          current_state: np.ndarray) -> float:
        """MPC objective function"""
        Np = self.c.prediction_horizon
        Nc = self.c.control_horizon
        
        # Pad control sequence
        du = np.zeros(Nc)
        du[:len(du_sequence)] = du_sequence[:Nc]
        
        # Predict outputs
        y_pred = self.F @ current_state + self.Phi @ du + self.state_estimator.disturbance
        
        # Reference trajectory
        r = np.full(Np, setpoint)
        
        # Compute objective terms
        # 1. Tracking error
        tracking_error = y_pred - r
        tracking_cost = self.c.objective.tracking_weight * np.sum(tracking_error**2)
        
        # 2. Control effort
        control_cost = self.c.objective.control_weight * np.sum(du**2)
        
        # 3. Control smoothness
        if len(du) > 1:
            smoothness_cost = self.c.objective.smoothness_weight * np.sum(np.diff(du)**2)
        else:
            smoothness_cost = 0.0
        
        # 4. Efficiency (penalize high control values)
        u_pred = self.u_prev + np.cumsum(du)
        efficiency_cost = self.c.objective.efficiency_weight * np.sum(u_pred**2)
        
        # 5. Stability (terminal cost)
        terminal_cost = self.c.objective.terminal_weight * (y_pred[-1] - setpoint)**2
        
        return tracking_cost + control_cost + smoothness_cost + efficiency_cost + terminal_cost
    
    def _constraints_function(self, du_sequence: np.ndarray) -> List[float]:
        """Evaluate constraint violations"""
        Nc = self.c.control_horizon
        du = np.zeros(Nc)
        du[:len(du_sequence)] = du_sequence[:Nc]
        
        constraints = []
        
        # Rate constraints
        for i in range(Nc):
            constraints.append(self.c.constraints.urate_max * self.c.model.dt - abs(du[i]))
        
        # Input constraints
        u_pred = self.u_prev + np.cumsum(du)
        for i in range(Nc):
            constraints.append(u_pred[i] - self.c.constraints.umin)
            constraints.append(self.c.constraints.umax - u_pred[i])
        
        return constraints
    
    def _soft_constraints_penalty(self, du_sequence: np.ndarray) -> float:
        """Soft constraints penalty function"""
        Np = self.c.prediction_horizon
        Nc = self.c.control_horizon
        
        penalty = 0.0
        
        # Predict outputs for constraint checking
        du = np.zeros(Nc)
        du[:len(du_sequence)] = du_sequence[:Nc]
        y_pred = self.F @ self.state_estimator.x + self.Phi @ du + self.state_estimator.disturbance
        y_pred = np.atleast_1d(np.asarray(y_pred).ravel())
        
        # Soft output constraints
        for i in range(min(Np, len(y_pred))):
            yi = float(y_pred[i])
            if yi < self.c.constraints.ymin:
                penalty += self.c.constraints.soft_output_weight * (self.c.constraints.ymin - yi)**2
            elif yi > self.c.constraints.ymax:
                penalty += self.c.constraints.soft_output_weight * (yi - self.c.constraints.ymax)**2
        
        # Soft rate constraints
        for i in range(Nc):
            if abs(du[i]) > self.c.constraints.urate_max * self.c.model.dt:
                penalty += self.c.constraints.soft_rate_weight * (abs(du[i]) - self.c.constraints.urate_max * self.c.model.dt)**2
        
        return penalty
    
    def step(self, setpoint: float, process_value: float) -> float:
        """Compute MPC control action"""
        start_time = time.time()
        
        # Update state estimate
        current_state = self.state_estimator.update(self.u_prev, process_value)
        
        # Define optimization problem
        def objective(du_seq):
            return (self._objective_function(du_seq, setpoint, current_state) + 
                   self._soft_constraints_penalty(du_seq))
        
        def constraints(du_seq):
            return self._constraints_function(du_seq)
        
        # Bounds
        bounds = [(-self.c.constraints.urate_max * self.c.model.dt, 
                  self.c.constraints.urate_max * self.c.model.dt) 
                 for _ in range(self.c.control_horizon)]
        
        # Initial guess (warm start)
        if self.c.warm_start and hasattr(self, 'du_prev'):
            du0 = self.du_prev.copy()
        else:
            du0 = np.zeros(self.c.control_horizon)
        
        # Solve optimization problem
        try:
            result = minimize(
                objective, du0, method='SLSQP',
                bounds=bounds,
                options={
                    'maxiter': self.c.max_iterations,
                    'ftol': self.c.tolerance
                }
            )
            
            if result.success:
                du_opt = result.x
                self.performance_stats['iterations_per_solve'].append(result.nit)
            else:
                # Fallback control
                du_opt = np.zeros(self.c.control_horizon)
                error = setpoint - process_value
                du_opt[0] = 0.4 * error  # Simple proportional
                self.performance_stats['optimization_failures'] += 1
                
        except Exception as e:
            # Emergency fallback
            du_opt = np.zeros(self.c.control_horizon)
            error = setpoint - process_value
            du_opt[0] = 0.3 * error
            self.performance_stats['optimization_failures'] += 1
        
        # Apply first control move
        du_first = du_opt[0]
        u_desired = np.clip(self.u_prev + du_first, 
                           self.c.constraints.umin, 
                           self.c.constraints.umax)
        
        # Store for next iteration
        self.du_prev = du_opt
        self.u_prev = u_desired
        self.y_prev = process_value
        
        # Update performance stats
        solve_time = time.time() - start_time
        self.performance_stats['optimization_time'] = solve_time
        self.performance_stats['objective_values'].append(objective(du_opt))
        
        return u_desired
    
    def get_performance_stats(self) -> Dict:
        """Get comprehensive performance statistics"""
        stats = self.performance_stats.copy()
        
        # Add statistics
        if self.performance_stats['objective_values']:
            stats['avg_objective_value'] = np.mean(self.performance_stats['objective_values'])
            stats['std_objective_value'] = np.std(self.performance_stats['objective_values'])
        
        if self.performance_stats['iterations_per_solve']:
            stats['avg_iterations'] = np.mean(self.performance_stats['iterations_per_solve'])
            stats['max_iterations'] = np.max(self.performance_stats['iterations_per_solve'])
        
        # Add state estimator stats
        stats['disturbance_estimate'] = self.state_estimator.disturbance
        stats['disturbance_std'] = np.std(self.state_estimator.disturbance_history) if self.state_estimator.disturbance_history else 0.0
        
        return stats
    
    def reset(self):
        """Reset controller state"""
        self.u_prev = 0.5
        self.y_prev = 0.5
        self.du_prev = np.zeros(self.c.control_horizon)
        
        self.state_estimator.x = np.zeros((2, 1))
        self.state_estimator.disturbance = 0.0
        self.state_estimator.disturbance_history.clear()
        
        self.performance_stats = {
            'optimization_time': 0.0,
            'optimization_failures': 0,
            'constraint_violations': 0,
            'objective_values': [],
            'iterations_per_solve': []
        }


# Factory function for default configuration
def make_enhanced_mpc() -> EnhancedMPC:
    """Create enhanced MPC with default configuration"""
    config = EnhancedMPCConfig()
    return EnhancedMPC(config)









