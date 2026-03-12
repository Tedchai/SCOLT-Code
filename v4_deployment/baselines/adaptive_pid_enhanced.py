"""
Enhanced Adaptive PID Controller with Gain Scheduling and Feedforward
- Industry-grade baseline with proper gain scheduling based on load and operating mode
- Feedforward control for improved disturbance rejection
- Multiple operating modes: transient, steady-state, startup, shutdown
- Comprehensive performance tracking and diagnostics
- Suitable for 24-hour statistical comparison studies
"""

import numpy as np
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple
import time


@dataclass
class GainScheduleConfig:
    """Configuration for gain scheduling parameters"""
    # Load-dependent gain ranges
    kp_min: float = 0.8
    kp_max: float = 4.5
    ti_min: float = 80.0
    ti_max: float = 300.0
    td_min: float = 2.0
    td_max: float = 20.0
    
    # Mode-dependent multipliers
    transient_kp_mult: float = 1.3
    transient_ti_mult: float = 0.7
    transient_td_mult: float = 1.2
    
    steady_kp_mult: float = 0.8
    steady_ti_mult: float = 1.2
    steady_td_mult: float = 0.8


@dataclass
class FeedforwardConfig:
    """Configuration for feedforward control"""
    enable: bool = True
    # Feedforward gains
    kff_setpoint: float = 0.65  # Setpoint feedforward
    kff_load: float = 0.35      # Load disturbance feedforward
    kff_disturbance: float = 0.2  # Measured disturbance feedforward
    
    # Feedforward filters
    tau_setpoint: float = 5.0   # Setpoint filter time constant
    tau_load: float = 10.0      # Load filter time constant
    dt: float = 1.0             # Time step


@dataclass
class ModeDetectionConfig:
    """Configuration for operating mode detection"""
    # Transient detection thresholds
    e_transient_thresh: float = 0.08
    de_transient_thresh: float = 0.04
    
    # Steady-state detection
    e_steady_thresh: float = 0.04
    de_steady_thresh: float = 0.02
    
    # Time constants for mode switching
    t_transient_to_steady: float = 60.0
    t_steady_to_transient: float = 10.0
    
    # Startup/shutdown detection
    t_startup: float = 300.0    # Startup period (5 minutes)
    t_shutdown: float = 600.0   # Shutdown period (10 minutes)


@dataclass
class EnhancedAdaptivePIDConfig:
    """Enhanced adaptive PID configuration"""
    # Base PID parameters
    dt: float = 1.0
    umin: float = 0.0
    umax: float = 1.0
    urate: float = 0.06
    
    # Anti-windup and saturation
    integral_clamp: float = 0.2
    derivative_filter: float = 0.1
    
    # Gain scheduling
    gain_schedule: GainScheduleConfig = field(default_factory=GainScheduleConfig)
    
    # Feedforward control
    feedforward: FeedforwardConfig = field(default_factory=FeedforwardConfig)
    
    # Mode detection
    mode_detection: ModeDetectionConfig = field(default_factory=ModeDetectionConfig)


class OperatingMode:
    """Operating mode enumeration"""
    STARTUP = "startup"
    TRANSIENT = "transient"
    STEADY_STATE = "steady_state"
    SHUTDOWN = "shutdown"


class ModeDetector:
    """Operating mode detection based on error characteristics"""
    
    def __init__(self, config: ModeDetectionConfig):
        self.c = config
        self.current_mode = OperatingMode.STEADY_STATE
        self.mode_timer = 0.0
        self.startup_timer = 0.0
        self.shutdown_timer = 0.0
        
    def update(self, error: float, error_rate: float, dt: float, 
               setpoint: float, is_startup: bool = False, is_shutdown: bool = False) -> str:
        """Update operating mode based on current conditions"""
        
        # Handle startup/shutdown modes
        if is_startup:
            self.startup_timer += dt
            if self.startup_timer < self.c.t_startup:
                self.current_mode = OperatingMode.STARTUP
                return self.current_mode
            else:
                self.startup_timer = 0.0
                
        if is_shutdown:
            self.shutdown_timer += dt
            if self.shutdown_timer < self.c.t_shutdown:
                self.current_mode = OperatingMode.SHUTDOWN
                return self.current_mode
            else:
                self.shutdown_timer = 0.0
        
        # Normal mode detection
        abs_error = abs(error)
        abs_error_rate = abs(error_rate)
        
        if self.current_mode == OperatingMode.STEADY_STATE:
            # Check for transition to transient
            if (abs_error > self.c.e_transient_thresh or 
                abs_error_rate > self.c.de_transient_thresh):
                self.mode_timer += dt
                if self.mode_timer >= self.c.t_steady_to_transient:
                    self.current_mode = OperatingMode.TRANSIENT
                    self.mode_timer = 0.0
            else:
                self.mode_timer = 0.0
                
        elif self.current_mode == OperatingMode.TRANSIENT:
            # Check for transition to steady-state
            if (abs_error < self.c.e_steady_thresh and 
                abs_error_rate < self.c.de_steady_thresh):
                self.mode_timer += dt
                if self.mode_timer >= self.c.t_transient_to_steady:
                    self.current_mode = OperatingMode.STEADY_STATE
                    self.mode_timer = 0.0
            else:
                self.mode_timer = 0.0
        
        return self.current_mode


class GainScheduler:
    """Gain scheduling based on load and operating mode"""
    
    def __init__(self, config: GainScheduleConfig):
        self.c = config
        
    def get_gains(self, load: float, mode: str) -> Tuple[float, float, float]:
        """Get scheduled gains for current load and mode"""
        load = np.clip(load, 0.0, 1.0)
        
        # Base gains as function of load (linear interpolation)
        kp_base = self.c.kp_min + (self.c.kp_max - self.c.kp_min) * load
        ti_base = self.c.ti_max - (self.c.ti_max - self.c.ti_min) * load
        td_base = self.c.td_min + (self.c.td_max - self.c.td_min) * load
        
        # Apply mode-dependent multipliers
        if mode == OperatingMode.TRANSIENT:
            kp = kp_base * self.c.transient_kp_mult
            ti = ti_base * self.c.transient_ti_mult
            td = td_base * self.c.transient_td_mult
        elif mode == OperatingMode.STEADY_STATE:
            kp = kp_base * self.c.steady_kp_mult
            ti = ti_base * self.c.steady_ti_mult
            td = td_base * self.c.steady_td_mult
        elif mode == OperatingMode.STARTUP:
            # Conservative gains for startup
            kp = kp_base * 0.6
            ti = ti_base * 1.5
            td = td_base * 0.5
        elif mode == OperatingMode.SHUTDOWN:
            # Conservative gains for shutdown
            kp = kp_base * 0.7
            ti = ti_base * 1.3
            td = td_base * 0.6
        else:
            kp, ti, td = kp_base, ti_base, td_base
        
        # Apply bounds
        kp = np.clip(kp, self.c.kp_min, self.c.kp_max)
        ti = np.clip(ti, self.c.ti_min, self.c.ti_max)
        td = np.clip(td, self.c.td_min, self.c.td_max)
        
        return kp, ti, td


class FeedforwardController:
    """Feedforward control for improved disturbance rejection"""
    
    def __init__(self, config: FeedforwardConfig):
        self.c = config
        self.ff_setpoint = 0.0
        self.ff_load = 0.0
        self.ff_disturbance = 0.0
        
        # Filter states
        self.sp_filter_state = 0.0
        self.load_filter_state = 0.0
        
    def update(self, setpoint: float, load: float, measured_disturbance: float = 0.0) -> float:
        """Update feedforward signals"""
        if not self.c.enable:
            return 0.0
            
        # Filter setpoint feedforward
        alpha_sp = self.c.dt / (self.c.tau_setpoint + self.c.dt)
        self.sp_filter_state += alpha_sp * (setpoint - self.sp_filter_state)
        
        # Filter load feedforward
        alpha_load = self.c.dt / (self.c.tau_load + self.c.dt)
        self.load_filter_state += alpha_load * (load - self.load_filter_state)
        
        # Calculate feedforward signals
        self.ff_setpoint = self.c.kff_setpoint * self.sp_filter_state
        self.ff_load = self.c.kff_load * self.load_filter_state
        self.ff_disturbance = self.c.kff_disturbance * measured_disturbance
        
        return self.ff_setpoint + self.ff_load + self.ff_disturbance


class EnhancedAdaptivePID:
    """Enhanced Adaptive PID Controller with gain scheduling and feedforward"""
    
    def __init__(self, config: EnhancedAdaptivePIDConfig):
        self.c = config
        
        # Initialize components
        self.mode_detector = ModeDetector(config.mode_detection)
        self.gain_scheduler = GainScheduler(config.gain_schedule)
        self.feedforward = FeedforwardController(config.feedforward)
        
        # PID states
        self.kp = 2.0
        self.ti = 180.0
        self.td = 10.0
        
        self.integral = 0.0
        self.error_prev = 0.0
        self.derivative_filter_state = 0.0
        
        self.output = 0.5
        self.output_prev = 0.5
        
        # Performance tracking
        self.performance_stats = {
            'mode_changes': 0,
            'gain_updates': 0,
            'saturation_count': 0,
            'windup_count': 0,
            'total_time': 0.0
        }
        
        self.mode_history = []
        self.gain_history = []
        
    def step(self, setpoint: float, process_value: float, load: float = 0.5, 
             measured_disturbance: float = 0.0, dt: Optional[float] = None) -> float:
        """Compute control output for one time step"""
        start_time = time.time()
        
        if dt is None:
            dt = self.c.dt
            
        # Calculate error and error rate
        error = setpoint - process_value
        error_rate = (error - self.error_prev) / dt
        
        # Detect operating mode
        old_mode = self.mode_detector.current_mode
        mode = self.mode_detector.update(error, error_rate, dt, setpoint)
        
        if mode != old_mode:
            self.performance_stats['mode_changes'] += 1
            
        # Get scheduled gains
        old_gains = (self.kp, self.ti, self.td)
        self.kp, self.ti, self.td = self.gain_scheduler.get_gains(load, mode)
        
        if (self.kp, self.ti, self.td) != old_gains:
            self.performance_stats['gain_updates'] += 1
            
        # Update feedforward
        ff_signal = self.feedforward.update(setpoint, load, measured_disturbance)
        
        # PID calculation
        # Proportional term
        p_term = self.kp * error
        
        # Integral term with anti-windup
        integral_term = self.kp / max(self.ti, 1.0) * error * dt
        
        # Apply integral clamping
        if abs(error) > self.c.integral_clamp:
            integral_term = 0.0
            self.performance_stats['windup_count'] += 1
            
        self.integral += integral_term
        
        # Derivative term with filtering
        derivative_raw = error_rate
        alpha = dt / (self.c.derivative_filter + dt)
        self.derivative_filter_state += alpha * (derivative_raw - self.derivative_filter_state)
        d_term = self.kp * self.td * self.derivative_filter_state
        
        # Combine PID terms
        pid_output = p_term + self.integral + d_term
        
        # Add feedforward
        total_output = pid_output + ff_signal
        
        # Apply output saturation
        output_saturated = np.clip(total_output, self.c.umin, self.c.umax)
        
        if total_output != output_saturated:
            self.performance_stats['saturation_count'] += 1
            
        # Apply rate limiting
        max_rate = self.c.urate * dt
        output_change = output_saturated - self.output_prev
        if abs(output_change) > max_rate:
            output_saturated = self.output_prev + np.sign(output_change) * max_rate
            
        # Update states
        self.output_prev = self.output
        self.output = output_saturated
        self.error_prev = error
        
        # Store history for analysis
        self.mode_history.append(mode)
        self.gain_history.append((self.kp, self.ti, self.td))
        
        # Update performance stats
        self.performance_stats['total_time'] += time.time() - start_time
        
        return self.output
    
    def get_performance_stats(self) -> Dict:
        """Get comprehensive performance statistics"""
        stats = self.performance_stats.copy()
        
        # Add mode distribution
        if self.mode_history:
            mode_counts = {}
            for mode in self.mode_history:
                mode_counts[mode] = mode_counts.get(mode, 0) + 1
            stats['mode_distribution'] = mode_counts
            
        # Add gain statistics
        if self.gain_history:
            kp_values = [g[0] for g in self.gain_history]
            ti_values = [g[1] for g in self.gain_history]
            td_values = [g[2] for g in self.gain_history]
            
            stats['gain_statistics'] = {
                'kp_mean': np.mean(kp_values),
                'kp_std': np.std(kp_values),
                'ti_mean': np.mean(ti_values),
                'ti_std': np.std(ti_values),
                'td_mean': np.mean(td_values),
                'td_std': np.std(td_values)
            }
            
        return stats
    
    def reset(self):
        """Reset controller state"""
        self.integral = 0.0
        self.error_prev = 0.0
        self.derivative_filter_state = 0.0
        self.output = 0.5
        self.output_prev = 0.5
        
        self.mode_history.clear()
        self.gain_history.clear()
        
        self.performance_stats = {
            'mode_changes': 0,
            'gain_updates': 0,
            'saturation_count': 0,
            'windup_count': 0,
            'total_time': 0.0
        }


# Factory function for default configuration
def make_enhanced_adaptive_pid() -> EnhancedAdaptivePID:
    """Create enhanced adaptive PID with default configuration"""
    config = EnhancedAdaptivePIDConfig()
    return EnhancedAdaptivePID(config)
