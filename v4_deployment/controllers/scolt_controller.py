"""
SCOLT (Semantic Control with Large Language Models) Controller
- LLM-based adaptive control with semantic reasoning
- Real-time parameter tuning based on process understanding
- Safety layers and constraint enforcement
- Performance monitoring and diagnostics
- Integration with building-scale HVAC systems
"""

import numpy as np
import time
import json
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple, Any
import threading
import queue
from datetime import datetime
import logging

# For LLM integration (placeholder - would use actual LLM API)
try:
    import openai
    LLM_AVAILABLE = True
except ImportError:
    LLM_AVAILABLE = False
    print("Warning: OpenAI not available. Using simulated LLM responses.")


@dataclass
class SCOLTConfig:
    """Configuration for SCOLT controller"""
    # LLM settings
    llm_model: str = "gpt-4"  # or "claude-3" or "local-tinyllama"
    llm_temperature: float = 0.1
    max_tokens: int = 150
    
    # Control parameters
    dt: float = 1.0
    umin: float = 0.0
    umax: float = 1.0
    urate_max: float = 0.06
    
    # Safety constraints
    safety_layers_enabled: bool = True
    max_overshoot: float = 0.15
    max_settling_time: float = 300.0
    
    # Semantic reasoning
    context_window: int = 50  # Number of past measurements to consider
    reasoning_frequency: int = 10  # Update gains every N steps
    uncertainty_threshold: float = 0.1
    
    # Performance monitoring
    enable_diagnostics: bool = True
    log_level: str = "INFO"


@dataclass
class ProcessContext:
    """Context information for semantic reasoning"""
    # Current state
    setpoint: float
    process_value: float
    control_output: float
    error: float
    error_rate: float
    
    # Historical data
    recent_errors: List[float]
    recent_outputs: List[float]
    recent_setpoints: List[float]
    
    # Process characteristics
    load_level: float
    operating_mode: str  # startup, normal, transient, shutdown
    disturbance_level: float
    
    # Performance metrics
    current_iae: float
    current_overshoot: float
    stability_indicator: float
    overshoot: float


@dataclass
class LLMResponse:
    """LLM response for control parameter adjustment"""
    reasoning: str
    recommended_kp: float
    recommended_ki: float
    recommended_kd: float
    confidence: float
    safety_concerns: List[str]
    performance_prediction: str


class SafetyLayer:
    """Safety layer for SCOLT controller"""
    
    def __init__(self, config: SCOLTConfig):
        self.c = config
        self.violations = 0
        self.u_prev = 0.5
        
    def apply_constraints(self, u_desired: float, context: ProcessContext) -> float:
        """Apply safety constraints to control output"""
        if not self.c.safety_layers_enabled:
            return u_desired
            
        # Rate limiting
        max_change = self.c.urate_max * self.c.dt
        u_limited = self.u_prev + np.clip(u_desired - self.u_prev, -max_change, max_change)
        
        # Output saturation
        u_saturated = np.clip(u_limited, self.c.umin, self.c.umax)
        
        # Overshoot protection
        if context.overshoot > self.c.max_overshoot:
            u_saturated = np.clip(u_saturated, 0.0, 0.3)  # Reduce aggressiveness
            
        # Count violations
        if u_saturated != u_desired:
            self.violations += 1
            
        self.u_prev = u_saturated
        return u_saturated


class SemanticReasoner:
    """Semantic reasoning engine for LLM-based control"""
    
    def __init__(self, config: SCOLTConfig):
        self.c = config
        self.logger = logging.getLogger(__name__)
        
        # Initialize LLM client (placeholder)
        if LLM_AVAILABLE:
            self.llm_client = openai.OpenAI()
        else:
            self.llm_client = None
            
        # Context storage
        self.reasoning_history = []
        self.performance_history = []
        
    def analyze_process_context(self, context: ProcessContext) -> str:
        """Analyze process context and generate semantic description"""
        analysis = f"""
Process Analysis:
- Current Error: {context.error:.4f} (Rate: {context.error_rate:.4f})
- Operating Mode: {context.operating_mode}
- Load Level: {context.load_level:.2f}
- Disturbance Level: {context.disturbance_level:.4f}
- Recent Performance: IAE={context.current_iae:.2f}, Overshoot={context.current_overshoot:.1f}%
- Stability: {context.stability_indicator:.3f}

Recent Error Pattern: {context.recent_errors[-10:]}
Recent Control Pattern: {context.recent_outputs[-10:]}
"""
        return analysis
    
    def generate_control_prompt(self, context: ProcessContext) -> str:
        """Generate prompt for LLM-based control reasoning"""
        process_analysis = self.analyze_process_context(context)
        
        prompt = f"""
You are an expert control engineer analyzing a building HVAC system. Based on the process data below, recommend PID controller gains (Kp, Ki, Kd) to improve performance.

{process_analysis}

Current PID gains: Kp=2.0, Ki=0.01, Kd=10.0

Requirements:
- Maintain stability (avoid oscillations)
- Minimize tracking error
- Handle load variations smoothly
- Respect safety constraints (output 0-1, rate limit 0.06/s)

Respond in JSON format:
{{
    "reasoning": "Brief explanation of your analysis and reasoning",
    "recommended_kp": <float>,
    "recommended_ki": <float>, 
    "recommended_kd": <float>,
    "confidence": <float 0-1>,
    "safety_concerns": ["list", "of", "concerns"],
    "performance_prediction": "Expected improvement description"
}}

Guidelines:
- Kp: 0.5-5.0 (proportional gain)
- Ki: 0.001-0.1 (integral gain) 
- Kd: 0-20 (derivative gain)
- Be conservative for high uncertainty
- Increase aggressiveness for large, persistent errors
"""
        return prompt
    
    def query_llm(self, prompt: str) -> LLMResponse:
        """Query LLM for control recommendations"""
        if self.llm_client and LLM_AVAILABLE:
            try:
                response = self.llm_client.chat.completions.create(
                    model=self.c.llm_model,
                    messages=[{"role": "user", "content": prompt}],
                    temperature=self.c.llm_temperature,
                    max_tokens=self.c.max_tokens
                )
                
                content = response.choices[0].message.content
                return self._parse_llm_response(content)
                
            except Exception as e:
                self.logger.error(f"LLM query failed: {e}")
                return self._get_fallback_response()
        else:
            # Simulated LLM response for testing
            return self._get_simulated_response(prompt)
    
    def _parse_llm_response(self, content: str) -> LLMResponse:
        """Parse LLM response into structured format"""
        try:
            # Extract JSON from response
            start_idx = content.find('{')
            end_idx = content.rfind('}') + 1
            json_str = content[start_idx:end_idx]
            
            data = json.loads(json_str)
            
            return LLMResponse(
                reasoning=data.get('reasoning', 'No reasoning provided'),
                recommended_kp=float(data.get('recommended_kp', 2.0)),
                recommended_ki=float(data.get('recommended_ki', 0.01)),
                recommended_kd=float(data.get('recommended_kd', 10.0)),
                confidence=float(data.get('confidence', 0.5)),
                safety_concerns=data.get('safety_concerns', []),
                performance_prediction=data.get('performance_prediction', 'Unknown')
            )
            
        except Exception as e:
            self.logger.error(f"Failed to parse LLM response: {e}")
            return self._get_fallback_response()
    
    def _get_simulated_response(self, prompt: str) -> LLMResponse:
        """Generate simulated LLM response for testing"""
        # Simple heuristic-based response
        if "large error" in prompt.lower() or "persistent error" in prompt.lower():
            return LLMResponse(
                reasoning="Large persistent error detected. Increasing proportional gain for faster response.",
                recommended_kp=3.5,
                recommended_ki=0.02,
                recommended_kd=12.0,
                confidence=0.8,
                safety_concerns=["High gain may cause overshoot"],
                performance_prediction="Faster response with potential overshoot"
            )
        elif "oscillation" in prompt.lower() or "unstable" in prompt.lower():
            return LLMResponse(
                reasoning="Oscillations detected. Reducing gains for stability.",
                recommended_kp=1.5,
                recommended_ki=0.005,
                recommended_kd=8.0,
                confidence=0.9,
                safety_concerns=[],
                performance_prediction="Improved stability, slower response"
            )
        else:
            return LLMResponse(
                reasoning="Normal operation. Fine-tuning gains for optimal performance.",
                recommended_kp=2.2,
                recommended_ki=0.012,
                recommended_kd=10.5,
                confidence=0.7,
                safety_concerns=[],
                performance_prediction="Maintained performance with slight improvement"
            )
    
    def _get_fallback_response(self) -> LLMResponse:
        """Fallback response when LLM fails"""
        return LLMResponse(
            reasoning="LLM unavailable. Using conservative default gains.",
            recommended_kp=2.0,
            recommended_ki=0.01,
            recommended_kd=10.0,
            confidence=0.3,
            safety_concerns=["LLM unavailable"],
            performance_prediction="Conservative operation"
        )


class SCOLTController:
    """Main SCOLT controller implementation"""
    
    def __init__(self, config: SCOLTConfig):
        self.c = config
        
        # Initialize components
        self.safety_layer = SafetyLayer(config)
        self.semantic_reasoner = SemanticReasoner(config)
        
        # Controller state
        self.kp = 2.0
        self.ki = 0.01
        self.kd = 10.0
        
        self.integral = 0.0
        self.error_prev = 0.0
        self.derivative = 0.0
        
        self.output = 0.5
        self.output_prev = 0.5
        
        # Context tracking
        self.context_window = []
        self.reasoning_counter = 0
        
        # Performance tracking
        self.performance_stats = {
            'total_steps': 0,
            'llm_queries': 0,
            'gain_updates': 0,
            'safety_violations': 0,
            'reasoning_time': 0.0,
            'total_time': 0.0
        }
        
        # Setup logging
        logging.basicConfig(level=getattr(logging, config.log_level))
        self.logger = logging.getLogger(__name__)
        
    def step(self, setpoint: float, process_value: float, 
             load: float = 0.5, measured_disturbance: float = 0.0) -> float:
        """Compute control output for one time step"""
        start_time = time.time()
        
        # Calculate error and error rate
        error = setpoint - process_value
        error_rate = (error - self.error_prev) / self.c.dt
        
        # Update context
        context = self._update_context(setpoint, process_value, error, error_rate, load, measured_disturbance)
        
        # Semantic reasoning (every N steps)
        if self.reasoning_counter % self.c.reasoning_frequency == 0:
            self._perform_semantic_reasoning(context)
        
        # PID calculation
        p_term = self.kp * error
        
        # Integral term with anti-windup
        integral_term = self.ki * error * self.c.dt
        if abs(error) > 0.1:  # Anti-windup
            integral_term = 0.0
        self.integral += integral_term
        i_term = self.integral
        
        # Derivative term
        self.derivative = error_rate
        d_term = self.kd * self.derivative
        
        # Total PID output
        pid_output = p_term + i_term + d_term
        
        # Apply safety constraints
        u_desired = pid_output
        u_actual = self.safety_layer.apply_constraints(u_desired, context)
        
        # Update states
        self.output_prev = self.output
        self.output = u_actual
        self.error_prev = error
        self.reasoning_counter += 1
        
        # Update performance stats
        step_time = time.time() - start_time
        self.performance_stats['total_steps'] += 1
        self.performance_stats['total_time'] += step_time
        
        return self.output
    
    def _update_context(self, setpoint: float, process_value: float, 
                       error: float, error_rate: float, 
                       load: float, disturbance: float) -> ProcessContext:
        """Update process context for semantic reasoning"""
        
        # Add to context window
        self.context_window.append({
            'setpoint': setpoint,
            'process_value': process_value,
            'error': error,
            'control_output': self.output,
            'timestamp': time.time()
        })
        
        # Keep only recent context
        if len(self.context_window) > self.c.context_window:
            self.context_window.pop(0)
        
        # Calculate performance metrics
        recent_errors = [c['error'] for c in self.context_window[-20:]]
        current_iae = sum(abs(e) for e in recent_errors) * self.c.dt
        
        # Calculate overshoot
        if len(recent_errors) > 10:
            max_error = max(abs(e) for e in recent_errors)
            current_overshoot = (max_error / abs(setpoint)) * 100 if setpoint != 0 else 0
        else:
            current_overshoot = 0.0
        
        # Stability indicator (variance of recent errors)
        stability_indicator = np.var(recent_errors) if len(recent_errors) > 1 else 0.0
        
        # Determine operating mode
        if abs(error) > 0.1:
            operating_mode = "transient"
        elif abs(error_rate) > 0.05:
            operating_mode = "transient"
        else:
            operating_mode = "normal"
        
        return ProcessContext(
            setpoint=setpoint,
            process_value=process_value,
            control_output=self.output,
            error=error,
            error_rate=error_rate,
            recent_errors=recent_errors,
            recent_outputs=[c['control_output'] for c in self.context_window[-10:]],
            recent_setpoints=[c['setpoint'] for c in self.context_window[-10:]],
            load_level=load,
            operating_mode=operating_mode,
            disturbance_level=disturbance,
            current_iae=current_iae,
            current_overshoot=current_overshoot,
            stability_indicator=stability_indicator,
            overshoot=current_overshoot
        )
    
    def _perform_semantic_reasoning(self, context: ProcessContext):
        """Perform semantic reasoning to update control parameters"""
        reasoning_start = time.time()
        
        # Generate prompt and query LLM
        prompt = self.semantic_reasoner.generate_control_prompt(context)
        response = self.semantic_reasoner.query_llm(prompt)
        
        # Update gains if confidence is sufficient
        if response.confidence > self.c.uncertainty_threshold:
            old_gains = (self.kp, self.ki, self.kd)
            
            # Apply gain updates with smoothing
            alpha = 0.3  # Smoothing factor
            self.kp = alpha * response.recommended_kp + (1 - alpha) * self.kp
            self.ki = alpha * response.recommended_ki + (1 - alpha) * self.ki
            self.kd = alpha * response.recommended_kd + (1 - alpha) * self.kd
            
            # Apply bounds
            self.kp = np.clip(self.kp, 0.5, 5.0)
            self.ki = np.clip(self.ki, 0.001, 0.1)
            self.kd = np.clip(self.kd, 0.0, 20.0)
            
            new_gains = (self.kp, self.ki, self.kd)
            
            if new_gains != old_gains:
                self.performance_stats['gain_updates'] += 1
                self.logger.info(f"Gains updated: {old_gains} -> {new_gains}")
                self.logger.info(f"Reasoning: {response.reasoning}")
        
        # Update performance stats
        reasoning_time = time.time() - reasoning_start
        self.performance_stats['llm_queries'] += 1
        self.performance_stats['reasoning_time'] += reasoning_time
        
        # Store reasoning history
        self.semantic_reasoner.reasoning_history.append({
            'timestamp': time.time(),
            'context': context,
            'response': response,
            'reasoning_time': reasoning_time
        })
    
    def get_performance_stats(self) -> Dict:
        """Get comprehensive performance statistics"""
        stats = self.performance_stats.copy()
        
        # Add derived metrics
        if stats['total_steps'] > 0:
            stats['avg_step_time_ms'] = (stats['total_time'] / stats['total_steps']) * 1000
            stats['reasoning_frequency'] = stats['llm_queries'] / stats['total_steps']
            stats['avg_reasoning_time_ms'] = (stats['reasoning_time'] / max(stats['llm_queries'], 1)) * 1000
        
        # Add current gains
        stats['current_gains'] = {
            'kp': self.kp,
            'ki': self.ki,
            'kd': self.kd
        }
        
        # Add safety layer stats
        stats['safety_violations'] = self.safety_layer.violations
        
        return stats
    
    def get_reasoning_history(self) -> List[Dict]:
        """Get history of semantic reasoning decisions"""
        return self.semantic_reasoner.reasoning_history.copy()
    
    def reset(self):
        """Reset controller state"""
        self.kp = 2.0
        self.ki = 0.01
        self.kd = 10.0
        
        self.integral = 0.0
        self.error_prev = 0.0
        self.derivative = 0.0
        
        self.output = 0.5
        self.output_prev = 0.5
        
        self.context_window.clear()
        self.reasoning_counter = 0
        
        self.performance_stats = {
            'total_steps': 0,
            'llm_queries': 0,
            'gain_updates': 0,
            'safety_violations': 0,
            'reasoning_time': 0.0,
            'total_time': 0.0
        }
        
        self.semantic_reasoner.reasoning_history.clear()


# Factory function for default configuration
def make_scolt_controller() -> SCOLTController:
    """Create SCOLT controller with default configuration"""
    config = SCOLTConfig()
    return SCOLTController(config)


# Example usage and testing
if __name__ == "__main__":
    # Create SCOLT controller
    controller = make_scolt_controller()
    
    # Test with simple simulation
    setpoint = 0.5
    process_value = 0.3
    
    print("Testing SCOLT Controller...")
    for i in range(100):
        output = controller.step(setpoint, process_value, load=0.5)
        
        # Simple plant simulation
        process_value += 0.01 * (output - process_value) + np.random.normal(0, 0.01)
        
        if i % 20 == 0:
            stats = controller.get_performance_stats()
            print(f"Step {i}: Output={output:.3f}, PV={process_value:.3f}, "
                  f"Gains=({stats['current_gains']['kp']:.2f}, "
                  f"{stats['current_gains']['ki']:.3f}, "
                  f"{stats['current_gains']['kd']:.1f})")
    
    # Print final statistics
    final_stats = controller.get_performance_stats()
    print(f"\nFinal Statistics:")
    print(f"Total steps: {final_stats['total_steps']}")
    print(f"LLM queries: {final_stats['llm_queries']}")
    print(f"Gain updates: {final_stats['gain_updates']}")
    print(f"Average reasoning time: {final_stats['avg_reasoning_time_ms']:.1f} ms")
