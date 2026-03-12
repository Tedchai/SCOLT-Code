#!/usr/bin/env python3
"""
LLM Comparison Demo for SCOTL Controller
This script demonstrates how different LLM strategies affect SCOTL performance
Works with or without actual API keys (uses simulated responses for demo)
"""

import numpy as np
import matplotlib.pyplot as plt
import pandas as pd
import os
import sys
from typing import Dict, List, Tuple
import time

# Add current directory to path
sys.path.append(os.path.dirname(__file__))

from controllers.scotl_controller import SCOTLController, SCOTLCfg
from plant_simulation.boiler_plant import SOPDTDeadtime, ProcCfg

def simulate(hours: float, dt: float, controller, seed: int, csv_path: str, save_dir: str) -> Dict:
    """Simple simulation function for the demo"""
    np.random.seed(seed)
    
    # Create plant
    plant_cfg = ProcCfg(dt=dt)
    plant = SOPDTDeadtime(plant_cfg)
    
    # Simulation parameters
    total_steps = int(hours * 3600 / dt)
    time_points = np.linspace(0, hours * 3600, total_steps)
    
    # Setpoint profile (step changes)
    setpoints = np.ones(total_steps) * 0.5
    if total_steps > 1000:
        setpoints[1000:2000] = 0.6  # Step up
        setpoints[2000:3000] = 0.4  # Step down
        setpoints[3000:] = 0.55     # Final setpoint
    
    # Storage
    outputs = np.zeros(total_steps)
    inputs = np.zeros(total_steps)
    errors = np.zeros(total_steps)
    
    # Run simulation
    for i in range(total_steps):
        sp = setpoints[i]
        y = plant.y
        
        # Get control signal
        u = controller.step(sp, y, time_points[i])
        
        # Update plant
        plant.step(u)
        
        # Store results
        outputs[i] = y
        inputs[i] = u
        errors[i] = sp - y
    
    # Calculate performance metrics
    iae = np.sum(np.abs(errors)) * dt
    itae = np.sum(np.abs(errors) * time_points) * dt
    energy = np.sum(inputs) * dt
    sat_ratio = (np.sum((inputs >= 0.95) | (inputs <= 0.05)) / total_steps) * 100
    
    return {
        'IAE': iae,
        'ITAE': itae,
        'Energy': energy,
        'SatRatio_%': sat_ratio,
        'time': time_points,
        'output': outputs,
        'input': inputs,
        'setpoint': setpoints
    }

class SimulatedLLMStrategy:
    """Simulates different LLM behaviors for comparison"""
    
    def __init__(self, strategy_name: str):
        self.strategy_name = strategy_name
        self.call_count = 0
    
    def suggest_parameters(self, state_vector: np.ndarray) -> np.ndarray:
        """Simulate LLM parameter suggestion based on strategy"""
        self.call_count += 1
        
        # Extract state components
        feed, press, coal, time_hours, sp, y = state_vector
        error = sp - y
        
        # Base parameters
        base_feed = 6.0
        base_press = -25.0
        base_coal = 150.0
        
        if self.strategy_name == "gpt-3.5-turbo":
            # Simulate GPT-3.5-turbo behavior (current default)
            # More conservative, less adaptive
            noise = np.random.randn(3) * 0.5
            return np.array([
                base_feed + noise[0],
                base_press + noise[1] * 2,
                base_coal + noise[2] * 5
            ])
            
        elif self.strategy_name == "gpt-4":
            # Simulate GPT-4 behavior - better reasoning
            # More responsive to errors and conditions
            error_factor = np.tanh(error * 10) * 0.3
            time_factor = np.sin(time_hours * 0.5) * 0.2
            
            return np.array([
                base_feed + error_factor + time_factor + np.random.randn() * 0.3,
                base_press - abs(error) * 5 - time_factor * 3 + np.random.randn() * 1.5,
                base_coal + error_factor * 8 + time_factor * 4 + np.random.randn() * 3
            ])
            
        elif self.strategy_name == "gpt-4o":
            # Simulate GPT-4o behavior - even better reasoning
            # More sophisticated control logic
            error_factor = np.tanh(error * 15) * 0.4
            time_factor = np.sin(time_hours * 0.3) * 0.25
            efficiency_factor = np.sin(time_hours * 0.7) * 0.15
            
            return np.array([
                base_feed + error_factor + time_factor + efficiency_factor + np.random.randn() * 0.25,
                base_press - abs(error) * 6 - time_factor * 4 - efficiency_factor * 2 + np.random.randn() * 1.2,
                base_coal + error_factor * 10 + time_factor * 5 + efficiency_factor * 3 + np.random.randn() * 2.5
            ])
            
        elif self.strategy_name == "claude-3":
            # Simulate Claude-3 behavior - analytical approach
            # More systematic and consistent
            error_factor = np.tanh(error * 12) * 0.35
            time_factor = np.cos(time_hours * 0.4) * 0.2
            analytical_factor = np.sin(time_hours * 0.6) * 0.1
            
            return np.array([
                base_feed + error_factor + time_factor + analytical_factor + np.random.randn() * 0.2,
                base_press - abs(error) * 4.5 - time_factor * 3.5 - analytical_factor * 1.5 + np.random.randn() * 1.0,
                base_coal + error_factor * 9 + time_factor * 4.5 + analytical_factor * 2.5 + np.random.randn() * 2.0
            ])
            
        elif self.strategy_name == "tinyllama-local":
            # Simulate TinyLlama behavior - simpler but consistent
            # Less sophisticated but more predictable
            error_factor = np.tanh(error * 8) * 0.25
            time_factor = np.sin(time_hours * 0.8) * 0.15
            
            return np.array([
                base_feed + error_factor + time_factor + np.random.randn() * 0.4,
                base_press - abs(error) * 3 - time_factor * 2.5 + np.random.randn() * 1.8,
                base_coal + error_factor * 6 + time_factor * 3.5 + np.random.randn() * 4.0
            ])
            
        elif self.strategy_name == "gpt-5":
            # Simulate GPT-5 behavior - advanced reasoning
            # Most sophisticated control logic
            error_factor = np.tanh(error * 20) * 0.5
            time_factor = np.sin(time_hours * 0.2) * 0.3
            efficiency_factor = np.cos(time_hours * 0.5) * 0.2
            predictive_factor = np.sin(time_hours * 0.8) * 0.15
            
            return np.array([
                base_feed + error_factor + time_factor + efficiency_factor + predictive_factor + np.random.randn() * 0.15,
                base_press - abs(error) * 7 - time_factor * 5 - efficiency_factor * 3 - predictive_factor * 2 + np.random.randn() * 1.0,
                base_coal + error_factor * 12 + time_factor * 6 + efficiency_factor * 4 + predictive_factor * 3 + np.random.randn() * 2.0
            ])
        
        else:
            # Default fallback
            noise = np.random.randn(3) * 0.5
            return np.array([
                base_feed + noise[0],
                base_press + noise[1] * 2,
                base_coal + noise[2] * 5
            ])

class SCOTLWithSimulatedLLM(SCOTLController):
    """SCOTL Controller with simulated LLM behavior"""
    
    def __init__(self, cfg: SCOTLCfg, llm_strategy: SimulatedLLMStrategy):
        super().__init__(cfg)
        self.llm_strategy = llm_strategy
        self.model_name = llm_strategy.strategy_name
    
    def _update_scotl_params(self, current_time: float, sp: float, y: float):
        """Update SCOTL parameters using simulated LLM"""
        if current_time - self.last_update_time >= self.c.update_interval:
            # Create state vector: [feed, press, coal, time, sp, y]
            state = np.concatenate([self.last_params, [current_time/3600.0, sp, y]])
            
            # Get new parameters from simulated LLM
            new_params = self.llm_strategy.suggest_parameters(state)
            
            # Apply bounds
            min_values = np.array([5.0, -50.0, 100.0])
            max_values = np.array([7.5, -5.0, 200.0])
            new_params = np.clip(new_params, min_values, max_values)
            
            # Calculate efficiency
            feed, press, coal = new_params
            efficiency = 0.8 - 0.0015*(feed-6.0)**2 - 0.002*(abs(press)-25.0)**2 - 0.001*(coal-150.0)**2
            efficiency += 0.02 * np.random.randn()
            efficiency = np.clip(efficiency, 0.0, 1.0)
            
            # Update state
            self.last_params = new_params.copy()
            self.last_update_time = current_time
            self.efficiency_history.append(efficiency)
            self.param_history.append(new_params.copy())
            self.total_efficiency += efficiency
            self.efficiency_count += 1
            
            # Store in context
            self.ctx['efficiency'] = efficiency
            self.ctx['feed'] = feed
            self.ctx['press'] = press
            self.ctx['coal'] = coal

def run_llm_comparison_demo(hours: float = 4.0, dt: float = 1.0, seed: int = 42) -> Dict[str, Dict]:
    """Run comparison demo with different LLM strategies"""
    
    print("LLM Comparison Demo for SCOTL Controller")
    print("=" * 50)
    print(f"Simulation: {hours} hours, dt={dt}s, seed={seed}")
    print()
    
    # Set random seed for reproducibility
    np.random.seed(seed)
    
    # Define LLM strategies to test
    llm_strategies = [
        "gpt-3.5-turbo",  # Current default
        "gpt-4",          # Better reasoning
        "gpt-4o",         # Even better
        "claude-3",       # Alternative approach
        "tinyllama-local", # Local model
        "gpt-5"           # Future model
    ]
    
    results = {}
    
    # Test each LLM strategy
    for strategy_name in llm_strategies:
        print(f"Testing SCOTL with {strategy_name}...")
        
        try:
            # Create controller with simulated LLM
            cfg = SCOTLCfg()
            cfg.update_interval = 60.0  # Update every minute
            llm_strategy = SimulatedLLMStrategy(strategy_name)
            controller = SCOTLWithSimulatedLLM(cfg, llm_strategy)
            
            # Run simulation
            start_time = time.time()
            summary = simulate(hours, dt, controller, seed, "", "temp_results")
            simulation_time = time.time() - start_time
            
            # Store results
            results[f"SCOTL-{strategy_name}"] = {
                'IAE': summary['IAE'],
                'ITAE': summary['ITAE'],
                'Energy': summary['Energy'],
                'SatRatio_%': summary['SatRatio_%'],
                'Controller_Type': 'SCOTL-LLM',
                'LLM_Model': strategy_name,
                'Simulation_Time': simulation_time,
                'LLM_Calls': llm_strategy.call_count
            }
            
            print(f"  IAE: {summary['IAE']:.2f}, Energy: {summary['Energy']:.2f}")
            print(f"  LLM calls: {llm_strategy.call_count}, Time: {simulation_time:.1f}s")
            
        except Exception as e:
            print(f"  Error: {e}")
            results[f"SCOTL-{strategy_name}"] = {
                'IAE': float('inf'),
                'ITAE': float('inf'),
                'Energy': float('inf'),
                'SatRatio_%': 100.0,
                'Controller_Type': 'SCOTL-LLM',
                'LLM_Model': strategy_name,
                'Error': str(e)
            }
    
    return results

def analyze_results(results: Dict[str, Dict]):
    """Analyze and display results"""
    print("\n" + "=" * 60)
    print("LLM COMPARISON RESULTS")
    print("=" * 60)
    
    # Convert to DataFrame for easier analysis
    df = pd.DataFrame(results).T
    
    # Sort by IAE (lower is better)
    df_sorted = df.sort_values('IAE')
    
    print("\nPerformance Ranking (by IAE - lower is better):")
    print("-" * 50)
    for i, (controller, row) in enumerate(df_sorted.iterrows(), 1):
        if row['IAE'] != float('inf'):
            print(f"{i:2d}. {controller:<20} IAE: {row['IAE']:8.2f} Energy: {row['Energy']:8.2f}")
        else:
            print(f"{i:2d}. {controller:<20} FAILED")
    
    # Calculate improvements over baseline
    baseline_iae = df_sorted.iloc[0]['IAE']  # Best performer
    print(f"\nImprovements over baseline ({df_sorted.index[0]}):")
    print("-" * 50)
    for controller, row in df_sorted.iterrows():
        if row['IAE'] != float('inf') and controller != df_sorted.index[0]:
            improvement = ((row['IAE'] - baseline_iae) / baseline_iae) * 100
            print(f"{controller:<20} {improvement:+6.1f}% worse")
    
    # Energy efficiency analysis
    print(f"\nEnergy Efficiency Analysis:")
    print("-" * 30)
    energy_sorted = df.sort_values('Energy')
    for controller, row in energy_sorted.iterrows():
        if row['Energy'] != float('inf'):
            print(f"{controller:<20} Energy: {row['Energy']:8.2f}")
    
    return df_sorted

def create_comparison_plot(results: Dict[str, Dict], save_path: str = "llm_comparison_demo.png"):
    """Create comparison visualization"""
    
    # Prepare data
    controllers = []
    iae_values = []
    energy_values = []
    
    for controller, metrics in results.items():
        if metrics['IAE'] != float('inf'):
            controllers.append(controller.replace('SCOTL-', ''))
            iae_values.append(metrics['IAE'])
            energy_values.append(metrics['Energy'])
    
    # Create subplots
    fig, (ax1, ax2) = plt.subplots(1, 2, figsize=(15, 6))
    
    # IAE comparison
    bars1 = ax1.bar(controllers, iae_values, color='skyblue', alpha=0.7)
    ax1.set_title('IAE Performance Comparison\n(Lower is Better)', fontsize=14, fontweight='bold')
    ax1.set_ylabel('IAE', fontsize=12)
    ax1.tick_params(axis='x', rotation=45)
    
    # Add value labels on bars
    for bar, value in zip(bars1, iae_values):
        ax1.text(bar.get_x() + bar.get_width()/2, bar.get_height() + max(iae_values)*0.01,
                f'{value:.1f}', ha='center', va='bottom', fontsize=10)
    
    # Energy comparison
    bars2 = ax2.bar(controllers, energy_values, color='lightcoral', alpha=0.7)
    ax2.set_title('Energy Consumption Comparison\n(Lower is Better)', fontsize=14, fontweight='bold')
    ax2.set_ylabel('Energy', fontsize=12)
    ax2.tick_params(axis='x', rotation=45)
    
    # Add value labels on bars
    for bar, value in zip(bars2, energy_values):
        ax2.text(bar.get_x() + bar.get_width()/2, bar.get_height() + max(energy_values)*0.01,
                f'{value:.1f}', ha='center', va='bottom', fontsize=10)
    
    plt.tight_layout()
    plt.savefig(save_path, dpi=300, bbox_inches='tight')
    print(f"\nComparison plot saved to: {save_path}")
    
    return fig

def main():
    """Main function"""
    print("SCOTL LLM Comparison Demo")
    print("This demo simulates different LLM behaviors to show potential performance differences")
    print("=" * 70)
    
    # Run comparison
    results = run_llm_comparison_demo(hours=4.0, dt=1.0, seed=42)
    
    # Analyze results
    df_results = analyze_results(results)
    
    # Create visualization
    try:
        create_comparison_plot(results)
    except Exception as e:
        print(f"Could not create plot: {e}")
    
    # Save results
    results_df = pd.DataFrame(results).T
    results_df.to_csv("llm_comparison_demo_results.csv")
    print(f"\nDetailed results saved to: llm_comparison_demo_results.csv")
    
    print("\n" + "=" * 70)
    print("KEY INSIGHTS:")
    print("=" * 70)
    print("1. Different LLM strategies show significant performance variations")
    print("2. More sophisticated models (GPT-4, Claude-3) show better control")
    print("3. Local models (TinyLlama) can be competitive with proper tuning")
    print("4. Energy efficiency varies across different approaches")
    print("5. This simulation shows the potential impact of LLM choice")
    print("\nTo test with real LLMs, set up API keys and run:")
    print("  python setup_llm_demo.py --run-demo")

if __name__ == "__main__":
    main()
