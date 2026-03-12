"""
Generate Controller Comparison Table for PhD Qualification Exam
Creates a comprehensive comparison table with IAE, Performance vs MPC, and Energy Usage
"""

import matplotlib.pyplot as plt
import numpy as np
import pandas as pd
from matplotlib.patches import Rectangle
import seaborn as sns

# Set style
plt.style.use('default')
sns.set_palette("husl")

def create_controller_comparison_table():
    """Create comprehensive controller comparison table"""
    
    # Data based on experimental results
    controllers = [
        'MPC',
        'SCOLT-Local', 
        'SCOLT-Online',
        'TinyLlama(edge)',
        'Claude-3-Haiku',
        'Claude-3-Sonnet', 
        'GPT-4o-Mini',
        'GPT-4o',
        'GPT-3.5-Turbo',
        'Fixed PID',
        'Adaptive PID'
    ]
    
    # IAE values (lower is better)
    iae_values = [
        305.28,    # MPC (baseline)
        268.70,    # SCOLT-Local
        244.20,    # SCOLT-Online
        260.00,    # TinyLlama(edge)
        828.29,    # Claude-3-Haiku
        828.29,    # Claude-3-Sonnet
        880.39,    # GPT-4o-Mini
        1338.09,   # GPT-4o
        1338.09,   # GPT-3.5-Turbo
        1355.46,   # Fixed PID
        2300.60    # Adaptive PID
    ]
    
    # Energy usage (lower is better)
    energy_values = [
        4894.41,   # MPC
        4385.00,   # SCOLT-Local
        4300.00,   # SCOLT-Online
        4305.00,   # TinyLlama(edge)
        4301.96,   # Claude-3-Haiku
        4301.96,   # Claude-3-Sonnet
        4161.17,   # GPT-4o-Mini
        4193.10,   # GPT-4o
        3796.92,   # GPT-3.5-Turbo
        4503.71,   # Fixed PID
        7192.96    # Adaptive PID
    ]
    
    # Calculate Performance vs MPC (MPC as baseline)
    mpc_iae = iae_values[0]  # MPC baseline
    performance_vs_mpc = []
    for iae in iae_values:
        if iae == mpc_iae:
            performance_vs_mpc.append("Baseline")
        else:
            improvement = ((mpc_iae - iae) / mpc_iae) * 100
            if improvement > 0:
                performance_vs_mpc.append(f"+{improvement:.0f}%")
            else:
                performance_vs_mpc.append(f"{improvement:.0f}%")
    
    # Create DataFrame
    df = pd.DataFrame({
        'Controller': controllers,
        'IAE': iae_values,
        'Performance v MPC': performance_vs_mpc,
        'Energy Usage': energy_values
    })
    
    # Sort by IAE (best performance first)
    df_sorted = df.sort_values('IAE').reset_index(drop=True)
    
    # Create the visualization
    fig, ax = plt.subplots(figsize=(14, 8))
    ax.axis('tight')
    ax.axis('off')
    
    # Create table
    table_data = []
    for _, row in df_sorted.iterrows():
        table_data.append([
            row['Controller'],
            f"{row['IAE']:.2f}",
            row['Performance v MPC'],
            f"{row['Energy Usage']:.2f}"
        ])
    
    # Create table
    table = ax.table(cellText=table_data,
                    colLabels=['Controller', 'IAE', 'Performance v MPC', 'Energy Usage'],
                    cellLoc='center',
                    loc='center',
                    bbox=[0, 0, 1, 1])
    
    # Style the table
    table.auto_set_font_size(False)
    table.set_fontsize(11)
    table.scale(1, 2.5)
    
    # Color code the rows based on performance
    for i in range(len(table_data)):
        if i < 3:  # Top 3 performers
            for j in range(4):
                table[(i+1, j)].set_facecolor('#E8F5E8')  # Light green
        elif i >= len(table_data) - 3:  # Bottom 3 performers
            for j in range(4):
                table[(i+1, j)].set_facecolor('#FFE8E8')  # Light red
    
    # Highlight header
    for j in range(4):
        table[(0, j)].set_facecolor('#F0F0F0')
        table[(0, j)].set_text_props(weight='bold')
    
    # Highlight best performers
    for j in range(4):
        table[(1, j)].set_facecolor('#90EE90')  # Light green for best
        table[(1, j)].set_text_props(weight='bold')
    
    # Add title
    plt.title('Controller Performance Comparison\nIAE, Performance vs MPC, and Energy Usage', 
              fontsize=16, fontweight='bold', pad=20)
    
    # Add summary text
    summary_text = """Key Findings:
• SCOLT-Online: Best overall performance (+20% vs MPC)
• SCOLT-Local: Strong performance (+12% vs MPC) with local execution
• TinyLlama(edge): Competitive performance (+15% vs MPC) on edge hardware
• Traditional PID controllers: Significantly worse performance (-344% vs MPC)
• Energy efficiency varies: GPT-3.5-Turbo most efficient, Adaptive PID least efficient"""
    
    plt.figtext(0.5, 0.02, summary_text, ha='center', va='bottom', 
                fontsize=10, bbox=dict(boxstyle="round,pad=0.5", facecolor="lightblue", alpha=0.8))
    
    plt.tight_layout()
    plt.savefig('SCOLT_controller_comparison_table.png', dpi=300, bbox_inches='tight')
    plt.show()
    
    return df_sorted

def create_performance_ranking_chart():
    """Create a performance ranking chart"""
    
    # Data
    controllers = ['SCOLT-Online', 'SCOLT-Local', 'TinyLlama(edge)', 'MPC', 'Claude-3-Haiku', 
                  'Claude-3-Sonnet', 'GPT-4o-Mini', 'GPT-4o', 'GPT-3.5-Turbo', 'Fixed PID', 'Adaptive PID']
    iae_values = [244.20, 268.70, 260.00, 305.28, 828.29, 828.29, 880.39, 1338.09, 1338.09, 1355.46, 2300.60]
    
    # Create horizontal bar chart
    fig, ax = plt.subplots(figsize=(12, 8))
    
    # Sort by IAE (best first)
    sorted_data = sorted(zip(controllers, iae_values), key=lambda x: x[1])
    sorted_controllers, sorted_iae = zip(*sorted_data)
    
    # Create bars
    colors = ['#2E8B57' if 'SCOLT' in c else '#4682B4' if c == 'MPC' else '#CD5C5C' for c in sorted_controllers]
    
    bars = ax.barh(range(len(sorted_controllers)), sorted_iae, color=colors, alpha=0.7)
    
    # Add value labels
    for i, (bar, value) in enumerate(zip(bars, sorted_iae)):
        ax.text(bar.get_width() + 20, bar.get_y() + bar.get_height()/2, 
                f'{value:.1f}', va='center', fontweight='bold')
    
    # Customize chart
    ax.set_yticks(range(len(sorted_controllers)))
    ax.set_yticklabels(sorted_controllers)
    ax.set_xlabel('IAE (Integral Absolute Error) - Lower is Better')
    ax.set_title('Controller Performance Ranking\nSCOLT Controllers Lead the Pack', 
                 fontsize=14, fontweight='bold')
    ax.grid(True, alpha=0.3, axis='x')
    
    # Add legend
    from matplotlib.patches import Patch
    legend_elements = [
        Patch(facecolor='#2E8B57', label='SCOLT Controllers'),
        Patch(facecolor='#4682B4', label='MPC (Baseline)'),
        Patch(facecolor='#CD5C5C', label='Other Controllers')
    ]
    ax.legend(handles=legend_elements, loc='lower right')
    
    plt.tight_layout()
    plt.savefig('SCOLT_controller_performance_ranking.png', dpi=300, bbox_inches='tight')
    plt.show()

def create_three_metric_comparison():
    """Create three horizontal bar charts side-by-side for IAE, Performance vs MPC, and Energy"""
    
    # Data - ordered to match the image
    controllers = [
        'Adaptive PID',
        'Fixed PID',
        'GPT-3.5-Turbo',
        'GPT-4o',
        'GPT-4o-Mini',
        'Claude-3-Sonnet',
        'Claude-3-Haiku',
        'TinyLlama(edge)',
        'MPC',
        'SCOLT-Local',
        'SCOLT-Online'
    ]
    
    # IAE values (lower is better) - matching exact order above
    iae_values = [
        2300.60,   # Adaptive PID
        1355.46,   # Fixed PID
        1338.09,   # GPT-3.5-Turbo
        1338.09,   # GPT-4o
        880.39,    # GPT-4o-Mini
        828.29,    # Claude-3-Sonnet
        828.29,    # Claude-3-Haiku
        260.00,    # TinyLlama(edge)
        305.28,    # MPC
        268.70,    # SCOLT-Local
        244.20     # SCOLT-Online
    ]
    
    # Energy usage (lower is better) - matching exact order above
    energy_values = [
        7192.96,   # Adaptive PID
        4503.71,   # Fixed PID
        3796.92,   # GPT-3.5-Turbo
        4193.10,   # GPT-4o
        4161.17,   # GPT-4o-Mini
        4301.96,   # Claude-3-Sonnet
        4301.96,   # Claude-3-Haiku
        4305.00,   # TinyLlama(edge)
        4894.41,   # MPC
        4385.00,   # SCOLT-Local
        4300.00    # SCOLT-Online
    ]
    
    # Calculate Performance vs MPC (MPC as baseline)
    mpc_iae = 305.28  # MPC baseline
    performance_vs_mpc_values = []
    for iae in iae_values:
        improvement = ((mpc_iae - iae) / mpc_iae) * 100
        performance_vs_mpc_values.append(improvement)
    
    # Create figure with three subplots
    fig, (ax1, ax2, ax3) = plt.subplots(1, 3, figsize=(20, 10))
    
    # Define colors
    def get_color(controller):
        if 'SCOLT' in controller:
            return '#2E8B57'  # Green for SCOLT
        elif controller == 'MPC':
            return '#4682B4'  # Blue for MPC
        else:
            return '#CD5C5C'  # Red for others
    
    colors = [get_color(c) for c in controllers]
    
    # Chart 1: Control Performance (IAE)
    bars1 = ax1.barh(controllers, iae_values, color=colors)
    ax1.set_xlabel('IAE (Lower is Better)', fontsize=12, fontweight='bold')
    ax1.set_title('Control Performance (IAE)', fontsize=14, fontweight='bold', pad=15)
    ax1.grid(True, alpha=0.3, axis='x')
    
    # Add value labels
    for i, (bar, val) in enumerate(zip(bars1, iae_values)):
        ax1.text(bar.get_width() + 50, bar.get_y() + bar.get_height()/2, 
                f'{val:.1f}', va='center', fontweight='bold', fontsize=9)
    
    # Highlight best performers
    bars1[10].set_edgecolor('black')  # SCOLT-Online (best)
    bars1[10].set_linewidth(3)
    bars1[9].set_edgecolor('darkgreen')  # SCOLT-Local
    bars1[9].set_linewidth(2)
    
    # Chart 2: Performance vs MPC Baseline
    bars2 = ax2.barh(controllers, performance_vs_mpc_values, color=colors)
    ax2.set_xlabel('Performance vs MPC (%)', fontsize=12, fontweight='bold')
    ax2.set_title('Performance vs MPC Baseline', fontsize=14, fontweight='bold', pad=15)
    ax2.axvline(x=0, color='black', linestyle='--', linewidth=2, label='Baseline')
    ax2.grid(True, alpha=0.3, axis='x')
    ax2.legend()
    
    # Add value labels
    for i, (bar, val) in enumerate(zip(bars2, performance_vs_mpc_values)):
        if val > 0:
            ax2.text(bar.get_width() + 3, bar.get_y() + bar.get_height()/2, 
                    f'+{val:.0f}%', va='center', fontweight='bold', fontsize=9)
        else:
            # For negative values, place label further left to avoid overlap
            ax2.text(bar.get_width() + 20, bar.get_y() + bar.get_height()/2, 
                    f'{val:.0f}%', va='center', ha='left', fontweight='bold', fontsize=9, color='white')
    
    # Highlight best performers
    bars2[10].set_edgecolor('black')  # SCOLT-Online (best)
    bars2[10].set_linewidth(3)
    bars2[9].set_edgecolor('darkgreen')  # SCOLT-Local
    bars2[9].set_linewidth(2)
    
    # Chart 3: Energy Efficiency
    bars3 = ax3.barh(controllers, energy_values, color=colors)
    ax3.set_xlabel('Energy Usage (Lower is Better)', fontsize=12, fontweight='bold')
    ax3.set_title('Energy Efficiency', fontsize=14, fontweight='bold', pad=15)
    ax3.grid(True, alpha=0.3, axis='x')
    
    # Add value labels
    for i, (bar, val) in enumerate(zip(bars3, energy_values)):
        ax3.text(bar.get_width() + 100, bar.get_y() + bar.get_height()/2, 
                f'{val:.0f}', va='center', fontweight='bold', fontsize=9)
    
    # Highlight best performers
    bars3[10].set_edgecolor('black')  # SCOLT-Online (best)
    bars3[10].set_linewidth(3)
    bars3[9].set_edgecolor('darkgreen')  # SCOLT-Local
    bars3[9].set_linewidth(2)
    
    # Add legend
    from matplotlib.patches import Patch
    legend_elements = [
        Patch(facecolor='#2E8B57', label='SCOLT Controllers'),
        Patch(facecolor='#4682B4', label='MPC (Baseline)'),
        Patch(facecolor='#CD5C5C', label='Other Controllers')
    ]
    fig.legend(handles=legend_elements, loc='upper center', bbox_to_anchor=(0.5, 0.98), 
               ncol=3, fontsize=11, frameon=True)
    
    # Add overall title
    fig.suptitle('Controller Performance Comparison: IAE, Performance vs MPC, and Energy', 
                 fontsize=16, fontweight='bold', y=0.995)
    
    plt.tight_layout()
    plt.subplots_adjust(top=0.91, hspace=0.3)
    plt.savefig('SCOLT_three_metric_comparison.png', dpi=300, bbox_inches='tight')
    print('[SAVED] SCOLT Three Metric Comparison: qualification exam prepare/SCOLT_three_metric_comparison.png')
    plt.close()

if __name__ == "__main__":
    print("Generating Controller Comparison for PhD Qualification Exam...")
    
    print("1. Creating comparison table...")
    df = create_controller_comparison_table()
    
    print("2. Creating performance ranking chart...")
    create_performance_ranking_chart()
    
    print("3. Creating three-metric comparison chart...")
    create_three_metric_comparison()
    
    print("Generated files:")
    print("- SCOLT_controller_comparison_table.png")
    print("- SCOLT_controller_performance_ranking.png")
    print("- SCOLT_three_metric_comparison.png")
    
    print("\nData Summary:")
    print(df.head(10))






