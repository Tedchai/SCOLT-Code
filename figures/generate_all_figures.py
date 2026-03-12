"""
Generate all figures for the project in one run.
Only single-panel evaluation figures (no combined multi-panel PDFs).
No control flowchart, boiler, or SCOLT flowchart PNGs.
"""
import os
import sys

FIG_DIR = os.path.dirname(os.path.abspath(__file__))
os.makedirs(FIG_DIR, exist_ok=True)

sys.path.insert(0, FIG_DIR)
os.chdir(FIG_DIR)


def main():
    print("=== Evaluation figures (control performance, fairness/robustness, deployability) ===")
    import evaluation_figures
    evaluation_figures.fig_control_performance_a(os.path.join(FIG_DIR, 'Energy consumption.pdf'))  # % of baseline
    evaluation_figures.fig_control_performance_a(os.path.join(FIG_DIR, 'Energy consumption (t_h).pdf'), use_th=True, boiler_capacity_th=410.0)  # t/h (410 t/h boiler)
    evaluation_figures.fig_control_performance_b(os.path.join(FIG_DIR, 'Comfort violations.pdf'))
    evaluation_figures.fig_control_performance_c(os.path.join(FIG_DIR, 'Control smoothness.pdf'))
    evaluation_figures.fig_fairness_robustness_a(os.path.join(FIG_DIR, 'Fairness performance across buildings.pdf'))
    evaluation_figures.fig_fairness_robustness_b(os.path.join(FIG_DIR, 'Robustness under perturbed inputs.pdf'))
    evaluation_figures.fig_deployability_a(os.path.join(FIG_DIR, 'Controller latency and memory.pdf'))
    evaluation_figures.fig_deployability_b(os.path.join(FIG_DIR, 'Operational stability (1 week).pdf'))

    print("=== Evaluation summary table (Excel-like PDF) ===")
    import evaluation_summary_table
    evaluation_summary_table.draw_summary_table(os.path.join(FIG_DIR, 'Evaluation summary table.pdf'))

    print("=== Parameter sensitivity (homogenizable pattern) ===")
    try:
        import parameter_sensitivity_figure
        parameter_sensitivity_figure.draw_sensitivity_table(
            os.path.join(FIG_DIR, 'Parameter sensitivity (homogenizable pattern).pdf'))
    except Exception as e:
        print("  Skip (run line sweep experiments first):", e)

    print("Done. Evaluation PDFs, summary table, and parameter sensitivity generated in:", FIG_DIR)


if __name__ == '__main__':
    main()
