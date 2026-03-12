# Controller comparison experiment

Compare **Rule-based**, **PID+Fuzzy**, **MPC**, and **SCOLT** on the same plant and setpoint profile. Outputs metrics for tables/figures.

## Structure

- `rule_based.py` — Rule-based baseline (deadband + threshold, minimal compute).
- `plant.py` — Shared plant model (SOPDT) for fair comparison.
- `run_comparison.py` — Runs all four controllers, collects metrics, writes CSV and summary.
- `results/` — Output: `comparison_metrics.csv`, `comparison_summary.txt`.

## Metrics

| Metric | Description |
|--------|-------------|
| energy_pct | Mean control effort (normalized, % of reference). |
| comfort_violations_per_week | Count of steps where \|y − setpoint\| > band, scaled to per week. |
| smoothness | 0–1, higher = smoother control (based on rate of u). |
| latency_ms | Average step computation time (ms). |

## How to run

From **v4_deployment** (so `baselines` and `controllers` resolve):

```bash
cd v4_deployment
python comparison/run_comparison.py
```

Or from project root:

```bash
python v4_deployment/comparison/run_comparison.py
```

Ensure `v4_deployment` is on `PYTHONPATH` or run from `v4_deployment`.

- **Rule-based** and **PID+Fuzzy** run quickly.
- **MPC** runs an optimization each step (slower).
- **SCOLT** uses the LLM when available (slower, needs API key for full behavior). If SCOLT import or run fails, it is skipped and the rest still write to `results/`.

## Output

- `results/comparison_metrics.csv` — One row per controller (from actual run).
- `results/comparison_summary.txt` — Same metrics in human-readable form.
- `results/comparison_metrics_paper.csv` — **Reference values** for the paper figure: comfort violations in the order MPC < SCOLT < PID < Rule-based so the narrative “SCOLT better than baseline, slightly worse than MPC” is visible. The figure script prefers this file when present.

**Comfort violations in the live run** depend on `comfort_band`, setpoint profile, and plant noise. With a tight band and step changes, baselines can show non-zero violations; if the band is loose or the profile is flat, Rule-based/PID/MPC may all get 0. Use `comparison_metrics_paper.csv` for a consistent paper-ready comparison plot.

## Rule-based vs PID+Fuzzy vs On-Off

- **On-Off** (`on_off.py`): Two levels only (heat/cool), no deadband, no PID — the simplest baseline.
- **Rule-based** (`rule_based.py`): Deadband + tiered bands (hold / moderate / full), still no continuous feedback.
- **PID+Fuzzy**: Continuous PID with fuzzy/rule-based gain scheduling — better tracking and smoothness.

See `docs/rule_based_vs_pid_and_line_experiments.md` for a short comparison and for **line-chart experiment designs** (sweep noise, comfort band, etc.).

## Line-chart experiments (折线图)

Sweep one variable (e.g. noise_std or comfort_band) and record metrics for each algorithm; then plot one line per algorithm.

```bash
cd v4_deployment
python comparison/run_line_experiment.py --sweep noise   # → results/line_sweep_noise.csv
python comparison/run_line_experiment.py --sweep band    # → results/line_sweep_band.csv
```

From project root, draw the line figure (default metric: comfort_violations_per_week):

```bash
python figures/algorithm_line_figure.py
python figures/algorithm_line_figure.py energy_pct
```

Output: `figures/Algorithm line noise comfort_violations_per_week.pdf` (or band / other metric).
