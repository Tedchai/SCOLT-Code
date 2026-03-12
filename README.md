# SCOLT — Semantic Control with Large Language Models

**SCOLT** is an LLM-based adaptive control framework for building/HVAC and industrial process control. It combines semantic reasoning with a multi-layer safety architecture to achieve MPC-level performance with lower energy consumption.

## Key Features

- **LLM-based semantic control**: Natural language reasoning for process tuning
- **Industrial baselines**: Rule-based, PID+Fuzzy, MPC comparison
- **4-layer safety watchdog**: Bounds, rate limits, fallback PID, audit logging
- **Deployment-ready**: Latency profiling, Lyapunov stability analysis

## Project Structure

```
Cursior/
├── v4_deployment/           # Main deployment code
│   ├── controllers/         # SCOLT LLM controller
│   ├── baselines/           # Adaptive PID, MPC
│   ├── comparison/          # Algorithm comparison experiments
│   └── docs/                # Documentation
├── figures/                 # Evaluation figure generation scripts
├── qualification exam prepare/  # Paper LaTeX and architecture docs
└── experimental_setup_section.tex   # Reproducibility section for paper
```

## Quick Start

### 1. Install dependencies

```bash
pip install -r requirements.txt
```

### 2. Run controller comparison

```bash
cd v4_deployment
python comparison/run_comparison.py
```

Output: `comparison/results/comparison_metrics.csv`, `comparison_summary.txt`

### 3. (Optional) SCOLT with LLM

Set `OPENAI_API_KEY` for full SCOLT behavior. Without it, SCOLT is skipped and other controllers still run.

### 4. Generate evaluation figures

```bash
python figures/algorithm_line_figure.py
python figures/algorithm_comparison_figure.py
```

## Metrics

| Metric | Description |
|--------|-------------|
| energy_pct | Mean control effort (normalized) |
| comfort_violations_per_week | Steps where \|y − setpoint\| > band |
| smoothness | 0–1, higher = smoother control |
| latency_ms | Average step computation time |

## Experimental Setup

See `experimental_setup_section.tex` for hardware/software environment and reproducibility details.

## License

MIT License — see [LICENSE](LICENSE).

## Citation

If you use this code in your research, please cite the associated SCOLT/BuildSys work.
