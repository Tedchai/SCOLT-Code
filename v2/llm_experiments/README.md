# LLM Experiments for SCOTL Controller

This folder contains all experiments and results related to testing different LLM configurations for the SCOTL controller.

## Folder Structure

```
llm_experiments/
├── README.md                           # This file
├── llm_comparison_demo.py              # Main demo script (simulated LLMs)
├── llm_demo_results/                   # Demo results folder
│   └── llm_strategy_comparison.png     # Strategy comparison plot
├── results/                            # All experiment results
│   ├── llm_comparison_demo_results.csv # Demo results data
│   ├── controller_comparison.png       # Controller comparison plot
│   └── reality_check_comparison.png    # Reality check comparison
└── scripts/                            # Setup and test scripts
    ├── setup_llm_demo.py               # Demo setup script
    └── setup_real_llm_test.py          # Real LLM test script
```

## Quick Start

### 1. Run Demo (No API Keys Required)
```bash
python llm_comparison_demo.py
```
This runs a simulation comparing different LLM strategies.

### 2. Test with Real LLMs
```bash
# First set up API keys (see docs/LLM_Setup_Guide.md)
python scripts/setup_real_llm_test.py
```

### 3. Run Full Comparison
```bash
python experiments/llm_comparison_experiment.py
```

## Key Results

Based on the demo results:
- **Claude-3**: Best performance (624.29 IAE)
- **GPT-4**: Strong performance (751.25 IAE) 
- **GPT-3.5-turbo**: Current default (813.27 IAE)
- **TinyLlama**: Competitive local option (888.51 IAE)

## Documentation

See `docs/` folder for:
- `LLM_Setup_Guide.md` - How to set up API keys
- `LLM_Comparison_Analysis.md` - Detailed analysis
- `LLM_Comparison_Results_Analysis.md` - Results analysis

## Next Steps

1. Set up Claude-3 API key for best performance
2. Run real LLM comparison experiments
3. Test hybrid approaches combining multiple LLMs
4. Optimize prompts for control systems

