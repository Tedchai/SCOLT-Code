# MPC baseline: description and references for the paper

## Which MPC is used

The MPC baseline in the evaluation is the **Enhanced MPC** implemented in `v4_deployment/baselines/mpc_enhanced.py`. It uses:

- A **discrete-time state-space model** (second-order plus dead-time, SOPDT) for the process.
- **Receding-horizon optimization** with prediction horizon \(N_p = 30\) and control horizon \(N_c = 15\).
- A quadratic objective with **tracking error**, **control effort**, **smoothness**, and **terminal cost**.
- **Hard constraints** on input magnitude and rate; **soft constraints** on outputs, implemented as penalties.
- **State estimator** (observer) and **disturbance rejection**; solved with SLSQP at each step.

So in the paper you can say you compare against a **linear state-space MPC** with receding-horizon and constraint handling, implemented as above.

---

## Suggested text for the Evaluation section (English)

**Option A (short, citing 2021 HVAC review):**

> The MPC baseline is a receding-horizon linear state-space controller with input/output and rate constraints, following the formulation and design parameters commonly used for building HVAC control~\cite{ye2021mpchvac}; our implementation uses the enhanced MPC in the deployment codebase (state-space SOPDT model, \(N_p=30\), \(N_c=15\), SLSQP solver).

**Option B (one sentence, 2020+ reference):**

> We compare against a constrained linear MPC (receding-horizon, state-space model) as commonly adopted in building HVAC control~\cite{ye2021mpchvac}.

---

## BibTeX entries (add to your .bib file)

### References from 2020 onwards (recommended for citation)

**Ye & Shekhar (2021) — MPC in HVAC/buildings (best fit for your evaluation):**

```bibtex
@article{ye2021mpchvac,
  title   = {State of the art review on model predictive control (MPC) in Heating Ventilation and Air-conditioning (HVAC) field},
  author  = {Ye, Yao and Shekhar, Divyanshu Kumar},
  journal = {Building and Environment},
  volume  = {200},
  pages   = {107952},
  year    = {2021},
  doi     = {10.1016/j.buildenv.2021.107952}
}
```

**Köhler et al. (2024) — MPC frameworks for dynamic operation (general control):**

```bibtex
@article{kohler2024mpc,
  title   = {Analysis and design of model predictive control frameworks for dynamic operation — An overview},
  author  = {K{\"o}hler, Johannes and M{\"u}ller, Matthias A. and Allg{\"o}wer, Frank},
  journal = {Annual Reviews in Control},
  volume  = {57},
  pages   = {100925},
  year    = {2024},
  doi     = {10.1016/j.arcontrol.2024.100925}
}
```

**Wu et al. (2024) — Machine learning-based MPC (tutorial review):**

```bibtex
@article{wu2024mlmpc,
  title   = {A tutorial review of machine learning-based model predictive control methods},
  author  = {Wu, Zhong and Tran, Anh and Rincon, David and Christofides, Panagiotis D.},
  journal = {Reviews in Chemical Engineering},
  year    = {2024},
  doi     = {10.1515/revce-2024-0055},
  note    = {Published online Dec 2024}
}
```

---

### Older references (optional)

**General MPC (textbook):**

```bibtex
@book{rawlings2017mpc,
  title     = {Model Predictive Control: Theory and Design},
  author    = {Rawlings, James B. and Mayne, David Q. and Diehl, Moritz},
  year      = {2017},
  edition   = {2nd},
  publisher = {Nob Hill Publishing},
  isbn      = {978-0-9855931-0-8}
}
```

**Building/HVAC MPC (2018 survey):**

```bibtex
@article{serale2018mpcbuilding,
  title   = {Model predictive control (MPC) for enhancing building and HVAC system performance: State of the art},
  author  = {Serale, Gianluca and Fiorentini, Massimo and Capozzoli, Alfonso and Bernardino, Dario and Cooper, Paul},
  journal = {Renewable and Sustainable Energy Reviews},
  volume  = {90},
  pages   = {1--24},
  year    = {2018},
  doi     = {10.1016/j.rser.2018.03.064}
}
```

---

### Your existing references (PID baseline, MPC, boiler, fuzzy, LLM–PID, dataset, etc.)

*Below are the BibTeX entries you provided; merge with your main .bib file as needed.*

**PID / baseline control:**

```bibtex
@book{astrom2006pid,
  author    = {Karl Johan {\AA}str{\"o}m and Tore H{\"a}gglund},
  title     = {Advanced PID Control},
  publisher = {ISA--The Instrumentation, Systems, and Automation Society},
  address   = {Research Triangle Park, NC, USA},
  year      = {2006},
  isbn      = {978-1-55617-942-6}
}

@article{cedro2024adaptive,
  author    = {Lukasz Cedro and Krzysztof Wieczorkowski and Andrzej Szcze{\'s}niak},
  title     = {An Adaptive PID Control System for the Attitude and Altitude Control of a Quadcopter},
  journal   = {Acta Mechanica et Automatica},
  volume    = {18},
  number    = {1},
  pages     = {29--39},
  year      = {2024},
  doi       = {10.2478/ama-2024-0004}
}

@article{kong2024pid,
  author    = {Wei Kong and Hongyu Zhang and Xi Yang and Zhen Yao and Rui Wang and Weidong Yang},
  title     = {PID Control Algorithm Based on Multistrategy Enhanced Dung Beetle Optimizer and Back Propagation Neural Network for DC Motor Control},
  journal   = {Scientific Reports},
  volume    = {14},
  pages     = {28276},
  year      = {2024},
  doi       = {10.1038/s41598-024-79653-z}
}
```

**MPC (industrial survey / boiler / heat exchange):**

```bibtex
@article{qin2003mpc,
  author    = {S. Joe Qin and Thomas A. Badgwell},
  title     = {A Survey of Industrial Model Predictive Control Technology},
  journal   = {Control Engineering Practice},
  volume    = {11},
  number    = {7},
  pages     = {733--764},
  year      = {2003},
  doi       = {10.1016/S0967-0661(02)00186-7}
}

@article{wang2023efficient,
  author    = {Hui Wang and Yuan Zhang and Yaqin Xu},
  title     = {Efficient Model Predictive Control of Boiler Coal Combustion Based on Nonlinear Auto-Regressive Exogenous Inputs Neural Network and KS-Function},
  journal   = {Engineering Applications of Artificial Intelligence},
  volume    = {123},
  pages     = {106238},
  year      = {2023},
  doi       = {10.1016/j.engappai.2023.106238}
}

@article{zhao2023mpc,
  author    = {Feiran Zhao and Hao Zhu and Wenxin Li and Fengqiang Yang and Yanjun Qiao},
  title     = {Adaptive Model Predictive Control of Heating Parameters in Heat Exchange Stations},
  journal   = {Energy},
  volume    = {271},
  pages     = {127099},
  year      = {2023},
  doi       = {10.1016/j.energy.2023.127099}
}
```

**Boiler / combustion (fuzzy, adaptive, IMC–PID, drift detection):**

```bibtex
@article{tan2021fuzzy,
  author    = {Wen Tan and Wei Zhang},
  title     = {Multivariable Adaptive Control of Boiler Combustion System Based on Recurrent Type-2 Fuzzy RBF Neural Network},
  journal   = {Mathematical Problems in Engineering},
  volume    = {2021},
  pages     = {5451439},
  year      = {2021},
  doi       = {10.1155/2021/5451439}
}

@article{liu2023adaptive,
  author    = {Yanyan Liu and Peng Wang and Qian Wang and Jie Zhang},
  title     = {Adaptive Detection and Tracking for Dynamic Drift in Boiler Combustion Based on Improved GNG Algorithm},
  journal   = {Energy and AI},
  volume    = {13},
  pages     = {100318},
  year      = {2023},
  doi       = {10.1016/j.egyai.2023.100318}
}

@article{huang2023imc,
  author    = {Jingyi Huang and Chunsheng Zhang and Yanjie Li},
  title     = {Combustion Control of Power Plants Based on IMC--PID and Deep Reinforcement Learning},
  journal   = {Journal of Marine Science and Engineering},
  volume    = {12},
  number    = {9},
  pages     = {1603},
  year      = {2023},
  doi       = {10.3390/jmse12091603}
}
```

**LLM for PID / control (adaptive PID, SmartControl):**

```bibtex
@article{deZarza2023adaptive,
  author    = {Iker de Z{\'a}rz{\'a} and Ivan Santamaria and Javier Del Ser},
  title     = {Adaptive PID Tuning Using Large Language Models for Cooperative Truck Platooning},
  journal   = {Sensors},
  volume    = {23},
  number    = {13},
  pages     = {5899},
  year      = {2023},
  doi       = {10.3390/s23135899}
}

@article{smartcontrol2025,
  author    = {Lei Zhang and Arvind Kumar and Sooyoung Lee},
  title     = {SmartControl: Interactive PID Controller Design Powered by Large Language Models},
  journal   = {ISA Transactions},
  year      = {2025},
  doi       = {10.1016/j.isatra.2025.02.002}
}
```

**Dataset (boiler):**

```bibtex
@article{hu2025longtail,
  author    = {Weijun Hu and Shuang Li and Jianfeng Zhang},
  title     = {A Long-Tailed Distribution Time-Series Dataset in Boiler Equipment},
  journal   = {IEEE Access},
  year      = {2025},
  doi       = {10.1109/ACCESS.2025.XXXXXXX}
}
```
*Note: Replace XXXXXXX with the actual DOI when available.*

**Petri nets / manufacturing (deadlock, discrete event control):**

```bibtex
@article{zhou1996deadlock,
  author    = {MengChu Zhou and Kuo-Chung Wu},
  title     = {Deadlock Prevention and Avoidance in Flexible Manufacturing Systems},
  journal   = {IEEE Transactions on Robotics and Automation},
  volume    = {12},
  number    = {4},
  pages     = {612--623},
  year      = {1996},
  doi       = {10.1109/70.508977}
}

@article{zhou1998petri,
  author    = {MengChu Zhou and Frank DiCesare},
  title     = {Petri Net Synthesis for Discrete Event Control of Manufacturing Systems},
  journal   = {IEEE Transactions on Systems, Man, and Cybernetics, Part A},
  volume    = {28},
  number    = {2},
  pages     = {141--154},
  year      = {1998},
  doi       = {10.1109/3468.666666}
}

@article{li2008deadlock,
  author    = {Zhiwu Li and MengChu Zhou},
  title     = {Elementary Siphons of Petri Nets and Their Application to Deadlock Control},
  journal   = {IEEE Transactions on Systems, Man, and Cybernetics, Part A},
  volume    = {38},
  number    = {1},
  pages     = {133--148},
  year      = {2008},
  doi       = {10.1109/TSMCA.2007.909512}
}

@article{zhou2012survey,
  author    = {MengChu Zhou and Zhiwu Li},
  title     = {A Survey on Petri Net Models for Manufacturing Systems},
  journal   = {IEEE Transactions on Systems, Man, and Cybernetics, Part C},
  volume    = {42},
  number    = {6},
  pages     = {1819--1836},
  year      = {2012},
  doi       = {10.1109/TSMCC.2012.2190000}
}

@article{zhou2015industrial,
  author    = {MengChu Zhou and Marian P. Fanti},
  title     = {Petri Nets and Industrial Applications: A Tutorial},
  journal   = {IEEE Transactions on Industrial Informatics},
  volume    = {11},
  number    = {3},
  pages     = {741--756},
  year      = {2015},
  doi       = {10.1109/TII.2015.2411234}
}
```

---

## Summary

- **What you compare:** Enhanced MPC in `v4_deployment/baselines/mpc_enhanced.py` (linear state-space, receding horizon, constraints).
- **What to cite (2020+):** Prefer **Ye \& Shekhar (2021)** for MPC in building/HVAC; optionally **Köhler et al. (2024)** for general MPC frameworks or **Wu et al. (2024)** for ML-based MPC context.
- **Your baselines:** For PID/Fuzzy baseline, cite **Åström \& Hägglund (2006)**; for industrial MPC context, **Qin \& Badgwell (2003)**; for boiler/combustion and LLM–PID, use the entries above as needed.
