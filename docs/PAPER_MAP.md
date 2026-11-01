# Paper to generator map

| Paper component | Generator or configuration |
|---|---|
| Dynamics and ZOH | simulation/frozen/benchmark/ftmpc_dynamics.m, +ftmpc/model.m, +ftmpc/linearize.m |
| Flatness/LTV predictors and QP | simulation/frozen/benchmark_v6/+ftv6/step.m |
| Disturbance observer | simulation/frozen/benchmark_v6/+ftv6/update_observer.m |
| Timing supervisor | simulation/frozen/benchmark_v5/+ftv5/govern.m and check_plan.m |
| Trajectories | config/trajectory_endpoints.json, wrapper-generated MATLAB inputs, +ftmpc/reference.m |
| 232-run design and seeds | simulation/frozen/benchmark_evidence/run_evidence.m |
| Recorded settings | config/recorded_protocol.json |
| Table I | analysis/export_tables.py, model and protocol of generated campaign |
| Table II, including reference-motion/hold TV | analysis/recompute.py, paired and window summaries, analysis/export_tables.py |
| Table III, complete parameter sensitivity | analysis/export_tables.py using familias_deterministas_completas.csv |
| Figures 1–2 | analysis/generate_figures.py using the locally calculated transient/retiming CSVs |
| Supplementary TV-window figure | analysis/generate_figures.py --include-window-tv; values appear in Table II |
| Sensitivity, initial/health errors, numerical refinement | analysis/recompute.py applied to all generated runs |
| Success-conditioned paired TV and bootstrap | analysis/diagnostics_statistics.py |
| Initial-offset MPC/fallback intervals and independent QP feasibility | analysis/matlab/replay_initial_qps.m, analysis/diagnostics_statistics.py and diagnostics_summary.py |
| Equivalent disturbance identities and compensated Jacobian | analysis/matlab/check_prediction_models.m |
| Local affine-map horizon error | analysis/matlab/check_prediction_models.m, analysis/diagnostics_summary.py |
| Realized phase-profile extrema, fault schedule and timer boundaries | analysis/diagnostics_plans.py and diagnostics_summary.py |

Path A is Inertia (4.5 s); Path B is GravityReverse (3 s). These historical names do not establish dynamic dominance. Observer means the final corrected Flatness with observer; LTVObserver means the LTV comparator. No alternate experimental campaign is required.
