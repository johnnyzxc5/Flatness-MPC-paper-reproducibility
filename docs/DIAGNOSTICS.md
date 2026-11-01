# Supplementary numerical diagnostics

Run the full campaign and Python analysis first. Then execute `run_reproduction('diagnostics')` in MATLAB and `python reproduce.py diagnostics`. Generated MAT/QP probes, prediction traces and intermediate CSVs stay in ignored `results/diagnostics/`. No recorded simulation download is needed.

## Success-conditioned comparison

`success_pair_sensitivity.csv` keeps the full random cohort and separately selects pairs where both controllers meet the original terminal criterion. It reports within-pair changes, arithmetic means and descriptive percentile-bootstrap intervals for 10-s, reference-motion, reference-hold and final-second windows. The bootstrap uses 10,000 draws with seed 20261101, no multiplicity correction, and the fixed loop/order in diagnostics_statistics.py. The conditioned analysis is a sensitivity analysis; it does not replace the full cohort or identify a causal mechanism. The reference uses 27 successful pairs on Path A and 24 on Path B.

## QP and fallback

MATLAB reconstructs 48 existing QPs: 12 specified ticks for each path/controller in the initial-offset case. Python independently checks linear feasibility using HiGHS, reports the minimum common normalized relaxation, and tests removal of each constraint block. These checks diagnose the implemented realization, not LTV MPC as a general family.

`initial_fallback_intervals.csv` and `initial_mpc_and_fallback_metrics.csv` separate the modes actually applied. Dense acceleration is assigned to half-open control intervals: stored boundaries can already contain the next command's acceleration. Mode-specific errors occur at different states and times and are not causal performance comparisons. The code includes the affine acceleration offset; reference-anchored local acceleration constraints can nevertheless mispredict nonlinear plant acceleration away from the reference.

## Equivalent torque disturbance

For the simulated plant `M_r qdd + b_r = Lambda u`, define the equivalent nominal-model disturbance

```text
d_eq = (M_r - M_n) qdd + (b_r - b_n) + (Lambda_hat - Lambda) u
M_n qdd + b_n = Lambda_hat u - d_eq.
```

This is an identity grouping model and health mismatch, not an additional simulated external force. The compensated predictor freezes `d_hat` and uses `M_n^-1(tau_plan - d_hat - b_n)`. Its acceleration residual is `M_n^-1(d_hat - d_eq)`. Model identity checks evaluate 12 stored states in each of 232 runs. Jacobian checks compare the compensated model at `(x_ref, tau_ref + d_hat)` with the nominal model at `(x_ref, tau_ref)`, keeping `d_hat` fixed. These identities do not establish estimator convergence or perfect cancellation in the plant.

## Local map accuracy

The replay selects eight named cases per path and explicit control instants in check_prediction_models.m: 156 points and 15 stages per point. It compares the virtual predictor with nonlinear nominal integration under the same held net torque, assuming perfect cancellation only to isolate map error. Torque-map error is also compared against inverse dynamics along the virtual states. Results are stored in local_map_horizon_error.csv and summarized by case/stage in map_error_summary_by_case.csv.

This is a selected diagnostic sample, not a random statistical cohort or a guarantee. The anchor identity is exact to numerical precision, while errors can grow along the open-loop prediction horizon. Measured closed-loop tracking with feedback every 20 ms is a different quantity.

## Plans, authority, fault schedule and timers

The remaining outputs check sampled static gravity authority, the 60-seed fault schedule against 120 paired runs, all 244 realized initial/replanned quintics using their polynomial critical points, and timer arithmetic from 232 stored runs. Polynomial checks use floating-point root finding with tolerance 1e-8; torque constraints remain grid-evaluated. The static authority check is over the sampled nominal path and evaluated plants, not the full joint-space box.

Preparation is measured once before the control loop; the first update remains in update percentiles, maxima and deadline counts. Initialization plus the first update is exported separately. New host timings may differ from the reference values.

The campaign never exhausted the supervisor search. Retaining the prior profile in that branch has no demonstrated safety guarantee. The repository supplies no terminal-set, invariance, closed-loop stability or recursive-feasibility certificate.

Only small aggregate diagnostic reference tables are distributed. The tested but unadopted controller experiment from development is not required by the paper or included in the published simulation path.
