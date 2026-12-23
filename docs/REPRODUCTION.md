# Reproduction details

This page has everything needed to repeat the study and check its numbers. If you want to understand the idea first, start with the [tutorials](../tutorials/README.md).

This repository generates the 232 benchmark simulations, three paper tables, two main figures, and supplementary numerical diagnostics. It contains the model, controller and supervisor implementations, trajectory endpoints, fault/uncertainty schedules and random seeds. **Recorded simulation traces and raw result archives are not distributed.** Small aggregate reference tables and reference figures are included for comparison.

## 1. Generate simulations locally

Use MATLAB R2026a with Optimization Toolbox and Robotics System Toolbox. The original Windows x64 MEX kernels are provided; on another platform, use MATLAB Coder and a configured compiler to build them first. Simulink and Parallel Computing Toolbox are not required.

```matlab
run_reproduction('build')     % optional on the recorded Windows host; required when rebuilding
run_reproduction('validate')  % independent dynamics/QP/observer checks
run_reproduction('smoke')     % 8 full-length trial runs
run_reproduction('campaign')  % generate/resume all 232 runs
```

The wrapper generates the two MATLAB trajectory input files from `config/trajectory_endpoints.json` and stages source under `.runtime/simulation_workspace/`. Each simulation is saved locally with its hash and metadata. Source and reference files remain unchanged. The completed campaign folder is under `.runtime/simulation_workspace/benchmark_evidence/results/campaign_...`; its current path is also recorded in the adjacent `latest_campaign.json`.

## 2. Generate tables and figures

Use Python 3.10 or newer:

```powershell
python -m pip install -r requirements.txt
python reproduce.py check
python reproduce.py analyze
python reproduce.py figures
```

`analyze` automatically selects the locally generated campaign, or accepts `--campaign path/to/campaign`. It checks all run hashes and pairing, recalculates control-grid and dense-grid metrics, computes the descriptive bootstrap intervals, and exports the three paper tables and figure inputs. Table II includes the reference-motion and reference-hold TV windows; Table III includes all 32 parameter-sensitivity results and constraint status. `figures` generates the two main paper figures from those calculated inputs. Use `python reproduce.py figures --include-window-tv` to also generate the supplementary TV-window plot. All analysis outputs are written to ignored `results/`.

Numerical and timing results are measured anew. Wall-clock timings depend on the machine and load. Small aggregate CSVs in `reference/` preserve paper values as comparison targets, without requiring identical timing results on another host.

## 3. Reproduce supplementary diagnostics

After the campaign and analysis have completed, reconstruct the model/QP diagnostics in MATLAB:

```matlab
run_reproduction('diagnostics')
```

Then calculate the success-conditioned bootstrap, independent QP feasibility, fallback intervals, prediction-error summaries, fault schedule, quintic extrema and timer checks:

```powershell
python reproduce.py diagnostics
```

The MATLAB step replays 48 QPs and 156 selected Flatness control instants, evaluates 2,340 prediction stages and checks model identities at 2,784 sampled states. It uses the locally generated campaign and the original frozen controllers. These are offline numerical diagnostics; no additional closed-loop campaign or modified controller is required. See [diagnostic definitions and limits](DIAGNOSTICS.md).

## Files

```text
simulation/frozen/    controller/model sources and original Windows MEX kernels
config/              trajectory endpoints and recorded final configuration
run_reproduction.m   isolated build/validation/smoke/full-campaign launcher
analysis/            local MAT processing, statistics, diagnostics, tables and figures
analysis/matlab/     model and QP reconstruction from the locally generated campaign
reference/           small paper-level and diagnostic aggregate comparisons
figures/reference/   two main paper figures and a supplementary TV-window plot
tools/               source/configuration integrity verification
provenance/          source identities and validation receipts
```

## The campaign

The final campaign has 232 runs: `(54 cases + 4 integration-step repetitions) x 2 paths x 2 controllers`. Random uncertainty uses seeds 7001-7030 per path with paired realizations. The controller labels are `Observer` (corrected Flatness plus observer) and `LTVObserver`. The definitive executable design is `simulation/frozen/benchmark_evidence/run_evidence.m`; `config/recorded_protocol.json` records its settings. Legacy-named source folders are retained as dependencies of that frozen implementation, not as additional benchmark campaigns to execute.

## Notes on the method

The source campaign evaluates 54 conditions per path and controller, then repeats four selected conditions with 0.5-ms plant integration: 232 simulations in total. Each run lasts 10 s with a 20-ms controller update; the ordinary plant integration uses RK4 at 1 ms. Seeds, controller order, faults, model perturbations, health estimation errors, initial offsets and convergence cases are defined explicitly in run_evidence.m. Current estimated effectiveness is held over the prediction horizon.

Trajectory geometry is specified by two endpoint vectors in config/trajectory_endpoints.json. The wrapper writes minimal local TrajectoryData.q files containing those endpoints because the frozen trajectory function uses only its first and last columns. Path B reverses the historical Gravity endpoints. These generated MAT inputs have different binary hashes from the historical full trajectory files, but identical numerical endpoints. The original paper campaign hash is provenance, not an expected cross-host folder name. A staged workspace retains its generated inputs for resumable campaigns; changing source, kernels or endpoint inputs changes campaign identity.

run_reproduction('campaign') creates every MAT file locally and an adjacent hash/metric JSON, followed by metrics.csv and finished.json. python reproduce.py analyze processes those local outputs, verifies both controller realizations share the same exogenous inputs, and recalculates all control-grid and dense-grid quantities. It exports all_metrics, summary tables, window decompositions, transient figure traces, timing and integration-refinement metrics. No downloaded simulation data are needed.

The bootstrap uses 10,000 descriptive percentile resamples with seeds 20261018 and 20261019 and the original metric/draw order. Paired percentage change is the arithmetic mean of within-pair percentages; it differs from percentage change between arithmetic means. Tracking metrics are restricted to moving reference samples, whereas full-run command metrics include holding. TV increments crossing a window boundary are tracked separately. Numerical violations are assessed on the stored integration grid.

The two main controller labels are Observer and LTVObserver. Full-update latency includes observation, supervision, model and QP, and excludes plant integration. Initial preparation is measured separately. Timing is not expected to match the paper across hosts or executions.

Ordinary outputs stay in .runtime/ and results/, both ignored by Git. The original sources and small paper-level references remain unchanged. Full regeneration is separate from a smoke validation; docs/VALIDATION.md records what has actually been executed.

The current paper uses three tables and two main figures. The former TV-window plot is retained as a supplementary output (`python reproduce.py figures --include-window-tv`); its numerical results are now rows of Table II. Table III exports all parameter-sensitivity cases and constraint violations.

For supplementary prediction/model diagnostics, run `run_reproduction('diagnostics')` in MATLAB after completing the campaign, followed by `python reproduce.py diagnostics`. Both default to the campaign selected by the runtime's latest_campaign.json. An existing completed local campaign can be selected explicitly with `run_reproduction('diagnostics', '/path/to/campaign')` and `python reproduce.py diagnostics --campaign /path/to/campaign`. Python accepts `--data` for the calculated CSV folder and `--out` for the corresponding MATLAB diagnostic output folder; use the same campaign in all steps. Full QP probes and trace intermediates remain local, under ignored results/.
