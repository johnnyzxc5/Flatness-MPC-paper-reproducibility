"""Paired-success sensitivity and independent feasibility of reconstructed QPs."""
from pathlib import Path
import hashlib
import json
import numpy as np
import pandas as pd
from scipy.io import loadmat
from scipy.optimize import linprog

from diagnostics_common import context
ROOT, CAMPAIGN, DATA, HERE = context()
M = pd.read_csv(DATA / 'metricas_recibidas_232.csv')
W = pd.read_csv(DATA / 'ventanas_recalculadas.csv')
KINDS = ['Observer', 'LTVObserver']
receipts = []
rng = np.random.default_rng(20261101)
results = []
for profile in ['Inertia', 'GravityReverse']:
    r = M.loc[(M.profile == profile) & (M.block == 'random')]
    goals = r.pivot(index='case_name', columns='controller', values='goal_reached')
    success = goals.index[goals.eq(1).all(axis=1)]
    for cohort, cases in [('all_pairs', goals.index), ('both_terminal_success', success)]:
        for window in ['all', 'motion', 'hold', 'tail']:
            a = W.loc[(W.profile == profile) & (W.block == 'random') & (W.window == window) & W['case'].isin(cases)]
            for metric in ['TV', 'slew', 'rmse', 'velocity_rms']:
                pair = a.pivot(index='case', columns='controller', values=metric).sort_index()
                f, l = [pair[k].to_numpy() for k in KINDS]
                change = 100 * (f / l - 1)
                draws = rng.integers(0, len(pair), size=(10000, len(pair)))
                ci = np.quantile(change[draws].mean(axis=1), [.025, .975])
                results.append(dict(profile=profile, cohort=cohort, window=window, metric=metric,
                                    pairs=len(pair), flatness_mean=f.mean(), ltv_mean=l.mean(),
                                    paired_change_percent=change.mean(), ci_low=ci[0], ci_high=ci[1],
                                    percent_between_means=100*(f.mean()/l.mean()-1)))
pd.DataFrame(results).to_csv(HERE / 'success_pair_sensitivity.csv', index=False)
# Preserve a complete, compact sensitivity table, without selecting favorable cases.
S = pd.read_csv(DATA / 'familias_deterministas_completas.csv')
S.loc[S.block == 'sensitivity'].to_csv(HERE / 'complete_parameter_sensitivity.csv', index=False)
M.loc[M.block == 'random', ['id','profile','case_name','controller','reference_motion_end_s','replans',
                           'search_exhausted','goal_reached','preparation_ms','first_tick_ms',
                           'full_tick_p95_ms','full_tick_max_ms','deadline_exceedances']].to_csv(
                               HERE / 'arrival_and_timer_checks.csv', index=False)

lp_rows = []
qp_dir = HERE / 'qp_probes'
for file in sorted(qp_dir.glob('*.mat')):
    p = loadmat(file, simplify_cells=True)['probe']
    A, b = p['A'], p['rhs']
    scale = 1 / np.sqrt(np.diag(p['H']))
    aa = A * scale
    n = aa.shape[1]
    groups = np.array(['torque'] * 180 + ['position'] * 90 + ['velocity'] * 90 + ['acceleration'] * 90
                      + ['position'] * 90 + ['velocity'] * 90 + ['acceleration'] * 90
                      + ['first_move_acceleration'] * (len(b)-720))
    assert len(groups) == len(b)
    options = dict(primal_feasibility_tolerance=1e-9, dual_feasibility_tolerance=1e-9)
    fit = linprog(np.zeros(n), A_ub=aa, b_ub=b, bounds=[(None,None)]*n,
                  method='highs', options=options)
    phase = linprog(np.r_[np.zeros(n),1], A_ub=np.c_[aa,-np.ones(len(b))], b_ub=b,
                    bounds=[(None,None)]*n+[(0,None)], method='highs', options=options)
    assert phase.success
    q = dict(id=str(p['id']), tick=int(p['k']), time_s=float(p['time']),
             original_fallback=int(p['original_solver'][1]), replay_fallback=int(p['replay_log'][1]),
             independent_lp_feasible=bool(fit.success), lp_status=int(fit.status),
             minimum_max_normalized_relaxation=float(phase.x[-1]))
    group_error = np.maximum(aa @ phase.x[:-1]-b,0)
    for group in np.unique(groups):
        q['required_relaxation_'+group] = float(group_error[groups==group].max())
        if not fit.success:
            keep = groups != group
            test = linprog(np.zeros(n), A_ub=aa[keep], b_ub=b[keep], bounds=[(None,None)]*n,
                           method='highs', options=options)
            q['feasible_without_'+group] = bool(test.success)
    lp_rows.append(q)
pd.DataFrame(lp_rows).to_csv(HERE / 'independent_qp_feasibility.csv', index=False)

checks = []
for record in json.loads((ROOT/'provenance/source_manifest.json').read_text(encoding='utf-8')):
    same = hashlib.sha256((ROOT/'simulation/frozen'/record['path']).read_bytes()).hexdigest() == record['sha256']
    assert same, record['path']
    checks.append(same)
receipt = dict(status='PASS', original_sources_unchanged=len(checks), metric_rows=len(M),
               success_sensitivity_rows=len(results), independent_qp_probes=len(lp_rows),
               bootstrap=dict(kind='descriptive percentile',resamples=10000,seed=20261101,
                              multiplicity_adjustment=False, success_filter='both controllers meet original terminal criterion'),
               scope='Existing outputs and QP reconstruction; no new closed-loop campaign in this script')
(HERE/'analysis_receipt.json').write_text(json.dumps(receipt,indent=2)+'\n',encoding='utf-8')
print(json.dumps(receipt))
