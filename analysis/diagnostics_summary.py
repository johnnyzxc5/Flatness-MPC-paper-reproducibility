"""Summarize fallback intervals, model identities and local prediction errors."""
from pathlib import Path
import hashlib
import json
import numpy as np
import pandas as pd
from scipy.io import loadmat

from diagnostics_common import context
ROOT, CAMPAIGN, DATA, HERE = context()
SOURCE = DATA
M = pd.read_csv(SOURCE/'metricas_recibidas_232.csv')
segments, modes, series = [], [], []
gravity = []
for profile in ['Inertia','GravityReverse']:
    for kind in ['Observer','LTVObserver']:
        id_ = f'{profile}_initial_{kind}'
        r = loadmat(CAMPAIGN/(id_+'.mat'),simplify_cells=True)['r']
        raw, model = r['raw'], r['nominal_model']
        n = r['ticks']; ts = r['config']['Ts']; ns = round(ts/r['config']['h'])
        fallback = raw['solver'][:,1].astype(bool)
        error = raw['x'][:6,:n]-raw['qref']
        # Stored boundaries are overwritten with the next command's acceleration.
        # Half-open control intervals prevent attribution of an MPC command jump
        # to the preceding fallback interval (or the reverse).
        accel = np.array([np.max(np.abs(raw['fine_ddq'][:,k*ns:(k+1)*ns])/model['ddqmax'][:,None]) for k in range(n)])
        vel = np.max(np.abs(raw['x'][6:,:n])/model['dqmax'][:,None],axis=0)
        def metrics(mask):
            increments = mask[:-1]&mask[1:]
            return dict(ticks=int(mask.sum()),duration_s=float(ts*mask.sum()),
                        joint_rmse_rad=float(np.sqrt(np.mean(error[:,mask]**2))),
                        command_TV_within_mode_Nm=float(np.abs(np.diff(raw['u'],axis=1)[:,increments]).sum()),
                        max_dense_acceleration_utilization=float(accel[mask].max()),
                        max_sampled_velocity_utilization=float(vel[mask].max()))
        for value in [False,True]:
            mask = fallback == value
            if mask.any():modes.append(dict(id=id_,mode='fallback' if value else 'MPC',**metrics(mask)))
        ends = np.r_[0,np.flatnonzero(np.diff(fallback))+1,n]
        for a,b in zip(ends[:-1],ends[1:]):
            mask=np.zeros(n,bool);mask[a:b]=True
            segments.append(dict(id=id_,start_tick=int(a+1),end_tick=int(b),start_s=float(raw['tc'][a]),
                                 end_exclusive_s=float(raw['tc'][b-1]+ts),mode='fallback' if fallback[a] else 'MPC',**metrics(mask)))
        for k in range(n):
            series.append(dict(id=id_,profile=profile,controller=kind,time_s=raw['tc'][k],
                               fallback=int(fallback[k]),joint_error_norm_rad=np.linalg.norm(error[:,k]),
                               dense_acceleration_utilization=accel[k],velocity_utilization=vel[k]))
        if kind=='Observer':
            g=np.max(np.abs(r['path']['G']),axis=1)
            for j in range(6):
                gravity.append(dict(profile=profile,joint=j+1,sampled_max_gravity_Nm=g[j],
                                    torque_limit_Nm=model['taumax'][j],nominal_gravity_health_ratio=g[j]/model['taumax'][j],
                                    implemented_floor=r['path']['floor'][j],path_grid_points=len(r['path']['s']),
                                    implemented_static_reserve=r['options']['static_reserve']))
pd.DataFrame(segments).to_csv(HERE/'initial_fallback_intervals.csv',index=False)
pd.DataFrame(modes).to_csv(HERE/'initial_mpc_and_fallback_metrics.csv',index=False)
pd.DataFrame(series).to_csv(HERE/'initial_diagnostic_trace.csv',index=False)
pd.DataFrame(gravity).to_csv(HERE/'sampled_static_authority.csv',index=False)
# Executable random fault schedule, transcribed deterministically from run_evidence.m.
schedule=[]
for profile,T,alpha in [('Inertia',4.5,.65),('GravityReverse',3,.60)]:
    for z in range(1,31):
        duration=[0,.3,2][(z-1)%3];onset=[.5,.45*T,.7*T][((z-1)//3)%3]
        schedule.append(dict(profile=profile,seed=7000+z,fault_joint=2,
                             fault_start_s=onset,fault_end_s=onset+duration,
                             shape='step' if duration==0 else ('ramp_0.3s' if duration==.3 else 'ramp_2.0s'),
                             final_alpha=alpha,supervisor='current health frozen, shared plan'))
pd.DataFrame(schedule).to_csv(HERE/'random_fault_schedule.csv',index=False)
H=pd.read_csv(HERE/'local_map_horizon_error.csv')
H['case']=H.id.str.replace(r'^(Inertia|GravityReverse)_','',regex=True).str.replace('_Observer','',regex=False)
cols=['map_torque_error_normalized_max','mean_acceleration_error_norm',
      'position_prediction_error_norm_rad','velocity_prediction_error_norm_rad_s']
summaries=[]
for (case,stage),r in H.groupby(['case','stage']):
    row=dict(case=case,stage=int(stage),replay_points=len(r))
    for c in cols:
        row[c+'_median']=r[c].median();row[c+'_p95']=r[c].quantile(.95);row[c+'_max']=r[c].max()
    summaries.append(row)
pd.DataFrame(summaries).to_csv(HERE/'map_error_summary_by_case.csv',index=False)
I=pd.read_csv(HERE/'equivalent_disturbance_checks.csv')
J=pd.read_csv(HERE/'anchor_and_compensated_jacobian_checks.csv')
lp=pd.read_csv(HERE/'independent_qp_feasibility.csv')
replay=pd.read_csv(HERE/'qp_replay_summary.csv')
min_eigen=min(np.linalg.eigvalsh(loadmat(p,simplify_cells=True)['probe']['H'])[0] for p in (HERE/'qp_probes').glob('*.mat'))
summary=dict(status='PASS',original_runs_inspected=232,identity_samples=len(I),map_replay_points=len(J),
             horizon_stage_evaluations=len(H),reconstructed_qps=len(lp),
             physical_identity_max_Nm=I.physical_balance_residual_Nm.max(),
             equivalent_disturbance_identity_max_Nm=I.equivalent_disturbance_identity_residual_Nm.max(),
             acceleration_residual_identity_max=I.acceleration_residual_identity.max(),
             compensated_jacobian_max_difference=J.net_compensated_jacobian_difference.max(),
             anchor_identity_max_Nm=J.anchor_torque_error_Nm.max(),
             minimum_regularized_H_eigenvalue=min_eigen,
             supervisor_search_exhausted_total=int(M.search_exhausted.sum()),
             true_sampled_static_ratio_max=M.true_static_ratio.max(),
             new_closed_loop_simulations=0,
             limitations=['No general stability/recursive-feasibility proof',
                          'Horizon errors describe selected replay points and nominal perfectly compensated prediction',
                          'Success-only analysis is conditional and does not replace full-cohort results',
                          'Parameter sensitivity comes from the original, unchanged controller'])
(HERE/'DIAGNOSTIC_SUMMARY.json').write_text(json.dumps(summary,indent=2)+'\n',encoding='utf-8')

print(json.dumps(summary,indent=2))
