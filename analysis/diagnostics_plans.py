"""Check realized quintic extrema, fault schedule and recorded timer arithmetic."""
from pathlib import Path
import json
import numpy as np
import pandas as pd
from scipy.io import loadmat

from diagnostics_common import context
ROOT, CAMPAIGN, DATA, HERE = context()
CAM=CAMPAIGN
M=pd.read_csv(DATA/'metricas_recibidas_232.csv').set_index('id')
schedule=pd.read_csv(HERE/'random_fault_schedule.csv').set_index(['profile','seed'])
plans=[];timers=[];random_checked=0

def real_unit_roots(c):
    c=np.trim_zeros(np.asarray(c),'b')
    if len(c)<=1:return np.array([])
    roots=np.polynomial.polynomial.polyroots(c)
    roots=roots[(np.abs(roots.imag)<1e-8)&(roots.real>=-1e-10)&(roots.real<=1+1e-10)].real
    return np.clip(roots,0,1)

def inspect_plan(id_,idx,coef,T):
    c=np.asarray(coef);dc=np.polynomial.polynomial.polyder(c);ddc=np.polynomial.polynomial.polyder(dc)
    samples=np.r_[0,1,real_unit_roots(dc)]
    s=np.polynomial.polynomial.polyval(samples,c)
    speed=np.polynomial.polynomial.polyval(np.r_[0,1,real_unit_roots(ddc)],dc)/T
    a0=np.polynomial.polynomial.polyval(0,ddc)/T**2
    a1=np.polynomial.polynomial.polyval(1,ddc)/T**2
    row=dict(id=id_,plan_index=idx,duration_s=T,initial_s=c[0],initial_speed=dc[0]/T,
             initial_acceleration=a0,terminal_s=np.polynomial.polynomial.polyval(1,c),
             terminal_speed=np.polynomial.polynomial.polyval(1,dc)/T,
             terminal_acceleration=a1,continuous_polynomial_min_phase=s.min(),
             continuous_polynomial_max_phase=s.max(),continuous_polynomial_min_speed=speed.min())
    assert s.min()>=-1e-8 and s.max()<=1+1e-8 and speed.min()>=-1e-8,row
    assert abs(row['terminal_s']-1)<1e-8 and abs(row['terminal_speed'])<1e-8 and abs(a1)<1e-8
    plans.append(row)

for p in sorted(CAM.glob('*.mat')):
    r=loadmat(p,simplify_cells=True)['r'];T=float(r['Tnom'])
    inspect_plan(r['id'],0,[0,0,0,10,-15,6],T)
    events=r['events']
    if isinstance(events,dict):events=[events]
    else:events=list(np.atleast_1d(events))
    idx=0
    for e in events:
        if not isinstance(e,dict):continue
        candidate=e.get('candidate')
        if isinstance(candidate,dict):
            idx+=1;inspect_plan(r['id'],idx,candidate['coef'],candidate['T'])
    ticks=np.asarray(r['raw']['full_tick_s'])
    row=dict(id=r['id'],preparation_ms=float(r['preparation_s']*1000),
             first_tick_ms=float(ticks[0]*1000),p95_ms=float(np.quantile(ticks,.95,method='hazen')*1000),
             maximum_ms=float(ticks.max()*1000),deadlines=int((ticks>r['config']['Ts']).sum()),
             initialization_plus_first_tick_ms=float((r['preparation_s']+ticks[0])*1000))
    old=M.loc[r['id']]
    assert np.isclose(row['preparation_ms'],old.preparation_ms,rtol=1e-12,atol=1e-12)
    assert np.isclose(row['first_tick_ms'],old.first_tick_ms,rtol=1e-12,atol=1e-12)
    assert np.isclose(row['p95_ms'],old.full_tick_p95_ms,rtol=1e-12,atol=1e-12)
    assert row['deadlines']==old.deadline_exceedances
    timers.append(row)
    if r['block']=='random':
        q=schedule.loc[(r['original_reference']['profile'],r['seed'])]
        np.testing.assert_allclose(r['fault'],[q.fault_start_s,q.fault_end_s,q.final_alpha],rtol=0,atol=1e-12)
        random_checked+=1
pd.DataFrame(plans).to_csv(HERE/'realized_plan_extrema.csv',index=False)
pd.DataFrame(timers).to_csv(HERE/'timer_boundary_checks.csv',index=False)
summary=dict(status='PASS',realized_plans_checked=len(plans),runs_checked=len(timers),random_schedule_runs_checked=random_checked,
             root_method='Floating-point polynomial critical roots on normalized [0,1]; tolerance 1e-8',
             scope='All realized initial/replanned quintics; not a guarantee for every future candidate or torque constraints between grid points')
(HERE/'plans_and_timers_receipt.json').write_text(json.dumps(summary,indent=2)+'\n',encoding='utf-8')
print(json.dumps(summary))
