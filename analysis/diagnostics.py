"""Complete supplementary diagnostics after MATLAB model/QP reconstruction."""
from pathlib import Path
import subprocess
import sys
from diagnostics_common import context

root, campaign, data, out = context()
assert len(list((out/'qp_probes').glob('*.mat'))) == 48, "Run MATLAB run_reproduction('diagnostics') first."
for name in ['equivalent_disturbance_checks.csv', 'anchor_and_compensated_jacobian_checks.csv',
             'local_map_horizon_error.csv']:
    assert (out/name).is_file(), 'Run MATLAB diagnostics first: missing ' + name
for name in ['diagnostics_statistics.py', 'diagnostics_summary.py', 'diagnostics_plans.py']:
    subprocess.run([sys.executable, str(root/'analysis'/name), '--campaign', str(campaign),
                    '--data', str(data), '--out', str(out)], cwd=root, check=True)
print('PASS: success sensitivity, fallback/QP, model identities, horizon error, plans and timer diagnostics.')
