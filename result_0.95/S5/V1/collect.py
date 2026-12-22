"""Select continuation cases and report both independent CPLEX runs."""
import json, os, sys
from pathlib import Path

cases=json.loads(Path(__file__).with_name('cases.json').read_text())
def read(key,phase):
    path=Path(f'raw/p{phase}-{key}/result.json')
    if not path.exists():
        return {'label':'Missing'}
    row=json.loads(path.read_text())
    if (row['case'],row['phase'],row['commit'])!=(key,phase,os.getenv('GITHUB_SHA')) or row.get('extraction_warnings'):
        return {'label':'Review'}
    return row

first={k:read(k,1) for k in cases}
eligible=[k for k,r in first.items() if r['label']=='Feasible' and r.get('solution_available')]
if sys.argv[1]=='select':
    with open(os.environ['GITHUB_OUTPUT'],'a') as f:
        print('cases='+json.dumps(eligible,separators=(',',':')),file=f)
    print('Eligible for phase 2',len(eligible))
    sys.exit()

rows=[]
errors=[]
for key,a in first.items():
    runs=[a]
    if key in eligible:
        runs.append(read(key,2))
    if any(r['label'] not in ('Optimal','OptimalTolerance','Feasible','None','Infeasible') for r in runs) or (len(runs)==2 and runs[-1]['label']=='Infeasible'):
        errors.append(key)
    candidates=[r for r in runs if r.get('solution_available')]
    best=min(candidates,key=lambda r:r['objective_Cmax'],default={})
    ub=best.get('objective_Cmax')
    lb=max((r['best_bound'] for r in runs if r.get('best_bound') is not None),default=None)
    if ub and lb is not None and lb>ub+max(1e-5,ub*1e-6):
        errors.append(key)
    rows.append(dict(case=key,statuses=[r['label'] for r in runs],UB=ub,LB=lb,
                     best_phase=best.get('phase'),seconds=sum(r.get('solver_seconds') or 0 for r in runs)))
Path('summary.json').write_text(json.dumps(dict(rows=rows,review=errors),indent=2))
if errors:
    sys.exit(f'Review required for {errors}')
