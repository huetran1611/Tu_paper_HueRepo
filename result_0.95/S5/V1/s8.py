"""Paired S8 warm runs. Reuse the S5 model and cold solver settings."""
import csv
import hashlib
import json
import math
import os
import re
import statistics
import sys
import zipfile
from pathlib import Path

HERE = Path(__file__).resolve().parent
STARTS = json.loads((HERE / 's8_starts.json').read_text())


def validate():
    assert len(STARTS) == 9
    with zipfile.ZipFile(HERE / 'instances.zip') as z:
        for key, s in STARTS.items():
            name, fleet = key.split('-')
            assert s['case'] == key and s['seed'] == 42 and s['cold_s'] >= 17999
            for field, file in [('solver', 'mssvtde_solver_edge_time.py'), ('config', 'config.json'), ('input', 'instances.zip')]:
                assert hashlib.sha256((HERE / file).read_bytes()).hexdigest() == s[field + '_sha256']
            assert 0 <= s['cold_lb'] <= s['amsts_best'] <= s['S0']
            off = {i for i, l in enumerate(z.read(name+'.txt').decode().splitlines()[6:], 1)
                   if float(l.split()[2]) == 0}
            customers = []
            for mode in ('truck', 'drone'):
                assert len(s['routes'][mode]) == int(fleet)
                for vehicle in s['routes'][mode]:
                    for trip in vehicle:
                        assert len(trip) >= 3 and trip[0] == trip[-1] == 0 and 0 not in trip[1:-1]
                        assert mode == 'truck' or off.isdisjoint(trip)
                        customers.extend(trip[1:-1])
            assert sorted(customers) == list(range(1, 21))


def solve(key):
    import run as cold
    s = STARTS[key]
    out = Path.cwd()
    work = out / 'work'
    work.mkdir(exist_ok=True)
    path, fleet = cold.inputs(key, work)
    version = cold.cplex.Cplex().get_version()
    assert version == '22.2.0.0'
    cold.save(out/'S0.json', s)
    info = dict(case=key, start='AMSTS_S0', seed=42, cplex=version, docplex=cold.docplex.__version__,
                solver_sha256=s['solver_sha256'], commit=os.getenv('GITHUB_SHA'), threads=1,
                limit_s=18000, memory_bytes=10000000000, relative_gap=1e-4, cold_run=s['cold_run'])

    def configure(mdl, verbose, stop_requested, solve_started):
        assert mdl.number_of_mip_starts == 1
        vi = [c.name for c in mdl.iter_constraints() if (c.name or '').startswith('VI')]
        assert 'VI1' in vi and len(vi) == 1 + 2*fleet
        mdl.parameters.randomseed.set(42)
        mdl.parameters.clocktype.set(2)
        mdl.parameters.mip.tolerances.mipgap.set(1e-4)
        assert mdl.parameters.threads.get() == 1 and mdl.parameters.timelimit.get() == 18000
        info.update(valid_inequalities=vi, mip_starts=1, variables=mdl.number_of_variables)
        cold.save(out/'protocol.json', info)
        print('Submitting one S0', key, s['S0'], flush=True)
        return mdl.solve(log_output=verbose)

    def checkpoint(sol, bound, elapsed):
        cold.save(out/'incumbent.json', dict(solution=sol, best_bound=bound, elapsed=elapsed))

    cold.v1._solve_with_stop_request = configure
    with open('cplex.log','w',buffering=1) as log:
        result = cold.v1.solve(str(HERE/'config.json'), str(path), truck_count=fleet, drone_count=fleet,
            time_limit=18000, cplex_threads=1, cplex_workmem_mb=1024, cplex_nodefile=3,
            cplex_memory_emphasis=True, cplex_workdir=str(work), valid_inequalities=True,
            mip_start_routes=s['routes'], verbose=log, checkpoint=checkpoint)
    details = result['solve_details']
    lines = [line for line in Path('cplex.log').read_text(errors='replace').splitlines()
             if 'mip start' in line.lower()]
    accepted = any(re.search(r'provided (?:a )?solution|defined (?:an? )?(?:initial )?solution|^1 of 1 MIP starts provided', l, re.I) for l in lines)
    rejected = any(re.search('infeasible|could not|no solution|rejected|failed', l, re.I) for l in lines)
    result.update(case=key, solver_seconds=details.get('time'), start_log=lines,
                  start_verified=accepted and not rejected, S0=s['S0'], commit=info['commit'])
    cold.save(out/'result.json', result)
    print(key, details, lines)
    check_result(result, s)


def check_result(r, s):
    assert r['case']==s['case'] and r['start_verified'] and r['S0']==s['S0']
    assert r['solution_available'] and not r['extraction_warnings']
    assert any(t in r['solve_details']['status'].lower() for t in ('optimal','time limit'))
    assert 0 < r['objective_Cmax'] <= s['S0'] + 1e-4
    assert math.isfinite(r['best_bound']) and r['best_bound'] <= min(r['objective_Cmax'], s['amsts_best']) + 1e-4


def collect():
    rows = []
    missing = []
    for key, s in STARTS.items():
        try:
            folder = Path('raw') / ('warm-' + key)
            r = json.loads((folder/'result.json').read_text())
            assert json.loads((folder/'S0.json').read_text()) == s
            check_result(r, s)
            lb, ub, best = r['best_bound'], r['objective_Cmax'], s['amsts_best']
            rows.append([key,s['S0'],ub,lb,100*(ub-lb)/ub,best,100*(best-s['cold_lb'])/best,
                         100*(best-lb)/best,r['solver_seconds'],s['cold_lb'],s['cold_s']])
        except (OSError, ValueError, KeyError, AssertionError, TypeError):
            missing.append(key)
    with open('S8.csv','w',newline='') as f:
        w=csv.writer(f)
        w.writerow('case S0 incumbent LB_warm opt_gap_pct AMSTS_best cold_gap_pct warm_gap_pct warm_seconds LB_cold cold_seconds'.split())
        w.writerows(rows)
        if not missing:
            w.writerow(['Mean']+[statistics.mean(r[i] for r in rows) if i in (4,6,7) else '' for i in range(1,11)])
    if missing:
        raise SystemExit('Review required for ' + str(missing))


if __name__=='__main__':
    validate()
    if sys.argv[1]=='plan':
        print(json.dumps(list(STARTS), separators=(',',':')))
    elif sys.argv[1]=='collect':
        collect()
    else:
        solve(sys.argv[1])
