"""Plan, run and validate the 12 Table VI warm-start cases."""
import csv
import json
import math
import os
import subprocess
import sys
import tempfile
from pathlib import Path
from zipfile import ZipFile

HERE = Path(__file__).resolve().parent
CASES = {(r['instance'], r['fleet']): r for r in json.loads((HERE/'starts.json').read_text())}
PARAMS = json.loads((HERE/'parameters.json').read_text())
BUDGET = {200: (27000, 7200), 500: (103500, 14400)}
assert len(CASES) == 12
for (k, fleet), case in CASES.items():
    n = int(k.split('.')[0])
    m = 5 if n == 200 else 10
    t, d = case['trucks'], case['drones']
    assert t + d == 2*m and abs(t-m) == 1 and fleet == f'{t}T{d}D'
    assert len(case['truck_routes']) == t and len(case['drone_routes']) == d
    assert case['profile'] == 'normal' and case['seeds'] in ([52], [52,53])
    assert case['Qd'] == 2.27 and case['mode'] == 'multi_trip'


def plan():
    for (k, fleet), case in CASES.items():
        n = int(k.split('.')[0])
        iters, seconds = BUDGET[n]
        assert case['Qt'] == 40 and iters == 9*n*math.ceil(math.sqrt(n))
        for seed in case["seeds"]:
            yield dict(instance=k, fleet=fleet, profile=case["profile"], seed=seed, mode=case['mode'], kg=case['Qd'],
                       iterations=iters, seconds=seconds, timeout=seconds//60+15)


def validate(z, case, seed, iterations, seconds):
    n = int(case['instance'].split('.')[0])
    assert z['feasible'] and z['n'] == n and z['seed'] == seed
    assert z['iteration_budget'] == iterations and z['process_time_limit_seconds'] == seconds
    assert z['parameters'] == dict(PARAMS, truck_capacity=40, drone_capacity=case['Qd'])
    assert 0 < z['makespan'] <= case['makespan_s'] + 1e-5
    if z['stop_reason'] == 'iteration_budget':
        assert z['completed_iterations'] == iterations
    else:
        assert z['stop_reason'] == 'process_time_limit' and z['elapsed_seconds'] >= seconds
        assert 0 <= z['completed_iterations'] <= iterations
    t, d = z['truck_routes'], z['drone_routes']
    assert len(t) == case['trucks'] and len(d) == case['drones']
    assert sorted(u for r in t+d for u in r if u) == list(range(1, n+1))
    assert all(r[0] == r[-1] == 0 for r in t+d)
    with ZipFile(HERE/f"inputs-{case['instance']}.zip") as archive:
        data = archive.read(case['instance']+'.txt').decode().splitlines()[6:]
    customers = {i: row.split() for i,row in enumerate(data,1)}
    assert len(customers) == n and sum(int(v[2]) for v in customers.values()) == 95*n//100
    for fleet, capacity in ((t,40), (d,2.27)):
        for route in fleet:
            load = 0
            for u in route:
                if not u:
                    load = 0
                    continue
                if fleet is d:
                    assert int(customers[u][2]) == 1
                load += float(customers[u][3])
                assert load <= capacity + 1e-8


def run(k, fleet, seed, solver, out, limits=None):
    case = CASES[k, fleet]
    assert seed in case["seeds"]
    n = int(k.split('.')[0])
    iterations, seconds = limits or BUDGET[n]
    out.mkdir(exist_ok=True, parents=True)
    result = (out/f'{k}-{fleet}-{seed}.json').resolve()
    env = os.environ.copy()
    env.pop('IV_SINGLE', None)
    routes = case['truck_routes'] + case['drone_routes']
    stdin = ''.join(' '.join(map(str,[len(r),*r]))+'\n' for r in routes) + str(case['makespan_s'])+'\n'
    cmd = [str(solver.resolve()), k+'.txt', '--attempts=1', f'--seed={seed}',
           f"--trucks={case['trucks']}", f"--drones={case['drones']}",
           '--truck-capacity=40', f"--drone-capacity={case['Qd']}",
           f'--iters={iterations}', f'--no-improve={iterations+1}', f'--segment-iters={n}',
           f'--process-time-limit={seconds}', f'--result-json={result}',
           f'--truck-vmax-file={k}.vmax_ij.txt', f'--truck-theta-file={k}.theta_ijl.txt']
    cmd.extend('--'+key.replace('_','-')+'='+str(value) for key,value in PARAMS.items())
    with tempfile.TemporaryDirectory() as tmp, ZipFile(HERE/f"inputs-{case['instance']}.zip") as archive:
        for suffix in ('.txt', '.vmax_ij.txt', '.theta_ijl.txt'):
            archive.extract(k+suffix, tmp)
        with result.with_suffix('.log').open('w') as log:
            subprocess.run(cmd, cwd=tmp, env=env, input=stdin, text=True, check=True,
                           stdout=log, stderr=subprocess.STDOUT, timeout=seconds+120)
    z = json.loads(result.read_text())
    validate(z,case,seed,iterations,seconds)
    z.update(instance=k, profile=case['profile'], mode=case['mode'], warm_start_s=case['makespan_s'],
             source_row=case['source_row'], fleet=fleet, warm_start_method='first feasible source row')
    result.write_text(json.dumps(z,ensure_ascii=False))
    print(k,fleet,seed,z['stop_reason'],z['completed_iterations'],z['makespan'],flush=True)


def collect():
    rows = []
    for task in plan():
        k, fleet, seed = task['instance'],task['fleet'],task['seed']
        z = json.loads(Path(f'raw/{k}-{fleet}-{seed}.json').read_text())
        assert z['fleet'] == fleet and z['profile'] == task['profile'] and z['instance'] == k and z['mode'] == task['mode']
        validate(z,CASES[k, fleet],seed,task['iterations'],task['seconds'])
        rows.append({**task, **{key:z[key] for key in ('warm_start_s','makespan','elapsed_seconds',
                                                       'completed_iterations','stop_reason','feasible')}})
    assert len(rows) == len(list(Path('raw').glob('*.json'))) == 15
    with open('runs.csv','w',newline='') as f:
        writer = csv.DictWriter(f,fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)


if __name__ == '__main__':
    if sys.argv[1] == 'plan':
        print(json.dumps({'include':list(plan())},separators=(',',':')))
    elif sys.argv[1] == 'collect':
        collect()
    elif sys.argv[1] == 'run':
        run(sys.argv[2],sys.argv[3],int(sys.argv[4]),HERE/'solver',Path('raw'))
    else:
        raise SystemExit('Expected plan, run or collect')
