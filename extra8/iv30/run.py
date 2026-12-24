"""Run one verified Multi-trip warm start. Uses only the Python standard library."""
import hashlib, json, math, os, resource, subprocess, sys, tempfile, time, zipfile
from pathlib import Path

D = Path(__file__).resolve().parent
def run(key, binary, folder, smoke=False):
    t = json.loads((D/'starts.json').read_text())[key]
    k, n, start = t['instance'], t['n'], t['start']
    path = D.parent/'inputs'/(k+'.zip')
    if hashlib.sha256(path.read_bytes()).hexdigest() != t['sha256']:
        raise ValueError('Dataset mismatch')
    out = Path(folder).resolve()
    out.mkdir(exist_ok=True, parents=True)
    result = out/(key+'.json')
    if result.exists():
        raise FileExistsError(result)
    it = 1 if smoke else 9*n*math.ceil(math.sqrt(n))
    params = json.loads((D.parent/'parameters.json').read_text())
    params.update(truck_capacity=40,drone_capacity=t['kg'])
    routes = start['truck']+start['drone']
    stdin = ''.join(' '.join(map(str,[len(a),*a]))+'\n' for a in routes)+str(start['objective'])+'\n'
    env = os.environ.copy()
    env.pop('IV_SINGLE',None)
    with tempfile.TemporaryDirectory() as tmp, zipfile.ZipFile(path) as z:
        for ext in ['.txt','.vmax_ij.txt','.theta_ijl.txt']:
            z.extract(k+ext,tmp)
        # Leave two minutes for validation, artifact upload and runner cleanup.
        remaining = int(os.environ.get('IV_START',time.time()))+1680-int(time.time())
        limit = 60 if smoke else min(1620,remaining)
        if limit < 1:
            raise TimeoutError('No time left after setup')
        args = [str(Path(binary).resolve()),k+'.txt','--attempts=1',f"--seed={t['seed']}",
                f'--segment-iters={n}',f'--iters={it}',f'--no-improve={it+1}',
                f'--process-time-limit={limit}',f'--truck-vmax-file={k}.vmax_ij.txt',
                f'--truck-theta-file={k}.theta_ijl.txt',f'--result-json={result}']
        args += ['--'+a.replace('_','-')+'='+str(v) for a,v in params.items()]
        (out/'task.json').write_text(json.dumps(dict(task=t,mode='multi_trip',parameters=params,
            limit_s=limit,iterations=it,smoke=smoke,commit=os.getenv('GITHUB_SHA'),
            run_id=os.getenv('GITHUB_RUN_ID'),attempt=os.getenv('GITHUB_RUN_ATTEMPT'))))
        before = resource.getrusage(resource.RUSAGE_CHILDREN)
        clock = time.monotonic()
        with (out/(key+'.log')).open('w') as log:
            subprocess.run(args,cwd=tmp,env=env,input=stdin,text=True,stdout=log,
                           stderr=subprocess.STDOUT,check=True,timeout=limit+25)
        elapsed = time.monotonic()-clock
        after = resource.getrusage(resource.RUSAGE_CHILDREN)
    cpu = after.ru_utime+after.ru_stime-before.ru_utime-before.ru_stime
    data = json.loads(result.read_text())
    flags = data['enabled_components']
    tr,dr = data['truck_routes'],data['drone_routes']
    assert all(flags[x] for x in ['adaptive_selection','tabu','mode_switching','simulated_annealing','destroy_repair'])
    assert data['seed']==t['seed'] and data['n']==n and data['feasible']
    assert data['parameters']['truck_capacity']==40 and data['parameters']['drone_capacity']==t['kg']
    assert len(tr)==len(dr)=={200:5,500:10}[n]
    assert sorted(x for a in tr+dr for x in a if x)==list(range(1,n+1))
    assert 0<data['makespan']<=start['objective']+1e-5
    assert data['stop_reason'] in ('iteration_budget','process_time_limit')
    data.update(instance=k,mode='multi_trip',profile='normal',task=t,smoke=smoke,
                cpu_seconds=cpu,measured_elapsed_s=elapsed,run_id=os.getenv('GITHUB_RUN_ID'),
                source_commit=os.getenv('GITHUB_SHA'),improved=data['makespan']<start['objective']-1e-6,
                uses_multiple_trips=any(sum(x!=0 and y==0 for x,y in zip(a,a[1:]))>1 for a in tr))
    result.write_text(json.dumps(data))
    print(key,start['mode'],start['objective'],data['makespan'],data['stop_reason'],flush=True)

if __name__=='__main__':
    run(*sys.argv[1:4],smoke='--smoke' in sys.argv[4:])
