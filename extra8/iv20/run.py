"""One independent AMSTS process per job. No third-party Python dependencies."""
import hashlib, json, os, resource, subprocess, sys, tempfile, time, zipfile
from pathlib import Path

D = Path(__file__).resolve().parent
def run(key, slot, binary, folder, smoke=False):
    t = json.loads((D/'starts.json').read_text())[key]
    assert 1 <= int(slot) <= 5
    seed = t['seeds'][int(slot)-1]
    k,n,start = t['instance'],t['n'],t['start']
    path = D.parent/'inputs'/(k+'.zip')
    if hashlib.sha256(path.read_bytes()).hexdigest() != t['sha256']:
        raise ValueError('Dataset mismatch')
    out = Path(folder).resolve()
    out.mkdir(exist_ok=True,parents=True)
    result = out/f'{key}-s{slot}.json'
    if result.exists():
        raise FileExistsError(result)
    limit = 30 if smoke else 1200
    params = json.loads((D.parent/'parameters.json').read_text())
    params.update(truck_capacity=40,drone_capacity=t['kg'])
    routes = start['truck'] + start['drone']
    stdin = ''.join(' '.join(map(str,[len(a),*a]))+'\n' for a in routes)+str(start['objective'])+'\n'
    env = os.environ.copy()
    env.pop('IV_SINGLE',None)
    if t['mode']=='one_trip':
        env['IV_SINGLE']='1'
    args = [str(Path(binary).resolve()),k+'.txt','--attempts=1',f'--seed={seed}',
            f'--segment-iters={n}',f'--process-time-limit={limit}',f'--truck-vmax-file={k}.vmax_ij.txt',
            f'--truck-theta-file={k}.theta_ijl.txt',f'--result-json={result}']
    args += ['--'+a.replace('_','-')+'='+str(v) for a,v in params.items()]
    meta = dict(task=t,slot=int(slot),smoke=smoke,run_id=os.getenv('GITHUB_RUN_ID'),
                attempt=os.getenv('GITHUB_RUN_ATTEMPT'),source_commit=os.getenv('GITHUB_SHA'))
    (out/'task.json').write_text(json.dumps(dict(**meta,seed=seed,limit_s=limit,parameters=params)))
    with tempfile.TemporaryDirectory() as tmp, zipfile.ZipFile(path) as z:
        for ext in ['.txt','.vmax_ij.txt','.theta_ijl.txt']:
            z.extract(k+ext,tmp)
        before = resource.getrusage(resource.RUSAGE_CHILDREN)
        clock = time.monotonic()
        with (out/'solver.log').open('w') as log:
            subprocess.run(args,cwd=tmp,env=env,input=stdin,text=True,stdout=log,
                           stderr=subprocess.STDOUT,check=True,timeout=limit+480)
        elapsed = time.monotonic()-clock
        after = resource.getrusage(resource.RUSAGE_CHILDREN)
        choice = json.loads((Path(tmp)/'choice.json').read_text())
    data = json.loads(result.read_text())
    assert abs(choice['archive_s']-start['objective'])<1e-5
    fresh = choice['init_s'] if choice['init_feasible'] else float('inf')
    assert choice['selected']==('init' if fresh<choice['archive_s'] else 'archive')
    assert choice['selected_s']==min(fresh,choice['archive_s'])
    assert data['feasible'] and 0<data['makespan']<=choice['selected_s']+1e-5
    assert data['seed']==seed and data['n']==n and all(data['enabled_components'].values())
    assert data['parameters']['truck_capacity']==40 and data['parameters']['drone_capacity']==t['kg']
    assert data['stop_reason']=='process_time_limit' and data['iteration_budget'] is None
    assert data['elapsed_seconds']>=limit-0.01 and data['completed_iterations']>0
    tr,dr=data['truck_routes'],data['drone_routes']
    assert len(tr)==len(dr)=={200:5,500:10}[n]
    assert sorted(x for a in tr+dr for x in a if x)==list(range(1,n+1))
    multi=any(sum(x!=0 and y==0 for x,y in zip(a,a[1:]))>1 for a in tr)
    assert not multi or t['mode']=='multi_trip'
    data.update(**meta,instance=k,mode=t['mode'],profile='normal',choice=choice,
                cpu_seconds=after.ru_utime+after.ru_stime-before.ru_utime-before.ru_stime,
                measured_elapsed_s=elapsed,uses_multiple_trips=multi,
                improved=data['makespan']<start['objective']-1e-6)
    result.write_text(json.dumps(data))
    print(key,seed,choice,data['makespan'],data['completed_iterations'],flush=True)

if __name__=='__main__':
    run(*sys.argv[1:5],smoke='--smoke' in sys.argv[5:])
