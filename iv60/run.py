"""One Table IV supplemental search from a recorded Single-trip result."""
import hashlib,json,os,resource,subprocess,sys,tempfile,time,zipfile
from pathlib import Path
D=Path(__file__).resolve().parent
cases=json.loads((D/'cases.json').read_text())

def run(key,slot,binary,folder,limit=3600):
    t=cases[key]
    assert 1<=slot<=len(t['seeds'])
    k=t['instance'];seed=t['seeds'][slot-1]
    archive=D/'inputs'/(k+'.zip')
    assert hashlib.sha256(archive.read_bytes()).hexdigest()==t['sha256']
    out=Path(folder).resolve();out.mkdir(exist_ok=True,parents=True)
    result=out/f'{key}-s{slot}.json'
    if result.exists():raise FileExistsError(result)
    params=json.loads((D/'parameters.json').read_text())
    params.update(truck_capacity=40,drone_capacity=t['kg'])
    stdin=''.join(' '.join(map(str,[len(a),*a]))+'\n' for a in t['truck']+t['drone'])+str(t['target'])+'\n'
    env=os.environ.copy();env.pop('IV_SINGLE',None)
    args=[str(Path(binary).resolve()),k+'.txt','--attempts=1',f'--seed={seed}','--segment-iters=200',
          f'--process-time-limit={limit}',f'--truck-vmax-file={k}.vmax_ij.txt',
          f'--truck-theta-file={k}.theta_ijl.txt',f'--result-json={result}']
    args+=['--'+a.replace('_','-')+'='+str(v) for a,v in params.items()]
    meta=dict(instance=k,profile='normal',mode='multi_trip',task=t,slot=slot,seed=seed,
              run_id=os.getenv('GITHUB_RUN_ID'),repo=os.getenv('GITHUB_REPOSITORY'),
              attempt=os.getenv('GITHUB_RUN_ATTEMPT'),source_commit=os.getenv('GITHUB_SHA'),
              target_s=t['target'],limit_s=limit)
    (out/'task.json').write_text(json.dumps(dict(**meta,parameters=params)))
    print(key,slot,seed,t['target'],flush=True)
    with tempfile.TemporaryDirectory() as tmp,zipfile.ZipFile(archive) as z:
        for ext in ['.txt','.vmax_ij.txt','.theta_ijl.txt']:z.extract(k+ext,tmp)
        before=resource.getrusage(resource.RUSAGE_CHILDREN);clock=time.monotonic()
        with (out/'solver.log').open('w') as log:
            subprocess.run(args,cwd=tmp,env=env,input=stdin,text=True,stdout=log,
                           stderr=subprocess.STDOUT,check=True,timeout=limit+180)
        elapsed=time.monotonic()-clock;after=resource.getrusage(resource.RUSAGE_CHILDREN)
    r=json.loads(result.read_text())
    assert r['seed']==seed and r['iteration_budget'] is None and all(r['enabled_components'].values())
    assert r['stop_reason'] in ('multi_target','process_time_limit')
    if r['feasible']:
        tr,dr=r['truck_routes'],r['drone_routes']
        assert len(tr)==len(dr)==5 and sorted(x for a in tr+dr for x in a if x)==list(range(1,201))
        assert any(sum(x!=0 and y==0 for x,y in zip(a,a[1:]))>=2 for a in tr)
        assert r['makespan']>0
    else:
        assert r['makespan'] is None
    hit=r['feasible'] and r['makespan']<=t['target']+1e-6
    assert hit==(r['stop_reason']=='multi_target')
    assert hit or r['elapsed_seconds']>=limit-0.01
    r.update(**meta,uses_multiple_trips=r['feasible'],target_met=hit,measured_elapsed_s=elapsed,
             cpu_seconds=after.ru_utime+after.ru_stime-before.ru_utime-before.ru_stime)
    temp=result.with_suffix('.part');temp.write_text(json.dumps(r));temp.replace(result)
    print(r['stop_reason'],r['makespan'],r['completed_iterations'],elapsed,flush=True)
if __name__=='__main__':run(sys.argv[1],int(sys.argv[2]),sys.argv[3],sys.argv[4])
