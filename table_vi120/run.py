"""Table VI follow-up from the verified best route for this fleet."""
from pathlib import Path
from zipfile import ZipFile
import csv,hashlib,json,os,resource,subprocess,sys,tempfile,time

D=Path(__file__).resolve().parent
cases=json.loads((D/'cases.json').read_text())
params=dict(json.loads((D/'parameters.json').read_text()),truck_capacity=40,drone_capacity=2.27)
assert len(cases)==22 and len({s for t in cases.values() for s in t['seeds']})==110

def check(z,t,seed,seconds):
    n=t['n']
    assert z['seed']==seed and z['n']==n and z['feasible']
    assert z['parameters']==params and z['stop_reason']=='process_time_limit'
    assert z['process_time_limit_seconds']==seconds and z['elapsed_seconds']>=seconds
    assert 0<z['makespan']<=t['objective']+1e-5
    assert all(z['enabled_components'][x] for x in ('mode_switching','tabu','simulated_annealing','adaptive_selection','destroy_repair'))
    tr,dr=z['truck_routes'],z['drone_routes']
    assert (len(tr),len(dr))==(t['trucks'],t['drones'])
    assert z['completed_iterations']>0 and z['iteration_budget'] is None
    assert z['enabled_components']['neighborhoods']==9 and all(z['enabled_components'].values())
    assert sorted(i for route in tr+dr for i in route if i)==list(range(1,n+1))

def search(key,slot,binary,out,seconds=7200):
    t=cases[key];seed=t['seeds'][slot-1];k=t['instance'];n=t['n']
    assert 1<=slot<=5 and key==t['group']+'-'+k
    archive=D/'inputs'/(k+'.zip')
    if not archive.exists() and not os.getenv('GITHUB_ACTIONS'):
        archive=D.parent/'table_vi20/inputs'/(k+'.zip')
    assert hashlib.sha256(archive.read_bytes()).hexdigest()==t['sha256']
    out=Path(out).resolve();out.mkdir(exist_ok=True,parents=True)
    file=out/f'{key}-{slot}.json'
    assert not file.exists()
    meta=dict(case=key,slot=slot,seed=seed,source_seed=t['source_seed'],source_s=t['objective'],
              source_row=t['source_row'],instance=k,seconds=seconds,parameters=params,
              repo=os.getenv('GITHUB_REPOSITORY'),run_id=os.getenv('GITHUB_RUN_ID'),
              commit=os.getenv('GITHUB_SHA'),attempt=os.getenv('GITHUB_RUN_ATTEMPT'))
    (out/'task.json').write_text(json.dumps(meta))
    args=[str(Path(binary).resolve()),k+'.txt','--attempts=1',f'--seed={seed}',f'--segment-iters={n}',
          f"--trucks={t['trucks']}",f"--drones={t['drones']}",f'--process-time-limit={seconds}' ,f'--result-json={file}',f'--truck-vmax-file={k}.vmax_ij.txt',f'--truck-theta-file={k}.theta_ijl.txt']
    args.extend('--'+a.replace('_','-')+'='+str(v) for a,v in params.items())
    stdin=''.join(' '.join(map(str,[len(a),*a]))+'\n' for a in t['truck']+t['drone'])+str(t['objective'])+'\n'
    env=os.environ.copy();env.pop('IV_SINGLE',None)
    print(key,slot,seed,t['objective'],flush=True)
    with tempfile.TemporaryDirectory() as tmp,ZipFile(archive) as z:
        for ext in ['.txt','.theta_ijl.txt','.vmax_ij.txt']:z.extract(k+ext,tmp)
        customers=[r.split() for r in (Path(tmp)/(k+'.txt')).read_text().splitlines()[6:] if r.strip()]
        assert len(customers)==n and sum(int(r[2]) for r in customers)==n*95//100
        before=resource.getrusage(resource.RUSAGE_CHILDREN);clock=time.monotonic()
        with file.with_suffix('.log').open('w') as log:
            subprocess.run(args,cwd=tmp,input=stdin,text=True,env=env,stdout=log,stderr=subprocess.STDOUT,check=True,timeout=seconds+120)
        elapsed=time.monotonic()-clock;after=resource.getrusage(resource.RUSAGE_CHILDREN)
    data=json.loads(file.read_text())
    check(data,t,seed,seconds)
    for typ,cap in [('truck',40),('drone',2.27)]:
        for route in data[typ+'_routes']:
            load=0
            for i in route:
                if i==0:
                    load=0
                    continue
                if typ=='drone':assert int(customers[i-1][2])==1
                load+=float(customers[i-1][3]);assert load<=cap+1e-8
    data.update(instance=k,profile=t['profile'],mode='multi_trip',slot=slot,
                group=t['group'],trucks=t['trucks'],drones=t['drones'],source_sheet=t['source_sheet'],
                source=t['source'],improvement_pct=100*(1-data['makespan']/t['objective']),
                warm_start_s=t['objective'],source_row=t['source_row'],source_seed=t['source_seed'],
                cpu_seconds=after.ru_utime+after.ru_stime-before.ru_utime-before.ru_stime,
                total_elapsed_s=elapsed,input_sha256=t['sha256'],run_id=os.getenv('GITHUB_RUN_ID'),
                commit=os.getenv('GITHUB_SHA'),attempt=os.getenv('GITHUB_RUN_ATTEMPT'),validated=True)
    data.update(repo=meta['repo'],campaign='VI120',source_run=t['source_run'])
    temp=file.with_suffix('.part')
    temp.write_text(json.dumps(data))
    temp.replace(file)
    print(seed,data['completed_iterations'],data['makespan'],flush=True)


if __name__=='__main__':
    search(sys.argv[1],int(sys.argv[2]),sys.argv[3],sys.argv[4])
