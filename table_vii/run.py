import csv, gzip, json, sys, subprocess, tempfile, zipfile
from pathlib import Path
from array import array
from statistics import mean

config = json.loads(Path('tasks.json').read_text())
tasks = config['tasks']
raw = Path('raw')
assert (len(tasks),sum(len(t['tests']) for t in tasks.values())) in [(72,100),(645,1121)]

def previous():
    with gzip.open('previous.csv.gz','rt') as f:
        return list(csv.DictReader(f))

def run(key, solver, check=False):
    task = tasks[key]
    with tempfile.TemporaryDirectory() as tmp, zipfile.ZipFile(task['instance']+'.zip') as z:
        d = Path(tmp)
        for f in ['instance.txt','truck_distance_m.txt','drone_distance_m.txt']:
            z.extract(f,d)
        original = (d/'instance.txt').read_text().splitlines()
        eligible = {i for i,line in enumerate(original[6:],1) if line.split()[2]=='1'}
        search_seed = task.get('search_seed',task['seed'])
        start = ''.join(kind+' 1: '+' '.join(map(str,task[kind.lower()+'_routes'][0]))+'\n' for kind in ['Truck','Drone'])
        (d/'start.txt').write_text(start)
        def evaluate(profile, route=None):
            limit = 3600 - 36*task.get('buffer',0) if profile==task['plan'] else 3600
            assert len(original)==106 and all(float(s.split()[-1])==3600 for s in original[6:])
            customers = [s.rsplit(None,1)[0]+' '+str(limit) for s in original[6:]]
            (d/'instance.txt').write_text('\n'.join(original[:6]+customers)+'\n')
            a = array('d')
            a.frombytes(z.read(profile+'.bin'))
            assert len(a)==12*10201 and sys.byteorder=='little'
            with (d/'speed.txt').open('w') as f:
                for n,v in enumerate(a):
                    h,pos = divmod(n,10201)
                    i,j = divmod(pos,101)
                    f.write(f'{i} {j} {h+6} {v:.12g}\n')
            cmd = [solver,'instance.txt',*config['flags'],'--iters=3000','--no-improve=3001',
                   f"--seed={search_seed}",'--start-hour=8','--truck-distance-file=truck_distance_m.txt',
                   '--drone-distance-file=drone_distance_m.txt','--truck-vijl-file=speed.txt']
            if route:
                cmd.append('--evaluate-solution='+route)
            p = subprocess.run(cmd,cwd=d,stdout=subprocess.PIPE,text=True)
            if p.returncode not in ([0,2] if route else [0]):
                raise RuntimeError((p.returncode,p.stdout[-1500:]))
            audit = json.loads((d/'event_audit.json').read_text())
            events = list(csv.DictReader((d/'customer_events.csv').open()))
            assert all(float(e['limit_sec'])==limit for e in events)
            assert sorted(int(e['customer']) for e in events)==list(range(1,101))
            assert all(int(e['customer']) in eligible for e in events if e['vehicle']=='drone')
            assert audit['capacity_violation']<=1e-10 and audit['energy_violation']<=1e-10
            excess = max(float(e['excess_sec']) for e in events)
            metrics = dict(seconds=audit['makespan_sec'],truck_kg=audit['max_truck_trip_load_kg'],
                           drone_kg=audit['max_drone_trip_load_kg'],excess_s=excess,
                           max_pct=max(float(e['excess_pct']) for e in events),feasible=excess<=1e-8,RF=excess>1e-8)
            return dict(metrics=metrics,events=events,audit=audit)
        plan = evaluate(task['plan'],'start.txt' if check else None)
        cost = plan['metrics']['seconds']
        initial = cost if check else float((d/'start_cost.txt').read_text())
        assert abs(initial-task['makespan_s'])<1e-4,(key,initial,task['makespan_s'])
        assert plan['metrics']['feasible'] and cost<=initial+1e-6,(key,cost,initial)
        if not check:
            lines = (d/'output_mode_0.txt').read_text().splitlines()
            assert len(lines)==3001,(len(lines),lines[:2],lines[-1])
        route = 'start.txt' if check else 'output_solution_best.txt'
        tests = {day:evaluate(date,route) for day,date in task['tests'].items()}
        def sequence(result):
            return [(e['vehicle'],e['trip'],e['customer']) for e in result['events']]
        assert all(sequence(r)==sequence(plan) for r in tests.values())
        if check:
            for r in previous():
                if r['key']==key:
                    assert abs(tests[r['day']]['metrics']['seconds']-float(r['seconds']))<1e-4
            return
        raw.mkdir(exist_ok=True)
        (raw/(key+'.json')).write_text(json.dumps(dict(key=key,initial=initial,iterations=3000,search_seed=search_seed,
            solution=(d/route).read_text(),plan=plan,tests=tests,dates=task['tests'])))
        print(key,initial,cost,list(tests))

if __name__=='__main__' and sys.argv[1]=='run':
    run(sys.argv[2],str(Path('solver').resolve()))

def save(name,rows):
    with open(name+'.csv','w') as f:
        w=csv.DictWriter(f,fieldnames=list(rows[0]))
        w.writeheader()
        w.writerows(rows)

def collect():
    rows=previous()
    assert len(rows)==7200
    index={(r['key'],r['day']):r for r in rows}
    assert len(index)==7200
    plans=[]
    changed=0
    for key,t in tasks.items():
        result=json.loads((raw/(key+'.json')).read_text())
        assert result['key']==key and result['iterations']==3000 and result['dates']==t['tests']
        plans.append(dict(key=key,source=t['source'],initial_s=result['initial'],
                          final_s=result['plan']['metrics']['seconds'],iterations=3000))
        for day,date in t['tests'].items():
            r=index[key,day]
            assert r['date']==date and r['method']=='repair'
            test=result['tests'][day]
            r.update(test['metrics'],method='repair+3000',energy_J=test['audit']['energy_J'])
            changed+=1
    assert changed==100
    groups={}
    for r in rows:
        groups.setdefault((r['instance'],r['fold'],r['seed'],r['date']),[]).append(r)
    assert len(groups)==2400
    refs=[]
    for group in groups.values():
        assert len(group)==3 and len({r['pi_s'] for r in group})==1
        old=float(group[0]['pi_s'])
        pi=old
        source='previous'
        for r in group:
            if r['method']=='repair+3000' and r['feasible'] and r['seconds']<pi:
                pi,source=r['seconds'],r['key']
        refs.append(dict(instance=r['instance'],fold=r['fold'],seed=r['seed'],date=r['date'],old_s=old,pi_s=pi,source=source))
        for r in group:
            r.update(pi_s=pi,gap=100*(float(r['seconds'])/pi-1),RF=str(r['RF'])=='True')
    summary=[]
    for day in ['monday','saturday','sunday']:
        for pol in ['P0','P1','P2']:
            block=[r for r in rows if r['day']==day and r['policy']==pol]
            dates={r['date'] for r in block}
            assert len(block)==800 and len(dates)==4
            rates=[100*mean(r['RF'] for r in block if r['date']==date) for date in dates]
            excess=[float(r['max_pct']) for r in block if r['RF']]
            summary.append(dict(day=day,policy=pol,n=len(block),RF_pct=mean(rates),RF_min=min(rates),
                                RF_max=max(rates),gap_pct=mean(r['gap'] for r in block),
                                excess_pct=mean(excess) if excess else ''))
    save('plans_new',plans)
    save('replays',rows)
    save('pi',refs)
    save('table_vii',summary)
    print(Path('table_vii.csv').read_text())

if __name__=='__main__':
    if sys.argv[1]=='collect':
        collect()
    elif sys.argv[1]=='plan':
        print(json.dumps({'key':list(tasks)},separators=(',',':')))
