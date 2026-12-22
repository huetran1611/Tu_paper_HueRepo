"""Freeze the 645 warm starts locally. Build per-instance profiles on the runner."""
import csv, gzip, json, sys, zipfile
from pathlib import Path
from collections import Counter

here = Path(__file__).resolve().parent
root = here.parent
sys.path.insert(0, str(root/'scripts'))
from hanoi_p2_cloud_pilot import Profiles
from hanoi_buffer10_cloud import DAYS, profiles_for
from hanoi_pilot_selected import FLAGS
import numpy as np

data = root/'data_0.95/Hanoi'
store = Profiles(data)
sha = store.manifest['profiles_sha256']

def freeze():
    paper = root/'result_0.95/Table_VII/paper'
    routes = json.loads((paper/'routes.json').read_text())
    assert routes['profiles_sha256']==sha
    with (paper/'plans.csv').open() as f:
        rows = [r for r in csv.DictReader(f) if 'repair' in r['method']]
    rows.sort(key=lambda r:(-int(r['buffer']),r['key']))
    tasks = {}
    for r in rows:
        key = r['key']
        route = routes['routes'][key]
        seed, fold, buf = map(int,(r['seed'],r['fold'],r['buffer']))
        days = DAYS if r['day']=='shared' else [r['day']]
        tests = {day:str(store.data['dates'][fold-1+4*DAYS.index(day)]) for day in days}
        assert abs(float(r['seconds'])-route['makespan_s'])<1e-6 and r['feasible']=='True'
        assert key not in tasks and key.endswith(f'b{buf:02d}')
        tasks[key] = dict(**route, instance=r['instance'], policy=r['policy'], day=r['day'],
            seed=seed, search_seed=seed+10000 if buf==0 else seed, fold=fold, buffer=buf,
            plan=f"{r['policy']}-{fold}-{r['day']}", tests=tests)
    assert Counter(t['buffer'] for t in tasks.values())=={15:398,10:109,5:66,0:72}
    assert sum(len(t['tests']) for t in tasks.values())==1121
    flags=[f for f in FLAGS if not f.startswith(('--iters=','--no-improve=','--seed='))]
    (here/'tasks.json').write_text(json.dumps(dict(tasks=tasks,flags=flags,profiles_sha256=sha)))
    with gzip.open(here/'previous.csv.gz','wb') as f:
        f.write((paper/'replays.csv').read_bytes())

def pack(instance):
    config=json.loads((here/'tasks.json').read_text())
    assert sha==config['profiles_sha256']
    daily=store.daily(instance)
    seen=set()
    with zipfile.ZipFile(instance+'.zip','w',zipfile.ZIP_DEFLATED) as z:
        for name in ['instance.txt','truck_distance_m.txt','drone_distance_m.txt']:
            z.write(data/'instances'/instance/name,name)
        for t in config['tasks'].values():
            if t['instance']!=instance: continue
            fold=t['fold']
            for name,pol,day in [(t['plan'],t['policy'],t['day'])]+[(date,'PI',day) for day,date in t['tests'].items()]:
                if name in seen: continue
                seen.add(name)
                if pol=='P0':
                    train=[i for i in range(12) if i%4!=fold-1]
                    speed=np.repeat((1/(1/daily[train,...,2:9]).mean(axis=(0,3)))[...,None],12,axis=2)
                else:
                    speed=profiles_for(daily,store.data['hours'],fold,pol,day)[0]
                z.writestr(name+'.bin',speed.transpose(2,0,1).astype('<f8').tobytes())
    assert seen

if __name__=='__main__':
    if sys.argv[1]=='freeze': freeze()
    else: pack(sys.argv[1])
