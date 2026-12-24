"""Build a reproducible snapshot from Table IV. Reuse seeds unless explicitly removed."""
import hashlib, json, secrets, zipfile
from pathlib import Path
import openpyxl

D = Path(__file__).resolve().parent
R = D.parents[1]
book = R/'result_0.95/Archive_095/Table IV_chưa chốt.xlsx'
sheet = openpyxl.load_workbook(book, read_only=True, data_only=True)['Lượt']
path = D/'starts.json'
old = json.loads(path.read_text()) if path.exists() else {}
used = {s for t in old.values() for s in t['seeds']}
tasks = {}
hashes = {}
for i,r in enumerate(sheet.iter_rows(min_row=3, values_only=True),3):
    k,n,grid,q,mode,seed,obj = r[:7]
    assert r[16]==40 and r[18]<=40.000001 and r[20]=='normal' and r[27]=='feasible'
    assert mode in ('one_trip','multi_trip') and q in (2.27,5,10) and obj>0
    key = f'{k}-q{q:g}-'+('single' if mode=='one_trip' else 'multi')
    if key in tasks and tasks[key]['start']['objective']<=obj:
        continue
    if k not in hashes:
        archive = D.parent/'inputs'/(k+'.zip')
        with zipfile.ZipFile(archive) as z:
            for ext in ('.txt','.vmax_ij.txt','.theta_ijl.txt'):
                source = R/'data_0.95/instance_time_dependent/big_instance/normal'/(k+ext)
                assert z.read(k+ext)==source.read_bytes(),source
        hashes[k] = hashlib.sha256(archive.read_bytes()).hexdigest()
    start = dict(row=i,link=r[13],seed=seed,objective=obj,truck=json.loads(r[29]),drone=json.loads(r[30]))
    tasks[key] = dict(instance=k,n=n,mode=mode,kg=q,start=start,sha256=hashes[k])
assert len(tasks)==192 and len(hashes)==32
groups=[[] for _ in range(4)]
for i,key in enumerate(sorted(tasks)):
    t = tasks[key]
    seeds = old.get(key,{}).get('seeds',[])
    while len(seeds)<5:
        seed = secrets.randbelow(2_000_000_000)+10000
        if seed not in used:
            seeds.append(seed)
            used.add(seed)
    t['seeds'] = seeds
    groups[(i//6 + i%6)%4].append('          - {key: "'+key+'", instance: "'+t['instance']+'"}')
assert len({s for t in tasks.values() for s in t['seeds']})==960
template = (D/'workflow.template').read_text()
for part,rows in enumerate(groups,1):
    workflow = template.replace('@PART@',str(part)).replace('@ROWS@','\n'.join(rows))
    (R/f'.github/workflows/table-iv20-{part}.yml').write_text(workflow)
path.write_text(json.dumps(tasks,sort_keys=True,separators=(',',':'))+'\n')
