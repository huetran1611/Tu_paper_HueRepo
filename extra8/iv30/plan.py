"""Regenerate the static Table IV matrix and inputs from the local archive."""
import json, hashlib, zipfile
from pathlib import Path
from collections import defaultdict
import openpyxl
D=Path(__file__).resolve().parent
R=D.parents[1]
w=openpyxl.load_workbook(R/'result_0.95/Archive_095/Table IV_chốt.xlsx',read_only=True,data_only=True)
g=defaultdict(lambda:defaultdict(list))
for r in w['Lượt'].iter_rows(min_row=3,values_only=True):
    g[r[0],r[3]][r[4]].append(r)
tasks={}
matrix=[]
checked={}
for (k,q),arms in sorted(g.items()):
    single,multi=[min(arms[m],key=lambda r:(r[6],r[5])) for m in ['one_trip','multi_trip']]
    if max(r[6] for r in arms['multi_trip'])<=single[6]+1e-7:
        continue
    assert multi[6]<=single[6]
    if k not in checked:
        path=D.parent/'inputs'/(k+'.zip')
        base=R/'data_0.95/instance_time_dependent/big_instance/normal'
        with zipfile.ZipFile(path) as z:
            for ext in ['.txt','.vmax_ij.txt','.theta_ijl.txt']:
                assert z.read(k+ext)==(base/(k+ext)).read_bytes(),(k,ext)
        checked[k]=hashlib.sha256(path.read_bytes()).hexdigest()
    starts=[single,multi]
    if (k,q)==('500.20.1',10):
        starts.extend([single,multi])
    elif not any(r[5]>=70 for r in arms['multi_trip']):
        starts.append(single)
    for j,r in enumerate(starts):
        seed=101+j
        assert all(row[5]!=seed for rows in arms.values() for row in rows)
        key=f"{k}-q{q}-s{seed}"
        tasks[key]=dict(instance=k,n=r[1],kg=q,seed=seed,sha256=checked[k],
            single_best=single[6],multi_best=multi[6],start=dict(mode=r[4],seed=r[5],
            link=r[13],objective=r[6],truck=json.loads(r[29]),drone=json.loads(r[30])))
        matrix.append('          - {key: "'+key+'", instance: "'+k+'"}')
assert len(tasks)==len(matrix)==40
(D/'starts.json').write_text(json.dumps(tasks,separators=(',',':')))
y=R/'.github/workflows/table-iv-40x30.yml'
template=y.read_text()
y.write_text(template.split('        include:\n')[0]+'        include:\n'+'\n'.join(matrix)+'\n    steps:\n'+template.split('    steps:\n')[1])
