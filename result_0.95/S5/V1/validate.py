"""Check the complete cold-start matrix on a hosted runner without solving."""
import ast, hashlib, itertools, json, math, zipfile
from pathlib import Path
P=Path(__file__).resolve().parent
def check(ok):
 if not ok:raise ValueError('Invalid S5 input')
for path in P.glob('*.py'):ast.parse(path.read_text(encoding='utf-8-sig'))
cases=json.loads((P/'cases.json').read_text())
names=[f'{n}.{g}.{i}' for n,g,i in itertools.product((6,10,12,20),(5,10,20),range(1,5))]
check(len(cases)==96 and set(cases)=={f'{k}-{t}' for k in names for t in [1,2]})
config=json.loads((P/'config.json').read_text())
check(config['technician']['M_t (kg)']==40 and config['drone']['capacity_kg']==2.27)
with zipfile.ZipFile(P/'instances.zip') as z:
 check(len(z.namelist())==144 and z.testzip() is None)
 for k in names:
  n=int(k.split('.')[0])
  lines=z.read(k+'.txt').decode().splitlines()
  clients=[row.split() for row in lines[6:]]
  check(len(clients)==n and int(lines[2].split()[1])==n)
  check(all(len(row)==7 and row[2] in ('0','1') for row in clients))
  check(sum(int(row[2]) for row in clients)==n*95//100)
  for suffix,slots in [('vmax_ij',1),('theta_ijl',12)]:
   arcs=z.read(k+'.'+suffix+'.txt').decode().splitlines()[1:]
   check(len(arcs)==n*(n+1)*slots)
   keys=set()
   for line in arcs:
    *idx,value=line.split()
    i,j,*l=map(int,idx)
    check(i!=j and 0<=i<=n and 0<=j<=n and math.isfinite(float(value)) and float(value)>0)
    check((not l and slots==1) or (slots==12 and len(l)==1 and 0<=l[0]<12))
    keys.add((i,j,*l))
   check(len(keys)==len(arcs))
print('Validated 48 instances / 96 fleet cases / 144 input files. No optimization started.')
print('V1 SHA256:',hashlib.sha256((P/'mssvtde_solver_edge_time.py').read_bytes()).hexdigest())
