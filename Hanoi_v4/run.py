from pathlib import Path
import os,json,zipfile,resource,sys,subprocess,tempfile,math,time
from array import array
D=Path(__file__).resolve().parent
config=json.loads((D/'cases.json').read_text())
params=json.loads((D/'parameters.json').read_text())
def matrix(path):
 a=[[0.]*101 for i in range(101)]
 for l in path.read_text().splitlines():
  if l.strip() and not l.startswith('#'):
   i,j,v=l.split();a[int(i)][int(j)]=float(v)
 return a
def check(routes,speed,cust,td,dd,off):
 t,d=routes
 late=0.;peak=[0.,0.];energy_max=0.;end=0.
 for drone,r in enumerate(routes):
  time=load=energy=0.
  latest=math.inf
  for u,v in zip(r,r[1:]):
   if u==v:continue
   if drone:
    dt=50/15.6+dd[u][v]/31.3+50/7.8
    time+=dt;energy+=dt*(1329+24.2*load)
   else:
    dist=td[u][v]
    while dist>1e-9:
     slot=int(time//3600)+2
     velocity=speed[min(slot,11)*10201+101*u+v]/3.6
     boundary=(slot-1)*3600 if slot<11 else math.inf
     if dist<=(boundary-time)*velocity:
      time+=dist/velocity;break
     dist-=(boundary-time)*velocity
     time=boundary
   if v:
    load+=cust[v][3];time+=cust[v][5-drone]
    latest=min(latest,time+cust[v][6])
   else:
    late=max(late,time-latest);peak[drone]=max(peak[drone],load)
    energy_max=max(energy_max,energy);load=energy=0.;latest=math.inf
  end=max(end,time)
 blocked=sorted(off.intersection(d))
 good=not blocked and peak[0]<=40+1e-8 and peak[1]<=2.27+1e-8 and energy_max<=7200000+1e-6
 return dict(seconds=end,excess_s=late,truck_kg=peak[0],drone_kg=peak[1],energy_J=energy_max,blocked=' '.join(map(str,blocked)),valid=good,feasible=good and late<=1e-8)
def run(key,solver,archive,out,seconds=60,slots=10):
 t=config['cases'][key];out=Path(out).resolve();out.mkdir(exist_ok=True,parents=True)
 with tempfile.TemporaryDirectory() as tmp,zipfile.ZipFile(archive) as z:
  d=Path(tmp)
  for file in ['instance.txt','truck_distance_m.txt','drone_distance_m.txt']:z.extract(file,d)
  td,dd=[matrix(d/(v+'_distance_m.txt')) for v in ['truck','drone']]
  lines=(d/'instance.txt').read_text().splitlines()
  cust=[[0]*7]+[list(map(float,r.split())) for r in lines[6:]]
  off={i for i in range(1,101) if not cust[i][2]}
  assert len(cust)==101 and len(off)==5 and all(c[6]==3600 for c in cust[1:])
  limit=3600-36*t['buffer']
  (d/'instance.txt').write_text('\n'.join(lines[:6]+[l.rsplit(None,1)[0]+' '+str(limit) for l in lines[6:]])+'\n')
  def profile(name):
   a=array('d');a.frombytes(z.read(name+'.bin'));assert len(a)==122412 and sys.byteorder=='little' and min(a)>0
   return a
  speed=profile(t['profile'])
  tests={day:profile('PI-'+str(t['fold'])+'-'+day) for day in t['tests']}
  with (d/'theta').open('w') as f:
   for n in range(20402,len(speed)):
    h,pos=divmod(n,10201);i,j=divmod(pos,101)
    f.write(f'{i} {j} {h-2} {speed[n]/3.6/15.6464:.17g}\n')
  args=[str(Path(solver).resolve()),'instance.txt','--attempts=1','--segment-iters=100','--trucks=1','--drones=1','--truck-capacity=40','--drone-capacity=2.27',f'--process-time-limit={seconds}','--result-json=result.json','--truck-distance-file=truck_distance_m.txt','--drone-distance-file=drone_distance_m.txt','--truck-theta-file=theta','--time-boundaries-sec='+','.join(str(3600*i) for i in range(10))]
  args.extend('--'+a.replace('_','-')+'='+str(v) for a,v in params.items())
  stdin=''.join(' '.join(map(str,[len(a),*a]))+'\n' for a in [t['truck'],t['drone']])+str(t['objective'])+'\n'
  def evaluate(routes,prof,deadline):
   for c in cust[1:]:c[6]=deadline
   assert sorted(u for route in routes for u in route if u)==list(range(1,101)) and all(r[0]==r[-1]==0 for r in routes)
   a=check(routes,prof,cust,td,dd,off);assert a['valid']
   a.update(limit_s=deadline,makespan_sec=a['seconds'],RF=not a['feasible'])
   return a
  initial=evaluate([t['truck'],t['drone']],speed,limit)
  assert initial['feasible'] and abs(initial['seconds']-t['objective'])<1e-5
  for slot,seed in enumerate(t['seeds'][:slots],1):
   dest=out/f'{key}-s{slot:02d}.json';assert not dest.exists()
   before=resource.getrusage(resource.RUSAGE_CHILDREN)
   proc=subprocess.run(args+[f'--seed={seed}'],input=stdin,text=True,cwd=d,capture_output=True,timeout=seconds+90)
   if proc.returncode:raise RuntimeError((proc.returncode,proc.stderr[-1200:],proc.stdout[-800:]))
   after=resource.getrusage(resource.RUSAGE_CHILDREN)
   a=json.loads((d/'result.json').read_text())
   assert a['feasible'] and a['seed']==seed and a['parameters']==dict(params,truck_capacity=40,drone_capacity=2.27) and a['stop_reason']=='process_time_limit', (a['feasible'],a['seed'],seed,a['parameters'],a['stop_reason'])
   assert a['completed_iterations']>0 and a['elapsed_seconds']>=seconds and a['iteration_budget'] is None
   assert all(a['enabled_components'].values()) and a['enabled_components']['neighborhoods']==9
   routes=a['truck_routes']+a['drone_routes'];assert len(routes)==2
   plan=evaluate(routes,speed,limit)
   assert plan['feasible'] and abs(plan['seconds']-a['makespan'])<1e-5 and plan['seconds']<=t['objective']+1e-5
   plan['cpu_s']=after.ru_utime+after.ru_stime-before.ru_utime-before.ru_stime
   replay={day:dict(date=t['tests'][day],**evaluate(routes,v,3600)) for day,v in tests.items()}
   solution=''.join(kind+' 1: '+' '.join(map(str,r))+'\n' for kind,r in zip(['Truck','Drone'],routes))
   record=dict(key=key,slot=slot,seed=seed,solution=solution,source=t,plan=plan,tests=replay,v4=a,initial_s=t['objective'],iterations=a['completed_iterations'],search_s=a['elapsed_seconds'],profiles_sha256=config['profiles_sha256'],commit=os.getenv('GITHUB_SHA'),run_id=os.getenv('GITHUB_RUN_ID'),repo=os.getenv('GITHUB_REPOSITORY'))
   dest.write_text(json.dumps(record));print(key,slot,seed,a['completed_iterations'],t['objective'],plan['seconds'],flush=True)
if __name__=='__main__':run(*sys.argv[1:])
