import json,hashlib,math,os,resource,subprocess,sys,tempfile,zipfile,time
from pathlib import Path
D=Path(__file__).resolve().parent
def read(p):return json.loads(p.read_text())
def run(key,t,out,binary,smoke=False):
 k=t['instance'];n=t['n'];f=t['family'];seed=t['seed'];c=t['config']
 path=D/'inputs'/(k+'.zip')
 assert hashlib.sha256(path.read_bytes()).hexdigest()==read(D/'hashes.json')[k]
 it=9*n*math.ceil(math.sqrt(n))*(2 if c.endswith('_2x') else 1)
 if smoke:it=1
 params=read(D/'parameters.json')|dict(truck_capacity=40,drone_capacity=t.get('kg',2.27))
 env=os.environ.copy()
 args=[str(binary),k+'.txt','--attempts=1',f'--seed={seed}',f'--segment-iters={n}',f'--truck-vmax-file={k}.vmax_ij.txt',f'--truck-theta-file={k}.theta_ijl.txt']
 stdin='';limit=None
 if f=='iv':
  if t['mode']=='one_trip':env['IV_SINGLE']='1'
  r=t['start']
  stdin=''.join(' '.join(map(str,[len(a),*a]))+'\n' for a in r['truck']+r['drone'])+str(r['objective'])+'\n'
  limit=14400 if n==500 else 7200
  args.extend([f'--no-improve={it+1}',f'--process-time-limit={limit}'])
 elif f=='ii':
  env['PAPER_VARIANT']=c
  params.update(read(D/'ii/selected_configuration.json')['parameters'])
  if n==200:
   limit=7200
   args.append('--process-time-limit=7200')
 else:
  scenario=dict(A='A',B='C',C='B',D='D_paper',E='E')[c]
  args+=['--scenario='+scenario]
  if c!='A':
   a=read(out.parent/'baseline'/(key[:-1]+'A.json'))
   assert (a['instance'],a['seed'],a['scenario'],a['source_commit'])==(k,seed,'A',os.getenv('GITHUB_SHA'))
   limit=min(7200,a['cpu_seconds']) if n==200 else a['cpu_seconds']
   assert limit>0
   args.append(f'--process-time-limit={limit}')
 if not f.startswith('src') or c=='A':args.append(f'--iters={it}')
 args.extend('--'+x.replace('_','-')+'='+str(y) for x,y in params.items())
 out.mkdir(exist_ok=True)
 result=out/(key+'.json')
 args.append('--result-json='+str(result))
 with tempfile.TemporaryDirectory() as tmp,zipfile.ZipFile(path) as z:
  for ext in ('.txt','.theta_ijl.txt','.vmax_ij.txt'):z.extract(k+ext,tmp)
  before=resource.getrusage(resource.RUSAGE_CHILDREN);start=time.monotonic()
  with (out/(key+'.log')).open('w') as log:
   subprocess.run(args,input=stdin,text=True,cwd=tmp,env=env,stdout=log,stderr=subprocess.STDOUT,check=True)
  after=resource.getrusage(resource.RUSAGE_CHILDREN)
  elapsed=time.monotonic()-start
 cpu=after.ru_utime+after.ru_stime-before.ru_utime-before.ru_stime
 z=read(result)
 z.update(instance=k,config=c,source_commit=os.getenv('GITHUB_SHA'),run_id=os.getenv('GITHUB_RUN_ID'),measured_cpu_s=cpu,measured_elapsed_s=elapsed,task=t,requested_limit_s=limit)
 if not f.startswith('src'):z['cpu_seconds']=cpu
 result.write_text(json.dumps(z))
 assert z['n']==n and z['seed']==seed and z['parameters']['truck_capacity']==40 and z['parameters']['drone_capacity']==params['drone_capacity']
 if f.startswith('src'):assert z['scenario']==scenario and z['cpu_seconds']>0
 if z['stop_reason']=='iteration_budget':assert z['completed_iterations']==it and (not f.startswith('src') or c=='A')
 elif z['stop_reason']=='wall_limit':assert f=='src200'
 else:
  assert limit and z['stop_reason']==('process_cpu_limit' if f.startswith('src') else 'process_time_limit')
  assert abs(z['process_time_limit_seconds']-limit)<1e-6
 assert z['feasible'] and z['makespan']>0
 tr,dr=z['truck_routes'],z['drone_routes']
 assert len(tr)==len(dr)=={50:3,100:4,200:5,500:10}[n]
 assert sorted(x for a in tr+dr for x in a if x)==list(range(1,n+1))
 if f=='iv':
  assert z['makespan']<=r['objective']+1e-5
  if t['mode']=='one_trip':assert all(sum(x!=0 and y==0 for x,y in zip(a,a[1:]))<=1 for a in tr)
 print(key,z['makespan'],z['stop_reason'],cpu,flush=True)
if __name__=='__main__':
 key=sys.argv[1];t=read(D/'tasks.json')[key];f=t['family']
 source=dict(ii='solver',iv='tabubu_TimeDependent_v4',src='v4_table8',src200='v4_table8')[f]
 binary=D/'solver'
 subprocess.run(['g++','-std=c++17','-O3',str(D/f/(source+'.cpp')),'-o',str(binary)],check=True)
 run(key,t,D/'out',binary)
