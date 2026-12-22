"""One independent V1 cold solve. No external route or incumbent files are read."""
from pathlib import Path
import json,math,sys,zipfile,hashlib,os
import cplex,docplex
import mssvtde_solver_edge_time as v1
here=Path(__file__).resolve().parent
def read(name):return json.loads((here/name).read_text())
def save(path,obj):
 tmp=path.with_suffix('.tmp');tmp.write_text(json.dumps(obj,indent=2,default=str));tmp.replace(path)
def inputs(key,folder):
 assert key in read('cases.json')
 name,t=key.split('-');n=int(name.split('.')[0]);fleet=int(t)
 with zipfile.ZipFile(here/'instances.zip') as z:
  for ending in ('.txt','.theta_ijl.txt','.vmax_ij.txt'):
   (folder/(name+ending)).write_bytes(z.read(name+ending))
 path=folder/(name+'.txt')
 cfg,_,_,customers=v1.load_data(str(here/'config.json'),str(path))
 assert cfg['technician']['M_t (kg)']==40 and cfg['drone']['capacity_kg']==2.27
 assert len(customers)==n and sum(c['only_staff'] for c in customers)==1
 return path,fleet
def configure(mdl,verbose,stop_requested,solve_started):
 if mdl.number_of_mip_starts!=0:raise RuntimeError('Unexpected MIP start')
 vi=[c.name for c in mdl.iter_constraints() if (c.name or '').startswith('VI')]
 assert 'VI1' in vi and len(vi)==1+2*fleet
 mdl.parameters.randomseed.set(42)
 mdl.parameters.clocktype.set(2)
 mdl.parameters.mip.tolerances.mipgap.set(1e-4)
 assert mdl.parameters.threads.get()==1 and mdl.parameters.timelimit.get()==36000
 info.update(valid_inequalities=vi,mip_starts=mdl.number_of_mip_starts,variables=mdl.number_of_variables)
 save(out/'protocol.json',info)
 if dry:raise SystemExit(0)
 return mdl.solve(log_output=verbose)
if __name__=='__main__':
 key=sys.argv[1];dry='--build-only' in sys.argv
 out=Path.cwd();work=out/'work';work.mkdir(exist_ok=True)
 p,fleet=inputs(key,work)
 version=cplex.Cplex().get_version()
 if not version.startswith('22.1.'):raise RuntimeError(version)
 info=dict(case=key,cplex=version,docplex=docplex.__version__,start='cold',seed=42,limit_s=36000,threads=1,
           memory_bytes=10000000000,relative_gap=1e-4,commit=os.getenv('GITHUB_SHA'),solver_sha256=hashlib.sha256(Path(v1.__file__).read_bytes()).hexdigest())
 v1._solve_with_stop_request=configure
 def checkpoint(sol,bound,elapsed):
  save(out/'incumbent.json',dict(solution=sol,best_bound=bound,elapsed=elapsed))
 with open('cplex.log','w',buffering=1) as log:
  result=v1.solve(str(here/'config.json'),str(p),truck_count=fleet,drone_count=fleet,time_limit=36000,
   cplex_threads=1,cplex_workmem_mb=1024,cplex_nodefile=3,cplex_memory_emphasis=True,cplex_workdir=str(work),
   valid_inequalities=True,mip_start_routes=None,verbose=log,checkpoint=checkpoint)
 details=result['solve_details'];s=str(details.get('status','')).lower()
 available=result['solution_available']
 if 'error' in result['status'].lower():label='Error'
 elif available and 'optimal' in s:label='OptimalTolerance' if 'tolerance' in s else 'Optimal'
 elif available and 'time limit' in s:label='Feasible'
 elif not available and 'time limit' in s:label='None'
 elif not available and 'infeasible' in s:label='Infeasible'
 else:label='Review'
 result.update(case=key,label=label,solver_seconds=details.get('time'))
 save(out/'result.json',result)
 print(key,label,details,flush=True)
 if label in ('Error','Review') or result.get('extraction_warnings'):raise SystemExit(1)
