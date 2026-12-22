"""Partition the fixed manifest and validate the merged outputs."""
import json,sys
from pathlib import Path
from statistics import mean
from run import tasks, previous, raw, save

def matrices():
    assert len(tasks)==645
    entries=[dict(key=k,instance=t['instance']) for k,t in tasks.items()]
    result={'instances':sorted({e['instance'] for e in entries})}
    for i in range(3):
        result[f'part{i+1}']={'include':entries[215*i:215*(i+1)]}
    assert [e['key'] for i in range(1,4) for e in result[f'part{i}']['include']]==list(tasks)
    for name,value in result.items():
        print(name+'='+json.dumps(value,separators=(',',':')))

def collect():
    rows=previous()
    index={(r['key'],r['day']):r for r in rows}
    assert len(index)==len(rows)==28800
    assert {p.stem for p in raw.glob('*.json')}==set(tasks)
    plans=[]
    count=0
    for key,t in tasks.items():
        res=json.loads((raw/(key+'.json')).read_text())
        assert res['key']==key and res['iterations']==3000 and res['search_seed']==t['search_seed']
        assert res['dates']==t['tests'] and set(res['tests'])==set(t['tests'])
        plan=res['plan']['metrics']
        assert plan['feasible'] and abs(res['initial']-t['makespan_s'])<1e-4
        assert plan['seconds']<=res['initial']+1e-6
        plans.append(dict(key=key,seed=t['seed'],search_seed=t['search_seed'],buffer=t['buffer'],
                          initial_s=res['initial'],final_s=plan['seconds'],iterations=res['iterations']))
        for day,date in t['tests'].items():
            r=index[key,day]
            assert r['date']==date and r['method']==t['method'] and int(r['buffer'])==t['buffer']
            test=res['tests'][day]
            r.update(test['metrics'],method=t['method']+'+3000',energy_J=test['audit']['energy_J'])
            count+=1
    assert count==1121
    groups={}
    for r in rows:
        groups.setdefault((r['instance'],r['fold'],r['seed'],r['date']),[]).append(r)
    assert len(groups)==2400
    refs=[]
    for (inst,fold,seed,date),group in groups.items():
        assert len(group)==12 and len({r['pi_s'] for r in group})==1
        old=float(group[0]['pi_s'])
        pi,source=old,'previous'
        for r in group:
            if str(r['feasible'])=='True' and float(r['seconds'])<pi:
                pi,source=float(r['seconds']),r['key']
        refs.append(dict(instance=inst,fold=fold,seed=seed,date=date,old_s=old,pi_s=pi,source=source))
        for r in group:
            r.update(previous_pi_s=old,pi_s=pi,gap=100*(float(r['seconds'])/pi-1),RF=str(r['RF'])=='True')
    summary=[]
    for day in ['monday','saturday','sunday']:
        for pol in ['P0','P1','P2']:
            for buf in [0,5,10,15]:
                block=[r for r in rows if r['day']==day and r['policy']==pol and int(r['buffer'])==buf]
                dates={r['date'] for r in block}
                assert len(block)==800 and len(dates)==4
                rates=[100*mean(r['RF'] for r in block if r['date']==date) for date in dates]
                excess=[float(r['max_pct']) for r in block if r['RF']]
                summary.append(dict(day=day,policy=pol,buffer=buf,n=len(block),RF_pct=mean(rates),
                    RF_min=min(rates),RF_max=max(rates),gap_pct=mean(r['gap'] for r in block),
                    excess_pct=mean(excess) if excess else ''))
    save('plans_new',plans)
    save('replays',rows)
    save('pi',refs)
    save('fig_2',summary)
    save('table_vii',[r for r in summary if r['buffer']==0])

if __name__=='__main__':
    {'matrices':matrices,'collect':collect}[sys.argv[1]]()
