"""Prepare verified simulation inputs without access to the original workbook."""
from pathlib import Path
import json,zipfile,sys,hashlib
import numpy as np
D=Path(__file__).resolve().parent
R=D.parent
sys.path.insert(0,str(R/'scripts'))
from hanoi_p2_cloud_pilot import Profiles
from hanoi_buffer10_cloud import profiles_for,DAYS
bundle=R/'data_0.95/Hanoi'
store=Profiles(bundle)
config=json.loads((D/'cases.json').read_text())
assert config['profiles_sha256']==store.manifest['profiles_sha256']
def pack(k):
    daily=store.daily(k)
    folder=bundle/'instances'/k
    dest=Path(k+'.zip')
    with zipfile.ZipFile(dest,'w',zipfile.ZIP_DEFLATED,compresslevel=2) as z:
        for filename in ('instance.txt','truck_distance_m.txt','drone_distance_m.txt'):
            z.write(folder/filename,filename)
        for fold in range(1,5):
            for pol in ('P0','P1','P2','PI'):
                for day in (['shared'] if pol in ('P0','P1') else DAYS):
                    name=f'{pol}-{fold}-{day}'
                    if pol=='P0':
                        train=[i for i in range(12) if i%4!=fold-1]
                        speed=np.repeat((1/(1/daily[train,...,2:11]).mean(axis=(0,3)))[...,None],12,axis=2)
                    else:speed=profiles_for(daily,store.data['hours'],fold,pol,day)[0]
                    z.writestr(name+'.bin',speed.transpose(2,0,1).astype('<f8').tobytes())
    Path(k+'.sha256').write_text(hashlib.sha256(dest.read_bytes()).hexdigest()+'  '+dest.name+'\n')
if __name__=='__main__':
    for k in sys.argv[1:]:pack(k)
