"""Separate raw trajectory reader. Does not use the benchmark scoring library."""
import numpy as np, yaml,csv
from pathlib import Path
from scipy.spatial.transform import Rotation
D=Path('data')
def read(f):
 with (D/f).open() as h:return list(csv.DictReader(h))
cfg=yaml.safe_load(Path('../week21l/configs/sensors.yaml').read_text())['transforms']
def transform(k):
 v=cfg['T_'+k];a=np.eye(4);a[:3,3]=v['xyz_m'];a[:3,:3]=Rotation.from_matrix(np.reshape(v['rotation_row_major'],(3,3))).as_matrix();return a
base=transform('base_lidar')
l1=transform('l1_imu_lidar')
body=np.linalg.solve(transform('base_body_imu'),base)
def project(a,e,q,point=False):
 t=a[:,0];assert np.all(np.diff(t)>0)
 j=np.clip(np.searchsorted(t,q),1,len(t)-1);i=j-1
 assert min(q)>=min(t)-2e-8 and max(q)<=max(t)+2e-8
 dt=t[j]-t[i];w=np.clip((q-t[i])/dt,0,1)[:,None]
 r=Rotation.from_quat(a[:,4:8])
 if point:r=Rotation.from_rotvec([0,0,-np.pi/2])*r
 p=a[:,1:4]+r.apply(e[:3,3])
 return p[i]*(1-w)+p[j]*w,(r[i[0]]*Rotation.from_rotvec(w[0]*(r[i[0]].inv()*r[j[0]]).as_rotvec())).as_matrix()@e[:3,:3]
results=[]
for row in read('front.csv'):
 n,m=row['run'],row['mode']
 if m not in ['fast','point','leg00','leg10','open']:continue
 q=np.loadtxt(D/(n+'.txt'));assert len(q)==int(row['N'])
 a=np.load('../week21/inputs/'+n+'_l1/reference.npz')['truth'].copy();a[:,0]/=1e9
 truth,g=project(a,base,q)
 if m=='open':x=np.loadtxt('../week21r/innovation/g/'+n+'/est/scans.csv',delimiter=',',skiprows=1,usecols=[0,*range(21,28)])
 else:x=np.loadtxt('../week21m/outputs/'+m+'/'+n+'/poses.txt')
 est,r=project(x,body if m.startswith('leg')else l1,q,m=='point')
 d=(est-est[0])@r@g.T-(truth-truth[0])
 errors=np.linalg.norm(d,axis=1)*1000
 v=dict(run=n,mode=m,ate=np.sqrt(np.mean(errors**2)),endpoint=errors[-1])
 v['max_diff_mm']=max(abs(v[k]-float(row[k]))for k in ['ate','endpoint'])
 results.append(v)
print(len(results),max(results,key=lambda a:a['max_diff_mm']))
assert max(a['max_diff_mm']for a in results)<1e-5
with open(D/'check.csv','w')as f:
 w=csv.DictWriter(f,list(results[0]));w.writeheader();w.writerows(results)
