from pathlib import Path
import json,csv,sys,numpy as np
from scipy.spatial.transform import Rotation as Rot, Slerp
Q=Path.cwd()
D=Q/'data'
base=np.array([[-0.9655122329340933, 0.0, 0.26035769252054225, 0.28945], [0.0, 1.0, 0.0, 0.0], [-0.26035769252054225, 0.0, -0.9655122329340933, -0.046825], [0.0, 0.0, 0.0, 1.0]])
E=np.array([[-0.004590950586711939, -0.9901801048540347, -0.13972216403979346, -0.050233], [0.9985683180969721, 0.002907037320509953, -0.053412201106124574, 0.032472], [0.053293876437113315, -0.13976733912209155, 0.9887491358524849, 0.161842], [0.0, 0.0, 0.0, 1.0]])
bodyE=np.array([[-0.9655122329340933, 0.0, 0.26035769252054225, 0.31501999999999997], [0.0, 1.0, 0.0, 0.0], [-0.26035769252054225, 0.0, -0.9655122329340933, -0.089145], [0.0, 0.0, 0.0, 1.0]])
def read(p):
 with open(p)as f:return list(csv.DictReader(f))
def save(p,a):
 with open(p,'w') as f:
  w=csv.DictWriter(f,a[0]);w.writeheader();w.writerows(a)
def mat(a):
 x=np.tile(np.eye(4),(len(a),1,1));x[:,:3,3]=a[:,:3];x[:,:3,:3]=Rot.from_quat(a[:,3:7]).as_matrix();return x
def at(t,x,q,lim=.5):
 assert np.isfinite(x).all() and np.isfinite(t).all() and min(np.diff(t))>0
 k=np.clip(t.searchsorted(q),1,len(t)-1);mask=(q>=t[0]-2e-8)&(q<=t[-1]+2e-8)&((t[k]-t[k-1]<=lim+1e-8)|(abs(q-t[k])<2e-8)|(abs(q-t[k-1])<2e-8))
 y=np.tile(np.eye(4),(len(q),1,1));y[:,:3,:3]=Slerp(t,Rot.from_matrix(x[:,:3,:3]))(q.clip(t[0],t[-1])).as_matrix()
 y[:,:3,3]=np.array([np.interp(q,t,a)for a in x[:,:3,3].T]).T
 return y,mask
def rms(a):return np.mean(a*a)**.5
def score(n,m,t,T,X):
 y=T[0]@np.linalg.inv(X[0])@X;e=(y-T)[:,:3,3]*1000;z=e[:,2];a=np.linalg.norm(e,axis=1)
 arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(T[:,:2,3],axis=0),axis=1))]
 i=arc.searchsorted(np.arange(0,arc[-1]-10,.25));j=arc.searchsorted(arc[i]+10).clip(0,len(t)-1)
 revisit=''
 return dict(run=n,mode=m,N=len(t),start=t[0],end=t[-1],ate=rms(a),xy=rms(np.linalg.norm(e[:,:2],axis=1)),z=rms(z),mae=np.mean(abs(z)),peak=max(abs(z)),ten=rms(z[j]-z[i]) if len(i)else "",endpoint=a[-1],revisit=revisit),y
def metrics(n,m,t,T,x):
 r,y=score(n,m,t,T,x)
 i=np.arange(len(t));j=np.minimum(len(t)-1,t.searchsorted(t+.95));valid=np.abs(t[j]-t-1)<=.051
 i=i[valid];j=j[valid]
 rel=np.linalg.inv(T[j])@T[i]@np.linalg.inv(y[i])@y[j]
 r.update(rpe_mm=1000*rms(np.linalg.norm(rel[:,:3,3],axis=1)),rpe_deg=np.rad2deg(rms(Rot.from_matrix(rel[:,:3,:3]).magnitude())),pairs=len(i))
 return r
from scipy.optimize import linear_sum_assignment
from itertools import product
import struct,hashlib
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
import yaml
H=Q.parent
sys.path.insert(0,str(Path.home()/'graduate_design/tools'))
import revisit as be
paths=json.load(open('paths.json'))
def inputs(n):return Path(paths[n][0])
def ref(n):
 a=np.load(inputs(n)/'reference.npz')['truth'];return a[:,0]*1e-9,mat(a[:,1:8])@base
def scans(n):
 q=[]
 with (inputs(n)/'cloud.bin').open('rb') as f:
  while a:=f.read(20):
   _,e,k=struct.unpack('<qqI',a);q.append(e*1e-9);f.seek(k*24,1)
 return np.array(q)
def get(f):return np.loadtxt(f,ndmin=2)
def leg(d,mode):
 a=get(d/'trajectories'/(mode+'_imu_tum.txt'))
 return a[:,0],mat(a[:,1:])@bodyE
def graph(n,d):
 a=get(d/'nodes.txt');v=get(d/'local.txt');tr=mat(v[:,1:])@bodyE
 delta,h=at(a[:,1],mat(a[:,9:16])@np.linalg.inv(mat(a[:,2:9])),v[:,0])
 return (v[:,0],tr),(v[h,0],(delta@tr)[h])
def native(n,m,i):
 name=f'{n}_{m}_{i}';d=Q/'out'/name;p=Q/'upstream/legkilo/result'/name
 info=json.load((d/'done.json').open());assert info['exit']==0
 cfg=yaml.safe_load((d/'run.yaml').read_text());assert cfg.pop('temp_result_save_folder')==name and cfg==yaml.safe_load((Q/'configs'/(m+'.yaml')).read_text())
 contact=np.fromfile(d/'contacts.bin','u1');assert 0<contact.max()<=4
 count,nodes,queue,active,trigger,left=np.loadtxt(d/'counts.txt',dtype=int)
 assert queue==trigger==0 and active==(m!='off')
 u,v=leg(d,'frontend'),leg(d,'backend')
 f=getcsv(p/'frontend_frames.csv');s=getcsv(p/'submaps.csv',[0]+list(range(2,16)))
 assert len(s)==nodes and np.array_equal(s[:,0],np.arange(nodes))
 y=mat(f[:,4:]);x=mat(s[:,1:8]);b=mat(s[:,8:]);ids=f[:,2].astype(int);h=ids<nodes
 assert np.allclose(u[0],f[:,1],atol=1e-8,rtol=0) and np.allclose(v[0],f[h,1],atol=1e-8,rtol=0)
 err=abs((b@np.linalg.inv(x))[ids[h]]@y[h]@bodyE-v[1]).max();assert err<1e-6
 starts=[];ends=[]
 for k in range(nodes):
  z=f[ids==k];t=z[z[:,3]>0,1][0];starts.append(t);ends.append(z[-1,1])
  submaps.append(dict(run=n,mode=m,rep=i,id=k,start=z[0,1],origin=t,end=z[-1,1],frames=len(z)))
 a=read(p/'loop_edges.csv');attempt=([l.split()for l in (d/'attempts.txt').read_text().splitlines()])
 assert len(a)==sum(int(z[4])for z in attempt)==sum(int(z[3])for z in attempt)
 if m=='off':assert not a and not attempt
 g,ok=at(*ref(n),np.array(starts),.07);g=g@np.linalg.inv(bodyE)
 for row in a:
  l,r=int(row['i']),int(row['j']);meas=mat(np.array([list(row.values())[3:]],float))[0]
  delta=np.linalg.inv(g[r])@g[l]@meas;dist=np.linalg.norm(g[l,:3,3]-g[r,:3,3])
  mm=np.linalg.norm(delta[:3,3]);deg=np.degrees(Rot.from_matrix(delta[:3,:3]).magnitude())
  edges.append(dict(run=n,mode=m,rep=i,history=starts[l],query=starts[r],distance_m=dist,valid=int(ok[l]and ok[r]),residual_m=mm,deg=deg,large=int(mm>.5 or deg>10)))
 gap=cfg['loop_min_id_separation'];eligible=sum(r-l>=gap for r in range(nodes)for l in range(r))
 for l,r,k,y,z in attempt:candidates.append(dict(run=n,mode=m,rep=i,i=l,j=r,attempts=k,valid=y,fetched=z))
 cpu=(d/'usage').read_text().split()
 runs.append(dict(**info,scans=count,front=len(f),tail_queue=left,missing_submap=sum(~h),nodes=nodes,eligible=eligible,candidates=len(attempt),attempts=sum(int(z[2])for z in attempt),edges=len(a),updates=len(contact),support=sum(contact>0),cpu_s=float(cpu[0])+float(cpu[1]),rss_mb=float(cpu[2])/1024,reconstruction=err,trajectory=sha(d/'trajectories/frontend_imu_tum.txt'),submaps=sha(p/'frontend_frames.csv'),graph=sha(d/'trajectories/backend_imu_tum.txt'),edge_sha=sha(p/'loop_edges.csv')))
 return u,v
def getcsv(p,cols=None):return np.loadtxt(p,delimiter=',',skiprows=1,usecols=cols,ndmin=2)
def run(n):
 neg=n.startswith(('hold_13','hold_14'));ring=n.startswith('hold_');new26=n.startswith(('dock','flume','vault'))
 z=np.load(paths[n][2]);k=z['k']
 if new26:final=z['final']
 else:
  p0=Path(paths[n][2]).parent/'steps.csv';st=read(p0)if p0.exists()else [];ed=be.confirm(k,[r for r in st if r['family']=='primary']);_,final=be.solve(z,ed)
 orig={'open':(z['t'],z['X']),'closed':(z['t'],final)}
 q=scans(n);gt,h=at(*ref(n),q,.07)
 for i in range(3 if n in ['F07','hold_11_21530','dock0','vault0']else 1):
  f,off=native(n,'off',i);w,on=native(n,'on',i)
  assert np.array_equal(f[0],w[0]) and np.array_equal(f[1],w[1])
  if neg:continue
  methods=dict(front=f,off=off,on=on,**orig)
  groups=dict(loops=['off','on'])
  if not i:
   groups.update(local=['front','open'],global_pair=['on','closed'],ours=['open','closed'],four=['off','on','open','closed'])
   if (Q/'out'/(n+'_short_0/done.json')).exists():
    alt,methods['short']=native(n,'short',0);assert np.array_equal(alt[1],f[1]);groups['diagnostic']=['off','short']
   p=H/('week26'if new26 else 'week21q'if ring else 'week21o'if n.startswith('F')else 'week21p')/'benchmark'
   methods['clocal'],methods['carto']=graph(n,p/'carto'/n)
   zz=np.load((p if not n.startswith('F')else H/'week21p/benchmark')/'kiss'/n/'poses.npz')
   for m,u in [('klocal','local'),('kiss','final')]:methods[m]=zz['t'],zz[u]
   groups['others']=['clocal','carto','klocal','kiss','on','closed']
   old=(H/'week26/benchmark'if new26 else H/'week21m/outputs')/'leg10'/n/'poses.txt'
   if old.exists():
    y=get(old);methods['port']=y[:,0],mat(y[:,1:])@bodyE;groups['adapter']=['port','front']
  sample={m:at(t,y,q)for m,(t,y)in methods.items()}
  for group,ms in groups.items():
   keep=h&np.logical_and.reduce([sample[m][1]for m in ms]);cov=keep.sum()/h.sum()
   for m in ms:
    y,mask=sample[m];t=q[keep];a=metrics(n,m,t,gt[keep],y[keep])
    scores.append(dict(**a,group=group,rep=i,individual=sum(mask&h)/sum(h),coverage=cov,valid=int(cov>=.95),tail_s=q[-1]-t[-1]))
    if group in ['four','diagnostic']:
     tr=gt[keep][0]@np.linalg.inv(y[keep][0])@y[keep]
     error=(tr-gt[keep])[:,:3,3]*1000
     detail=np.linalg.norm(error,axis=1)
     assert abs(np.mean(detail**2)**.5-a['ate'])<1e-6
     if n in ['hold_11_21530','vault0','F07','dock0']:timeline.extend(dict(run=n,group=group,mode=m,time=l-t[0],error=e)for l,e in zip(t,detail))
     if group=='four':
      np.savez(Q/'aligned'/f'{n}_{m}.npz',t=t,error=error)
 print(n,[(r['mode'],round(r['ate'],2))for r in scores if r['run']==n and r['group']=='four'],flush=True)
if __name__=='__main__':
 (Q/'aligned').mkdir(exist_ok=True)
 scores=[];runs=[];submaps=[];edges=[];timeline=[];candidates=[]
 for n in sys.argv[1:] or paths:run(n)
 for k,a in [('scores',scores),('runs',runs),('submaps',submaps),('edges',edges),('timeline',timeline),('candidates',candidates)]:
  if a:save(D/(k+'.csv'),a)
