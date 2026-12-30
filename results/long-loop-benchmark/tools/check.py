from score import *
import math
routes=json.load(open('configs/routes.json'))
worlds={r['scene']:r for r in read(D/'worlds.csv')}
def digest(p):
 s=hashlib.sha256()
 with open(p,'rb')as f:
  while b:=f.read(1<<20):s.update(b)
 return s.hexdigest()
def road(n,t):
 c=routes[n];v=np.array([c['start'][:2]]+c['targets']);d=np.diff(v,axis=0);length=np.linalg.norm(d,axis=1)
 a=np.loadtxt('runs/'+n+'/driver.csv',delimiter=',',skiprows=1,usecols=[0,1,2,8])
 ix=a[:,3].astype(int).clip(0,len(d)-1)
 progress=np.r_[0,length.cumsum()][ix]+np.clip(((a[:,1:3]-v[ix])*d[ix]).sum(1)/length[ix],0,length[ix])
 return np.interp(t,a[:,0],progress)
if __name__=='__main__':
 plan=[];cap=[];topics=[]
 for n,c in routes.items():
  w=worlds[n[:-1]];s=c['seed'];plan.append(dict(run=n,physics=s,lidar=s+10000,imu=s+20000,distance=w['distance'],extended_by=90 if n.startswith('tunnel')else 80,repeat=3 if n.endswith('0')else 1))
  p=Q/'runs'/n
  if not (p/'audit.json').exists():continue
  a=json.load(open(p/'audit.json'));z=json.load(open(p/'completion.json'));cfg=json.load(open(p/'run.json'))
  topics.extend(dict(**r) for r in a['streams'])
  t=ref(n)[0];b=np.loadtxt(p/'driver.csv',delimiter=',',skiprows=1);kin=Path(paths[n][1]);kinetic=np.memmap(kin,'float64','r').reshape(-1,35)
  cap.append(dict(run=n,reason=z['reason'],seconds=z['sim_duration'],raw_bytes=a['raw_bytes'],raw_sha=a['raw_sha'],world_sha=cfg['world_sha'],streams=len(a['streams']),reverse=sum(r['reverse']for r in a['streams']),paired=a['paired'],preserved=a['preserved'],truth=len(t),clock_back=sum(np.diff(t)<=0),peak_tilt=max(b[:,5]),min_clearance=min(b[:,9]),peak_height=max(b[:,3]),travel=np.linalg.norm(np.diff(b[:,:][::5,1:3],axis=0),axis=1).sum(),no_support=sum((kinetic[:,-4:]<20).all(1)),kin_frames=len(kinetic),kin_sha=digest(kin),cloud_sha=digest(inputs(n)/'cloud.bin'),leg_sha=digest(inputs(n)/'leg_inputs.bin')))
 for k,rows in [('inputs_plan',plan),('inputs',cap),('topics',topics),('capture_a',cap[:4]),('capture_b',cap[4:])]:
  if rows:save(D/(k+'.csv'),rows)
