import sys, hashlib
from pathlib import Path
home=Path.cwd().parent
sys.path.insert(0,str(home/'week21r/tools'))
from rbase import *
W=home/'week22'
def digest(p):
 h=hashlib.sha256()
 with p.open('rb')as f:
  for chunk in iter(lambda:f.read(1<<20),b''):h.update(chunk)
 return h.hexdigest()
def one(p,n):return subset(read(p),run=n)[0]
def audit(n):
 d=inp(n);src=one(Z/'data/inputs.csv',n);r=dict(run=n,raw_manifest=src['sha'])
 for f,k in zip(['cloud.bin','imu.bin','leg_inputs.bin','reference.npz'],['cloud','imu','leg','ref']):
  r[k]=digest(d/f)
  assert r[k]==src[k]==one(home/'week21n/data/verified_inputs.csv',n)[k]
  if k!='leg':
   for w in 'qr':assert r[k]==one(home/f'week21{w}/data/inputs.csv',n)[f]
 b=out('body',n);assert (b/'cloud.bin').samefile(d/'cloud.bin')
 for f in ['imu','kin','obs']:r['body_'+f]=digest(b/(f+'.bin'))
 assert r['imu']!=r['body_imu']
 pts=0;mins=[];maxs=[];errs=[];last=-1
 with (d/'cloud.bin').open('rb') as f:
  while a:=f.read(20):
   s,e,k=struct.unpack('<qqI',a);assert last<s<=e;last=s
   t=np.frombuffer(f.read(24*k),dtype='<f4').reshape(k,6)[:,4];assert len(t)==k and np.isfinite(t).all()
   mins.append(t.min());maxs.append(t.max());errs.append(abs((e-s)*1e-9-t.max()));pts+=k
 r.update(scans=len(mins),points=pts,min_s=min(mins),max_s=max(maxs),max_end_diff_s=max(errs))
 for m in ['fast','point','leg00','leg10']:
  assert json.loads((out(m,n)/'done.json').read_text())['code']==0
 a,c=[yaml.safe_load((out(m,n)/'map/config.yaml').read_text())for m in ['leg00','leg10']]
 assert a.pop('sensor_type')=='LIO' and c.pop('sensor_type')=='KILO' and a==c and not c['loop_closure_enable']
 x=np.fromfile(out('contact',n)/'contacts.bin',dtype='u1');h=one(Z/'data/contacts.csv',n)
 assert x.max()<=4 and len(x)==int(h['updates']) and np.count_nonzero(x)==int(h['contact']) and digest(out('contact',n)/'poses.txt')==digest(out('leg10',n)/'poses.txt')
 r.update(kilo=len(x),support=np.count_nonzero(x))
 for m,p in [('B',M/'outputs/B'/n),('bodyB',out('bodyB',n)),('open',home/'week21r/innovation/g'/n/'est')]:
  r[m]=sum(int(i['applied'])for i in read(p/'fusion.csv'));assert r[m]>0
 return r
def front():
 auditlog=[];scores=[];checks=[]
 old=[(w,read(home/w/'data'/f))for w,f in [('week22','front.csv'),('week21o','scores.csv'),('week21m','scores.csv')]]
 for n in primary:
  r=audit(n);auditlog.append(r);print(n,r['min_s'],r['max_s'],r['max_end_diff_s'],flush=True)
  z=np.load(home/'week21r/innovation/joint'/n/'poses.npz')
  paths={m:mapped(m,n)for m in ['fast','point','A','B','bodyA','bodyB','leg00','leg10','local','aloam']}
  paths['open']=(z['t'],z['X'])
  q,_=scans(n);q=q[at(*ref(n),q,.07)[1]]
  masks={m:at(*p,q)[1]for m,p in paths.items()};sel=np.logical_and.reduce(list(masks.values()))
  assert sel.mean()>=.95
  np.savetxt(D/(n+'.txt'),q[sel],fmt='%.12f')
  for a in assess(n,'common',paths):
   m=a['mode'];t,x=paths[m];a.update(individual=masks[m].mean(),source='rescore',pose_sha=hashlib.sha256(t.tobytes()+x.tobytes()).hexdigest())
   for name,table in old:
    rows=subset(table,run=n,mode=m)
    hits=[b for b in rows if all(abs(float(b[k])-a[k])<1e-6 for k in ['N','start','end','ate','xy','z','endpoint'])]
    if hits:
     b=hits[0];a['source']=name+'/'+b['group']
     for k in ['ate','xy','z','endpoint']:a[k]=float(b[k])
     break
   scores.append(a)
 save(D/'audit.csv',auditlog);save(D/'front.csv',scores)
if __name__=='__main__':front()
