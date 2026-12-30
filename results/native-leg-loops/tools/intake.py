from pathlib import Path
import csv,json,struct,hashlib,subprocess
import numpy as np
q=Path.cwd();h=q.parent
def read(p):return list(csv.DictReader(p.open()))
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def save(p,a):
 with p.open('w')as f:
  w=csv.DictWriter(f,a[0]);w.writeheader();w.writerows(a)
for w,k in [('week22','frozen'),('week21r','locked'),('week21r','auxiliary')]:subprocess.run(['sha256sum','--quiet','-c','data/'+k+'.sha'],cwd=h/w,check=True)
src=h/'week21r';u=q/'upstream'
assert subprocess.check_output(['git','rev-parse','HEAD'],cwd=u,text=True).strip()=='f3a5bd2edd08cdc4decb2793fea426ea48949a08'
for r in read(h/'week26/data/locks.csv'):
 if r['source']=='week23' and r['file']in ['frontend.json','go2_l1.yaml']:assert sha(Path.home()/'graduate_design/tools'/r['file'])==r['sha256']
old={x['run']:Path(x['source'])for x in read(src/'data/inputs.csv')}
rows=[];loc={}
for w in ['week24','week26']:
 for x in read(h/w/'data/inputs.csv'):
  n=x['run'];b=w=='week26';d=h/w/'inputs'/(n+'_l1')if b else old[n]
  joint=(h/w/'release'if b else (h/w if n.startswith(('hold_11','hold_12'))else src)/'innovation/joint')/n/'poses.npz'
  assert joint.exists()and (b or sha(joint)==x['poses']),n
  for k in ['cloud.bin','imu.bin','reference.npz']:assert sha(d/k)==x[k],(n,k)
  kin=q/'body'/n;kin.mkdir(exist_ok=True,parents=True)
  cloud=d/'cloud.bin';leg=d/'leg_inputs.bin'
  print(n,flush=True)
  imu=[];joints=[];ft=[[]for _ in range(4)]
  with (d/'leg_inputs.bin').open('rb')as f:
   while z:=f.read(13):
    t,k,size=struct.unpack('<qBI',z);b=f.read(size)
    if not k:imu.append((t,*struct.unpack_from('<3d',b,len(b)-192),*struct.unpack_from('<3d',b,len(b)-96)))
    elif k==5:
     assert len(b)==572 and b[28:30]==b'FR'
     joints.append((t,*struct.unpack_from('<12d',b,268),*struct.unpack_from('<12d',b,372)))
    else:ft[k-1].append((t,max(0,struct.unpack_from('<d',b,44)[0])))
  u=np.array(imu);t=u[:,0];qs=np.array(joints)
  def align(a):
   a=np.array(a);ix=a[:,0].searchsorted(t,'right')-1
   v=a[ix,1:].copy();v[(ix<0)|(t-a[ix,0]>30000000)]=0;return v
  v=np.column_stack([align(joints)]+[align(a)for a in ft]);v[v[:,0:24].sum(axis=1)==0,24:]=0
  m=np.c_[t*1e-9,u[:,1:],v];assert m.shape[1]==35 and min(np.diff(m[:,0]))>0 and np.isfinite(m).all()
  k=kin/'kin.bin';m.tofile(k)
  prior=(h/'week26/benchmark/body' if b else h/'week21m/outputs/body')/n/'kin.bin'
  if prior.exists():assert sha(prior)==sha(k)
  times=[]
  with cloud.open('rb')as f:
   while a:=f.read(20):
    l,r,count=struct.unpack('<qqI',a);z=np.frombuffer(f.read(count*24),dtype='<f4').reshape(count,6)
    assert abs(z[:,4].max()*1e9-(r-l))<10 and z[:,4].min()>=0
    times.append(r)
  assert min(np.diff(times))>0
  loc[n]=list(map(str,[d,k,joint]))
  rows.append(dict(run=n,source=w,scans=len(times),kin=len(m),contact_samples=int((v[:,24:].max(1)>30).sum()),reuse_kin=int(prior.exists()),cloud=sha(cloud),leg=sha(leg),body=sha(k),truth=sha(d/'reference.npz'),ours=sha(joint)))
assert len(rows)==len(set(r['cloud']for r in rows))==28
save(q/'data/inputs.csv',rows);(q/'paths.json').write_text(json.dumps(loc))
