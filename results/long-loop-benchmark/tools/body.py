import sys,struct,numpy as np
from pathlib import Path
q=Path.cwd()
n=sys.argv[1];d=Path("inputs")/(n+"_l1")
if n:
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
