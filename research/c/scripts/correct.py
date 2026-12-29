"""Scan-time Z correction. No reference poses, commands, maps of the world or simulator state."""
from base import *
import time
from scipy.ndimage import uniform_filter1d
def unit(a):return a/np.maximum(1e-12,np.linalg.norm(a,axis=-1,keepdims=True))
def smooth(x,n):
 v=np.cumsum(np.vstack([np.zeros((1,x.shape[1])),x]),axis=0)
 a=np.arange(len(x))+1;b=np.maximum(0,a-n)
 return (v[a]-v[b])/(a-b)[:,None]
def compute(z):
 u=z['u'];X=z['X'];x=X[:,:3,3];N=len(x);t=z['ns'];dx=np.diff(x,axis=0,prepend=x[:1])
 pl=z['plane'];ids=np.where(np.isfinite(pl[:,0]))[0]
 v0=pl[0,:3] if len(ids) and ids[0]==0 and np.linalg.norm(pl[0,:3]-u)<.015 else u
 raw=z['gravity'];av=unit(smooth(np.where((np.linalg.norm(raw-u,axis=1)<.05)[:,None],raw,u),10))
 a0=unit(smooth(np.where((np.arange(N)<45)[:,None],av,u),20))
 zero=a0[min(44,N-1)] if N>44 else u
 # Assume flat initial patch only within 0.86 degrees of inertial up.
 origin=v0 if np.linalg.norm(v0-u)<.015 else u
 w=z['w'];trust=z['trusted'];foot=z['foot'];ok=z['ok']
 heights=-np.sum((foot@origin)*w,axis=1)
 dleg=np.zeros(N);sensed=np.zeros(N,bool)
 delta=np.diff(foot,axis=0,prepend=foot[:1]);same=np.minimum(w,np.roll(w,1,axis=0));same[0]=0
 enough=(same.sum(1)>.18)&ok&np.roll(ok,1)
 legdz=-((delta@origin)*same).sum(1)/np.maximum(1e-6,same.sum(1))
 dleg[enough]=np.clip(legdz-dx@origin,-.005,.005)[enough]
 # Travel weighted, causal drift correction. Remove apparent pitch in the map, keep true elevation.
 def proj(v,ref):
  m=np.sum((v-ref)*dx,axis=1)
  return np.cumsum(np.where((np.linalg.norm(dx,axis=1)<.18)&(np.diff(t,prepend=t[0])<300000001),m,0))
 out={'contact':np.cumsum(dleg),'imu':proj(av,origin),'gyro':proj(z['gyro'],u),'dual':proj(unit(z['gyro']+z['gyro2']),u)}
 # Local ground normal and elevation inferred from a plane fit and contacts.
 nv=np.tile(origin,(N,1));combo=nv.copy();step=np.zeros(N);confidence=np.zeros(N)
 distance=np.zeros(N);accepted=0;res=[];normals=[];legvotes=0;refheight=None
 ip=0;bias=origin.copy();hc=0.;dc=0.;last=None;state=0.
 for j in ids:
  k=ids[ip+1] if ip+1<len(ids) else N;ip+=1
  norm=pl[j,:3];g=av[j];tilt=np.linalg.norm(norm-g);dev=pl[j,5];clearance=pl[j,3]
  lo=max(0,j-9);sel=trust[lo:j+1]
  # Weighted contact residual for the sphere centre relative to the observed local plane.
  q=foot[lo:j+1]@norm+clearance
  r=np.sum(q*w[lo:j+1],axis=1)
  # Only contemporaneous feet for the metric check, past frames only for support quality.
  trusted=bool(sel.mean()>=.40 and ok[j] and -.02<r[-1]<.065)
  if ok[j]:res.append(r[-1])
  if trusted:legvotes+=1
  if refheight is None:refheight=clearance
  flat=tilt<.015 and dev<.009 and pl[j,4]>=30
  if flat:
   bias=unit(.3*bias+.7*norm);accepted+=1
  nv[j:k]=bias
  # Smoothly blend normals only when accelerometry agrees, otherwise preserve the measured grade.
  blend=(.7 if trusted else .15)*np.clip((.015-tilt)/.009,0,1)*np.clip((.014-dev)/.010,0,1)
  combo[j:k]=blend*norm+(1-blend)*av[j:k]
  confidence[j:k]=blend
  # Distinct distance-only control: connect consecutive coplanar flat detections, do not bridge slope changes.
  if flat and last is not None and np.linalg.norm(x[j]-x[last])<.95:
   inc=(clearance-pl[last,3])-(x[j]-x[last])@origin
   if abs(inc)<.025:dc+=inc
   if trusted and trust[last]:
    front=-np.sum((foot[j]@norm)*w[j]);prev=-np.sum((foot[last]@pl[last,:3])*w[last])
    # Leg clearance at two observations plus robust local plane clearance.
    diff=.8*inc+.2*(front-prev-(x[j]-x[last])@origin)
    if abs(diff)<.025:hc+=diff
  last=j if flat else None
  step[j:k]=hc;distance[j:k]=dc
 out.update(normal=proj(nv,origin),distance=distance,window=step,fusion=proj(unit(combo),origin))
 # Independent test of a specific force anchor with no flat initial patch assumption.
 out['inertial']=proj(av,u)
 from hybrid import guided
 out.update(guided(z,av,origin,dx,ids,trust,ok))
 for k,a in out.items():
  assert np.isfinite(a).all() and abs(a[0])<1e-10
 return out,dict(scans=N,planes=len(ids),flat=accepted,votes=legvotes,stance=sum(enough),foot_median=np.median(res) if res else None,angle0=np.degrees(np.arccos(np.clip(u@origin,-1,1))),acc95=np.percentile(np.linalg.norm(av-u,axis=1),95)*57.2958)
def one(n):
 z=dict(np.load(D/'measurements'/(n+'.npz')));t=time.perf_counter();a,r=compute(z);dt=time.perf_counter()-t
 r.update(run=n,ms=dt*1e3)
 np.savez(O/(n+'.npz'),**a)
 return r
if __name__=='__main__':
 devmode='dev' in sys.argv
 with ProcessPoolExecutor(3) as pool:save(('develop' if devmode else 'review')+'_features.csv',list(pool.map(one,dev if devmode else review())))
