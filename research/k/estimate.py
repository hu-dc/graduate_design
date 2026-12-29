from inspect_k import *
from trackgraph import sample
from scipy.ndimage import uniform_filter1d as smooth
import time
def norm(x):return np.linalg.norm(x,axis=-1)
def align(y,x):return x[0]@np.linalg.inv(y[0])@y
def load(n):
 p=J/'outputs'/jm/n;e=f.frames(p,n)[0].extrinsic;u=f.up(p)
 t,x=f.scans(p,e)
 b=R/'week21d/outputs/B'/n if n in ns[:2]else O/'B'/n
 tb,B=f.scans(b,f.frames(b,n)[0].extrinsic);assert np.array_equal(t,tb)
 w=np.load(R/'week21i/data'/('slope_'+n+'.npz'))
 a=np.loadtxt(p/'fusion.csv',delimiter=',',skiprows=1,usecols=[0,4,7,8,9])
 i=t.searchsorted((a[:,0]*1e9).round().astype('i8'));keep=i<len(t);i=i[keep];a=a[keep];assert np.all(abs(t[i]*1e-9-a[:,0])<1e-5)
 v=np.zeros((len(t),3));ok=np.zeros(len(t),bool)
 ok[i]=(a[:,1]==1)&np.isfinite(a[:,2:]).all(1)
 v[i]=(x[i,:3,:3]@e[:3,:3].T@a[:,2:,None])[:,:,0]
 v[~ok]=0
 S=np.loadtxt(p/'scans.csv',delimiter=',',skiprows=1,usecols=range(37,46)).reshape(-1,3,3)
 S=S/np.maximum(np.trace(S,axis1=1,axis2=2)[:,None,None],1e-8)
 paths={}
 for k in ['adapt','yaw','gate']:
  Y=x.copy()
  if n not in ns[:2]:
   ts,_,z,_=sample(n,p,J/'graph'/n/k);Y[t.searchsorted(ts)]=z
   h=t.searchsorted(ts[-1]);Y[h:]=z[-1]@np.linalg.inv(x[h])@x[h:]
  paths[k]=Y
 return t,x,e,u,v,ok,S,paths,align(B,x),np.interp(t.astype(float),w['ns'],w['velocity'])
def solve(t,x,e,u,v,ok,S,graphs,B,offset):
 dt=np.diff(t,prepend=t[0])*1e-9;N=len(t)
 def flat(a):return a-np.outer(a@u,u)
 p=x[:,:3,3];r=x[:,:3,:3]@e[:3,:3].T;body=p-r@e[:3,3]
 dp=np.diff(body,axis=0,prepend=body[:1])
 dr=np.where(ok[:,None],v*dt[:,None],dp)
 dead=x.copy();dead[:,:3,3]=body[0]+np.cumsum(dr,axis=0)+r@e[:3,3]
 w=np.arange(0,N,50)
 def block(a):return np.add.reduceat(a,w,axis=0)
 d=flat(block(dp));l=flat(block(dr));D=norm(d);L=norm(l)
 unit=d/np.maximum(D[:,None],1e-8);count=block(np.ones(N))
 proj=np.einsum('ni,nij,nj->n',unit,block(S),unit)/count
 good=(D>.5)&(L>.5)&(count>=40)&(block(ok.astype(float))/count>.82)&((unit*l).sum(1)>.96*L)&(np.sum(r[w,:,0]*r[np.minimum(N-1,w+49),:,0],1)>.965)
 scale=np.clip(np.median(D[good]/L[good]),.94,1.04)if sum(good)>5 else 1.
 diff=l*scale-d;res=(unit*diff).sum(1)
 strength=np.clip((.18-proj)/.14,0,1)
 trust=np.clip((abs(smooth(res,3))-.015)/.055,0,1)
 weight=np.maximum(strength*.65,trust)*good
 def integrate(a):
  per=np.repeat(a/np.maximum(1,block(ok.astype(float)))[:,None],count.astype(int),axis=0)
  return np.cumsum(np.where(ok[:,None],per,0),axis=0)
 change=integrate(unit*(weight*np.clip(res,-.32,.32))[:,None])
 zz=(B[:,:3,3]-B[0,:3,3])@u+offset-offset[0]
 out={'dr':dead,'front':x,**graphs}
 for k in ['adapt','yaw','gate','front']:
  Y=out[k];z=(Y[:,:3,3]-Y[0,:3,3])@u
  gain=np.clip((np.ptp(smooth(zz,161))-.18)/.42,0.,.75)
  trend=smooth(z-zz,321,mode='nearest');height=zz+gain*(trend-trend[0])
  def put(key,delta,h):
   y=Y.copy();y[:,:3,3]+=delta+np.outer(h-z,u);out[key]=y
  put('full'if k=='adapt' else k+'plus',change,height)
  if k=='adapt':
   put('light',.5*change,height);put('allaxis',integrate(diff*weight[:,None]),height)
   put('nohor',0,height);put('noheight',change,z);put('onlyvel',change,zz);put('fixed',change,.5*(z+zz))
   put('nospec',integrate(unit*(good*trust*np.clip(res,-.32,.32))[:,None]),height)
   put('spectral',integrate(unit*(good*strength*np.clip(res,-.32,.32))[:,None]),height)
   put('unscaled',integrate(unit*(good*weight*np.clip((unit*(l-d)).sum(1),-.32,.32))[:,None]),height)
 return out,dict(scale=scale,blocks=len(w),valid=int(sum(good)),corrected=int(sum(weight>0)),gain=gain,peak=max(norm(change)),missing=int(sum(~ok)),leaks=int(sum(norm(np.diff(change,axis=0,prepend=change[:1]))[~ok]>1e-10)))
def run(n):
 a=load(n);start=time.perf_counter();out,row=solve(*a);row.update(run=n,ms=(time.perf_counter()-start)*1000,N=len(a[0]))
 assert all(np.isfinite(x).all()for x in out.values())and row['leaks']==0
 np.savez(K/'data'/(n+'.npz'),t=a[0],**out)
 print(n,flush=True);return row
if __name__=='__main__':
 with ProcessPoolExecutor(5)as pool:save(K/'data/online.csv',list(pool.map(run,ns)))
