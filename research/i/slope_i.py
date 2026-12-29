from measure_h import *
import time
def first(z,g):
 X=z['X'];p=X[:,:3,3];q=z['ns'];P=z['plane'];u=z['u']
 dp=np.diff(p,axis=0,prepend=p[:1]);dt=np.diff(q,prepend=q[0])
 a=np.linalg.norm(g-u,axis=1)<.055
 g=np.where(a[:,None],g,u)
 tilt=np.sum((g-u)*dp,axis=1)
 tilt[1:]=np.sum(((g[:-1]+g[1:])*.5-u)*dp[1:],axis=1)
 tilt[(dt>3e8)|(np.linalg.norm(dp,axis=1)>.18)]=0
 base=np.cumsum(tilt)
 good=np.isfinite(P).all(axis=1)&(P[:,4]>=30)&(P[:,5]<.006)
 ii=np.where(good)[0];i=ii[:-1];j=ii[1:]
 dx=p[j]-p[i];dn=np.linalg.norm(P[j,:3]-P[i,:3],axis=1)
 ok=(dn<.012)&(q[j]-q[i]<=1.2e9)&(np.linalg.norm(dx,axis=1)<.85)
 gap=np.linalg.norm(P[:,:3]-g,axis=1)
 flat=(gap[i]<.007)&(gap[j]<.007)
 d=P[j,3]-P[i,3]-dx@u
 trend=(base[j]-base[i]);res=d-trend
 # Interior sloped patches use signed plane heights with no flat-world assumption.
 slope=P[i,:3]-g[i]+P[j,:3]-g[j]
 dh=d-.5*np.sum(slope*dx,axis=1)
 def correction(v,mask):
  y=np.zeros(len(q));y[j]=np.where(mask&ok&(abs(v)<.018),v,0.)
  return np.cumsum(y)
 return dict(gravity=base,ground=correction(d,flat),unguarded=base+correction(res,ok),protect=base+correction(res,flat),incline=base+correction(np.where(flat,res,.5*(dh-trend)),ok))
def source_eval(z,g):
 p=z['X'][:,:3,3];P=z['plane'];q=z['ns'];u=z['u'];N=len(q)
 origin=P[0,:3] if np.linalg.norm(P[0,:3]-u)<.015 and P[0,5]<.009 and P[0,4]>=30 else u
 a=first(z,g)['protect'];b=first(dict(z,u=origin),g)['protect']
 # The locally level displacement projection is relative to the initial plane.
 from collections import defaultdict
 table=defaultdict(list)
 axis=np.cross(u,[0.,1.,0.]);axis/=np.linalg.norm(axis)
 xy=p@np.stack([axis,np.cross(u,axis)],1)
 cells=np.floor(xy/.35).astype(int);pairs=[]
 for j,(x,y) in enumerate(cells):
  cand=[i for l in range(x-1,x+2)for h in range(y-1,y+2)for i in table[l,h] if q[j]-q[i]>=15e9]
  if cand:
   vals=np.sum((xy[cand]-xy[j])**2,axis=1);k=vals.argmin()
   if vals[k]<.35**2:pairs.append((cand[k],j))
  if j%3==0:table[x,y].append(j)
 def lock(raw,up):
  level=p@up+raw;diff=np.zeros(N);offset=0.
  for i,j in pairs:
   if not np.isfinite(P[i]).all() or not np.isfinite(P[j]).all():continue
   if P[i,5]>.006 or P[j,5]>.006:continue
   gradient=.5*(g[i]-P[i,:3]+g[j]-P[j,:3])
   change=P[j,3]-P[i,3]+gradient.dot(p[j]-p[i])
   dz=change-(level[j]-level[i]+offset)
   if abs(dz)<.12:
    step=np.clip(.25*dz,-.003,.003);diff[j]=step;offset+=step
  return raw+np.cumsum(diff)
 ids=np.where(np.isfinite(P[:,0])&(P[:,4]>=30)&(P[:,5]<.009))[0]
 i=ids[:-1];j=ids[1:];d=p[j]-p[i];gap=np.linalg.norm(P[:,:3]-g,axis=1)
 raw=first(dict(z,u=origin),g)['gravity']
 e=P[j,3]-P[i,3]-d@origin-(raw[j]-raw[i])
 use=(gap[i]<.012)&(gap[j]<.012)&(np.linalg.norm(d,axis=1)<.95)&(abs(e)<.022)
 inc=np.zeros(N);inc[j]=np.where(use,e,0.);wide=raw+np.cumsum(inc)
 return dict(origin=b,anchor=lock(a,u),both=lock(b,origin),wide=wide,wideanchor=lock(wide,origin))
def estimates(z,g):
 raw=z['gravity']
 raw=np.where((np.linalg.norm(raw-z['u'],axis=1)<.05)[:,None],raw,z['u'])
 def smooth(v):
  a=np.cumsum(np.vstack([np.zeros((1,3)),v]),axis=0)
  x=a[1:]-a[np.maximum(0,np.arange(1,len(a))-10)]
  return x/np.linalg.norm(x,axis=1)[:,None]
 ans={}
 for name,weight in [('velocity',1.),('blend',.5),('dominant',.8)]:
  val=source_eval(z,smooth(weight*raw+(1-weight)*g))
  ans[name]=val['wideanchor'];ans[name+'free']=val['wide']
 return ans
def one_v(n):
 z=dict(np.load((prior if n in ns[:2]else H)/'data/measurements'/(n+'.npz')))
 p=R/'week21d/outputs/B'/n if n in ns[:2]else O/'B'/n
 ex=f.frames(p,n)[0].extrinsic;q=z['ns'];X=z['X']
 v=np.fromfile((R/'week21h/outputs/ciFsplitwalkhighplanefastspect-audit'/n/'vqf.bin'),'f8').reshape(-1,4)
 ix=np.searchsorted(v[:,0],q*1e-9+1e-10,side='right')-1
 assert min(ix)>=0
 g=(X[:,:3,:3]@ex[:3,:3].T@v[ix,1:,None])[:,:,0]
 st=time.perf_counter();out=estimates(z,g);elapsed=time.perf_counter()-st
 cut=len(q)//2
 short={k:(a[:cut]if k in ['ns','X','plane','gravity']else a) for k,a in z.items()}
 for k,w in estimates(short,g[:cut]).items():assert np.allclose(w,out[k][:cut],atol=1e-10,rtol=0)
 np.savez_compressed(Z/'data'/('slope_'+n+'.npz'),ns=q,**out)
 if n in ns[:2]:
  T=f.gt(n,q,ex);Y=T[0]@np.linalg.inv(X[0])@X
 else:
  y=np.load(D/'formal'/n/'paths.npz');T=y['truth'];Y=y['B'];ids=q.searchsorted(y['t']);assert np.array_equal(q[ids],y['t'])
  q=y['t'];out={k:x[ids]-x[ids[0]]for k,x in out.items()}
 paths={}
 for k,w in out.items():
  paths[k]=Y.copy();paths[k][:,2,3]+=w
 s=score(n,q,T,paths);h=[] if n in ns[:2]else f.terrain(n,q,T,paths)[0]
 if n in ns[:2]:assert all(x['pairs']==97 for x in s)
 return s,h,dict(run=n,N=len(X),ms=elapsed*1000)
if __name__=='__main__':
 a=[];b=[];c=[]
 for n in ns:
  s,h,t=one_v(n);a+=s;b+=h;c.append(t)
 for name,rows in [('slope',a),('slope_levels',b),('slope_overhead',c)]:save(Z/('data/'+name+'.csv'),rows)
 for k in sorted(set(r['mode']for r in a)):
  x=[v for v in b if v['mode']==k and v['required']]
  print(k,len(x),sum(v['ok']for v in x),sum(v['ok']and abs(v['truth'])<.1 for v in x),[round(v['loop'],2)for v in a if v['mode']==k and v['run']in ns[:2]])
