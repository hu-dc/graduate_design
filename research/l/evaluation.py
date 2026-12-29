from post import *
from scipy.ndimage import uniform_filter1d as smooth
def norm(x):return np.linalg.norm(x,axis=-1)
def aligned(x,T):return T[0]@np.linalg.inv(x[0])@x
K=R/'week21k'
def results(n):
 q,T,p=load(n)
 src=dest(n,G)
 for key in ['raw','gate','adapt','yaw']:
  t,x,z,e=sample(n,src,Z/'graph'/n/key)
  a,X=f.scans(src,e);ix=a.searchsorted(t);X[ix]=z
  if ix[-1]+1<len(X):X[ix[-1]+1:]=z[-1]@np.linalg.inv(x[-1])@X[ix[-1]+1:]
  assert np.array_equal(a[a.searchsorted(q)],q)
  p['L'+key]=aligned(X[a.searchsorted(q)],T)
 w=np.load(K/'data'/(n+'.npz'));ii=w['t'].searchsorted(q);assert np.array_equal(w['t'][ii],q)
 for k in ['front','adapt','full','yawplus','dr']:p[k]=aligned(w[k][ii],T)
 p['A']=np.load(D/'formal'/n/'paths.npz')['A']
 for m,src0 in [('H',R/'week21h/outputs/ciFsplitwalkhighplanefastspect-audit'/n),('I',R/'week21i/outputs/ciFsplitwalkhighplanefastvertical-audit'/n)]:
  a,X=f.scans(src0,f.frames(src0,n)[0].extrinsic)
  if m=='I':
   t,x,y,_=sample(n,src0,R/'week21i/graph'/n/'adapt');X[a.searchsorted(t)]=y
   X[a>t[-1]]=y[-1]@np.linalg.inv(x[-1])@X[a>t[-1]]
  assert np.array_equal(a[a.searchsorted(q)],q)
  p[m]=aligned(X[a.searchsorted(q)],T)
 return q,T,p
def one_full(n):
 q,T,p=results(n);a=score(n,q,T,p);h,s=f.terrain(n,q,T,p);c=[]
 if n.startswith('hold_07'):
  d=np.r_[0,np.cumsum(norm(np.diff(T[:,:2,3],axis=0)))]
  arc=np.minimum(d,d[-1]-d)
  for k,Y in p.items():
   e=1000*(Y[:,:2,3]-T[:,:2,3])
   rot=Y[:,:3,:3]@T[:,:3,:3].transpose(0,2,1)
   yaw=np.degrees(np.arctan2(rot[:,1,0],rot[:,0,0]))
   for j,(lo,hi)in enumerate([(5,25),(29,35),(37,57)]):
    for side,mask in [('out',d<d[-1]/2),('back',d>=d[-1]/2)]:
     z=mask&(arc>=lo)&(arc<=hi)
     assert sum(z)>10
     v=np.gradient(smooth(T[:,:2,3],31,axis=0),axis=0);v/=np.maximum(norm(v)[:,None],1e-9)
     c.append(dict(run=n,mode=k,side=side,segment=j,count=sum(z),along=rms((e*v).sum(1)[z,None]),cross=rms((e[:,0]*v[:,1]-e[:,1]*v[:,0])[z,None]),horizontal=rms(e[z]),yaw=rms(yaw[z,None])))
 print(n,flush=True)
 return a,h,s,c
def stats(n,m,path):
 d=np.genfromtxt(path/'causal.csv',names=True,delimiter=',')
 ok=d['ok']>0
 assert np.isfinite(d.view(float)).all()
 assert not ((d['eligible']==0)&((d['ds']!=0)|(d['dz']!=0))).any()
 assert not ((d['leg']==0)&(d['ds']!=0)).any()
 return dict(run=n,mode=m,frames=len(d),commits=sum(ok),ds=sum(ok&(d['ds']!=0)),dz=sum(ok&(d['dz']!=0)),fast=sum(ok&(d['fast']!=0)),trend=sum(ok&(d['trend']!=0)),sum_mm=sum(abs(d['ds'][ok]))*1000,peak_mm=max(abs(d['ds'][ok]))*1000)
if __name__=='__main__':
 with ProcessPoolExecutor(3)as pool:rows=list(pool.map(one_full,ns[2:]))
 for k,r in zip(['scores','levels','distances','bend'],zip(*rows)):save(Z/('data/'+k+'.csv'),sum(r,[]))
 a=[stats(n,m,dest(n,m))for n in ns for m in todo(n)]
 for n in ['levee','elbow']:a.append(stats(n,G,Z/'unseen'/G/n))
 save(Z/'data/causal.csv',a)
 for z in read(Z/'data/fault.csv'):
  if z['case']=='clean':continue
  p=dest(z['run'],main+'-fault-'+z['case']+'-audit')
  d=np.genfromtxt(p/'causal.csv',names=True,delimiter=',')
  mask=(d['t']>=int(z['start'])*1e-9)&(d['t']<int(z['end'])*1e-9)
  assert mask.any() and not np.any(d['ds'][mask]) and not np.any(d['dz'][mask])
