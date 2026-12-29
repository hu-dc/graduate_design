from estimate import *
def rms(a):return np.mean(np.sum(a*a,axis=-1))**.5
def score(n,q,T,paths):
 mask=np.zeros(len(q),bool)
 for a,b in f.template(n).get('weak',[]):mask|=(T[:,0,3]>=a)&(T[:,0,3]<=b)
 pair=f.pick(n);rows=[]
 if pair is not None:
  i,j=[np.abs(q[:,None]-pair[k]).argmin(axis=0)for k in ('ti','tj')]
  good=(abs(q[i]-pair['ti'])<=100)&(abs(q[j]-pair['tj'])<=100)
  i=i[good];j=j[good]

 for m,Y in paths.items():
  e=(Y-T)[:,:3,3]*1000
  assert np.isfinite(e).all()
  rows.append(dict(run=n,layout=f.group(n),mode=m,z=rms(e[:,2:]),xy=rms(e[:,:2]),ate=rms(e),weak=rms(e[mask,:2]) if mask.any()else None,pairs=len(i) if pair is not None else 0,loop=rms(e[i,2:]-e[j,2:]) if pair is not None and len(i)else None))
 return rows
def get(n):
 w=np.load(K/'data'/(n+'.npz'));t=w['t']
 if n in ns[:2]:
  p=J/'outputs'/jm/n;q=t;T=f.gt(n,t,f.frames(p,n)[0].extrinsic);paths={}
 else:
  raw=np.load(D/'formal'/n/'paths.npz');q=raw['t'];T=raw['truth'];paths={k:raw[k] for k in ['A','B','C','E']}
  for k in ['A','B']:
   ts,x,y,_=sample(n,O/k/n,O/(k+'new6')/n)
   ix=ts.searchsorted(q).clip(0,len(ts)-1)
   if not np.array_equal(ts[ix],q):
    assert np.mean(ts[ix]==q)>.985
    u,a=f.scans(O/k/n,f.frames(O/k/n,n)[0].extrinsic);b=a.copy();b[u.searchsorted(ts)]=y
    end=u.searchsorted(ts[-1]);b[end:]=y[-1]@np.linalg.inv(x[-1])@a[end:]
    y=b;ix=u.searchsorted(q);assert np.array_equal(u[ix],q)
   paths[k+'loop']=align(y[ix],T)
 ix=t.searchsorted(q);assert np.array_equal(t[ix],q)
 for k in w.files[1:]:paths[k]=align(w[k][ix],T)
 return q,T,paths
def one(n):
 q,T,p=get(n);a=score(n,q,T,p);h=[];s=[];c=[]
 if n in ns[:2]:assert all(x['pairs']==97 for x in a)
 else:h,s=f.terrain(n,q,T,p)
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
if __name__=='__main__':
 with ProcessPoolExecutor(4) as pool:allrows=list(pool.map(one,ns))
 for name,r in zip(['scores','height','spans','bend'],zip(*allrows)):save(K/('data/'+name+'.csv'),sum(r,[]))
