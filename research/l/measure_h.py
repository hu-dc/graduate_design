from go import *
import metrics_f as f
from validator import matrix
from scipy.sparse import coo_matrix,diags
from scipy.sparse.linalg import spsolve
import collections
def rms(a):return np.mean(np.sum(a*a,axis=-1))**.5
def load(n):
 y=f.previous(n) if n.startswith('gentle') else np.load(D/'formal'/n/'paths.npz')
 q,T=y['t'],y['truth']
 paths={k:y[k] for k in ['B','C','D','E','Cout','hybrid','cisplitwalkhighplane'] if k in y}
 paths={dict(Cout='C',hybrid='D',cisplitwalkhighplane='E').get(k,k):v for k,v in paths.items()}
 for m in todo(n):
  p=dest(n,m);t,x=f.scans(p,f.frames(p,n)[0].extrinsic);ix=t.searchsorted(q)
  assert np.array_equal(t[ix],q),n
  paths[m]=T[0]@np.linalg.inv(x[ix[0]])@x[ix]
 return q,T,paths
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
def work(n):
 q,T,paths=load(n);s=score(n,q,T,paths);h=[];l=[];j=[]
 if n in ns[:2]:
  z=[r for r in read(D/'legacy_exact.csv') if r['run']==n and r['mode']=='B']
  for a in s:
   m=a['mode'];a['pairs']=97
   if m in ['B','C','D','E']:
    m={'C':'Cout','D':'hybrid','E':'cisplitwalkhighplane'}.get(m,m)
    a['loop']=1000*float(next(b['rmse']for b in read(D/'exact97.csv')if b['run']==n and b['mode']==m))
   else:
    p=dest(n,m);ex=f.frames(p,n)[0].extrinsic;t,x=f.scans(p,ex)
    y=f.gt(n,t[:1],ex)[0]@np.linalg.inv(x[0])@x
    i,j=[t.searchsorted([int(r[k]) for r in z])for k in ['ti','tj']]
    assert len(i)==97 and all(t[u]==int(r['ti'])and t[v]==int(r['tj'])for u,v,r in zip(i,j,z))
    a['loop']=1000*rms((y[i,2,3]-y[j,2,3]-np.array([float(r['truth'])for r in z]))[:,None])
  j=[]
 if n in ns[2:]:
  h=f.terrain(n,q,T,paths)[0]
 return s,h
def todo(n):return [m for m in [G,dual]+abl if (dest(n,m)/'done.json').exists()]
def one(n):
 s,h=work(n);audit=[]
 for m in todo(n):
  p=dest(n,m);a=f.cvalid(n,p)
  v=np.genfromtxt(p/'spatial.csv',names=True,delimiter=',')
  ok=v['accepted']>0;sp=ok&(v['contribution']!=0)
  a.update(mode=m,space=sum(sp),peak_mm=1000*max(abs(v['contribution'][ok]),default=0),plane=sum(ok&(v['ground']>0)),mix_mean=np.mean(v['mix'][ok]))
  audit.append(a)
 return s,h,audit
if __name__=='__main__':
 out=[[],[],[]]
 for n in ns:
  if not todo(n):continue
  for a,b in zip(out,one(n)):a.extend(b)
  print(n,len(out[-1]),flush=True)
 for name,rows in zip(['front','height','numeric'],out):save(Z/('data/'+name+'.csv'),rows)
