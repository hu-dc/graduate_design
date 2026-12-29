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
 for m in [G]+(variants if n in six else []):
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
def edges(n,base):
 fs=f.frames(O/base/n,n); found={}
 for kind,folder in [('raw',base+'new6'),('pcm',base+'-check-full')]:
  p=O/folder/n
  keep={(int(r['i']),int(r['j']))for r in read(p/'updates.csv')if r['kind']=='L' and r['status']=='committed'}
  a=[]
  for e in f.common.edges(p/'candidates.jsonl'):
   i,j=e['history_index'],e['query_index']
   if not e['accepted'] or (i,j) not in keep:continue
   z=matrix(e)[:3,3];v=(fs[i].lidar[:3,:3]@z+fs[i].lidar[:3,3]-fs[j].lidar[:3,3])
   a.append((i,j,fs[i].ns,fs[j].ns,z,np.linalg.norm(v[:2])<=.25 and abs(v[2])<=.35))
  assert len(a)==len(keep)
  found[kind]=a;found[kind+'gate']=[u for u in a if u[-1]]
 return found
def solve(q,Y,obs,robust):
 if not obs:return Y
 t=np.unique([q[0],q[-1]]+[v for r in obs for v in r[2:4]])
 ii,jj=[np.array([r[k] for r in obs]) for k in [2,3]]
 ix,jx=[np.searchsorted(q,u).clip(0,len(q)-1)for u in [ii,jj]]
 # Only constraints whose endpoints exist in the common time range.
 ok=(q[ix]==ii)&(q[jx]==jj)
 if not ok.any():return Y
 b=(Y[ix,:3,3]+np.einsum('nij,nj->ni',Y[ix,:3,:3],np.stack([r[4]for r in obs]))-Y[jx,:3,3])[ok]
 t=t[(t>=q[0])&(t<=q[-1])]
 u,v=t.searchsorted(ii[ok]),t.searchsorted(jj[ok])
 N=len(t);k=len(u);a=np.arange(N-1)
 L=coo_matrix((np.tile([-1.,1.],N-1+k),(np.repeat(np.arange(N-1+k),2),np.c_[np.r_[a,u],np.r_[a+1,v]].ravel())),shape=(N-1+k,N)).tocsc()[:,1:]
 w=np.ones(k)
 for _ in range(4 if robust else 1):
  M=L.T@diags(np.r_[10/(np.diff(t)*1e-9),w])
  d=spsolve((M@L).tocsc(),M@np.vstack([np.zeros((N-1,3)),b]))
  w=1/(1+np.sum((L[-k:]@d-b)**2,axis=1)/.01)
 X=Y.copy()
 for h in range(3):X[:,h,3]+=np.interp(q,t,np.r_[0,d[:,h]])
 return X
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
  for key,base in [('B','B'),('E',f.EM)]:
   for label,es in edges(n,base).items():
    nm=key+('_new' if label.startswith('raw')else '_check')
    take={(a,b)for a,b,*_ in es}
    ed=[x for x in eds[n,nm]if (int(x['i']),int(x['j'])) in take]
    assert len(ed)==len(es),(n,key,label,len(ed),len(es))
    rev=[x for x in evs[n,nm]if x['direction']=='reverse']
    hits=sum(any(int(e['start'])<=int(x['stamp'])<=int(e['end'])and x['category']=='positive'and x['big']=='0'and x['dir']=='reverse' for x in ed)for e in rev)
    l.append(dict(run=n,base=key,gate=label,total=len(es),big=sum(int(x['big'])for x in ed),negative=sum(x['category']=='negative' for x in ed),events=len(rev),hits=hits))
    if key=='B':
     for m in ['B',G]:
      for robust in [0,1]:
       a=score(n,q,T,{m:solve(q,paths[m],es,robust)})[0]
       j.append(dict(a,gate=label,robust=robust,used=sum(int(e[2] in q and e[3] in q)for e in es)))
 return s,h,l,j
eds,evs=collections.defaultdict(list),collections.defaultdict(list)
for store,name in [(eds,'edges'),(evs,'events')]:
 for x in read(D/('formal_'+name+'.csv')):store[x['run'],x['mode']].append(x)
if __name__=='__main__':
 out=[[],[],[],[]];numeric=[]
 for n in ns:
  for a,b in zip(out,work(n)):a.extend(b)
  for m in [G]+(variants if n in six else []):numeric.append(dict(f.cvalid(n,dest(n,m)),mode=m))
  print(n,out[0][-1],flush=True)
 for name,rows in zip(['front','height','loops','joint','numeric'],out+[numeric]):
  save(Z/('data/'+name+'.csv'),rows)
