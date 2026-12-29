from measure_h import *
from trackgraph import sample
def online(n,m):
 p=dest(n,m)
 a=np.genfromtxt(p/'online.csv',names=True,delimiter=',')
 ok=a['status']>0;used=ok&(a['step']!=0)
 assert not np.any(used&(a['eligible']==0))
 assert all(a['age'][used]>=15)
 assert max(abs(a['step']))<=.003001
 return dict(run=n,mode=m,commits=sum(ok),velocity=sum(ok&(a['blend']>0)),match=sum(a['age']>0),anchor=sum(used),peak=max(abs(a['step'][ok]))*1000,weak=sum(ok&(a['weak']<1)),eligible=sum(a['eligible']>0))
if __name__=='__main__':
 rows=[];h=[];s=[];a=[]
 for n in ns:
  a.extend(online(n,m)for m in todo(n))
  if n in ns[:2]:continue
  q,T,paths=load(n)
  if n.startswith('hold_04'):s.extend(f.terrain(n,q,T,paths)[1])
  tr={}
  for k in ['raw','gate','adapt','yaw']:
   t,x,y,_=sample(n,dest(n,G),Z/'graph'/n/k)
   ok=np.isin(q,t);ix=t.searchsorted(q[ok])
   if not tr:
    mask=ok;tr['pre']=T[ok][0]@np.linalg.inv(x[ix[0]])@x[ix]
   assert np.array_equal(ok,mask)
   tr[k]=T[ok][0]@np.linalg.inv(y[ix[0]])@y[ix]
  rows+=score(n,q[mask],T[mask],tr)
  hh,ss=f.terrain(n,q[mask],T[mask],tr)
  assert all(min(r['samples1'],r['samples2'])>0 for r in hh if r['required'])
  h+=hh
  if n.startswith('hold_04'):s+=ss
  print(n,mask.mean(),flush=True)
 for k,r in [('graph_metrics',rows),('graph_height',h),('spans',s),('online',a)]:save(Z/('data/'+k+'.csv'),r)
