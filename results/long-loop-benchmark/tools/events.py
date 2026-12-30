from check import *
from collections import defaultdict
from scipy.spatial import cKDTree
def snapshots(n,rep):
 d=Q/'out'/f'{n}_on_{rep}'
 seen={};rad=set();actual=set();mins={};seq=0
 def flush():
  if not poses:return
  pos=np.array(list(poses.values()))
  pairs=cKDTree(pos).query_pairs(10)
  for i,j in pairs:
   if j-i>=50 and np.linalg.norm(pos[i]-pos[j])<10:rad.add((i,j))
 for row in open(d/'snapshots.txt'):
  a=row.split();s,i=map(int,a[:2])
  if s!=seq:
   if seq:flush()
   seq=s;poses={}
  if i==-1:
   l,r=map(int,a[2:]);k=l,r;actual.add(k)
   if k not in seen:seen[k]=(s,np.linalg.norm(poses[l]-poses[r]))
  else:
   assert i==len(poses);poses[i]=np.array(a[2:],float).reshape(3,4)[:,3]
   for j in range(i-49):
    k=j,i;mins[k]=min(mins.get(k,np.inf),np.linalg.norm(poses[i]-poses[j]))
 flush()
 assert rad==actual
 return seq,seen,mins
def one(n):
 scene=n[:-1];t=scans(n);g,h=at(*ref(n),t,.07);s=road(n,t)
 d=Q/'release'/n;z=np.load(d/'poses.npz')
 ours=read(d/'edges.csv');queries=read(d/'queries.csv')
 key=z['k'];ot=np.array([(float(r['history_s']),float(r['query_s']))for r in ours]).reshape(-1,2)
 sub=[r for r in subs if r['run']==n and r['mode']=='on' and r['rep']=='0']
 begin,end,origin=[np.array([float(r[k])for r in sub])for k in ['start','end','origin']]
 k=len(sub);pts,_=at(*ref(n),origin,.07)
 seq,seen,mins=snapshots(n,0)
 cand={(int(r['i']),int(r['j'])):r for r in candidates if r['run']==n and r['rep']=='0'}
 hit={(int(r['i']),int(r['j'])):r for r in edges if r['run']==n and r['rep']=='0'}
 assert set(seen)==set(cand)
 for pair,(j,m) in seen.items():cand[pair].update(sequence=j,initial_m=m)
 for r in sub:
  growth.append(dict(run=n,id=r['id'],elapsed=float(r['end'])-t[0],progress=np.interp(float(r['end']),t,s)))
 def pairs(a,b):
  return [(i,j)for i in np.flatnonzero((begin<=a+1.1)&(end>=a-1.1))for j in np.flatnonzero((begin<=b+1.1)&(end>=b-1.1))if j>i]
 events=[e for e in read(D/'events_plan.csv')if e['scene']==scene]
 used=set();other=set();eligible=0
 for e in events:
  l,r=map(float,[e['history_m'],e['query_m']]);ii=np.where(h&(abs(s-l)<=6))[0];jj=np.where(h&(abs(s-r)<=6))[0]
  dist=np.linalg.norm(g[ii,None,:3,3]-g[jj,:3,3][None],axis=-1);dot=g[ii,:3,0]@g[jj,:3,0].T
  sign=1 if e['direction']=='same'else -1
  valid=(dist<=1)&(dot*sign>.8)&(t[jj][None,:]-t[ii,None]>=30)
  a,b=linear_sum_assignment(np.where(valid,dist,1e5));a,b=a[valid[a,b]],b[valid[a,b]]
  tp=np.c_[t[ii[a]],t[jj[b]]];assert len(tp)
  allpairs=set(p for x,y in tp for p in pairs(x,y));gap={p for p in allpairs if p[1]-p[0]>=50}
  eligible+=bool(gap)
  entered=gap & seen.keys();ok=entered & hit.keys()
  safe={p for p in ok if hit[p]['valid']=='1'and hit[p]['large']=='0'}
  matches=sorted(ok-used,key=lambda p:(p not in safe,float(hit[p]['residual_m']),p))
  if matches:used.add(matches[0])
  def frame(arr):
   return {i for i,xy in enumerate(arr)if np.min(np.max(abs(tp-xy),axis=1))<=1.1}
  oq=frame([(key[int(u['i'])],key[int(u['j'])])for u in queries])
  oh=frame(ot)-other
  if oh:other.add(min(oh))
  reason='entered' if matches else 'id' if not gap else 'no_snapshot' if not gap&mins.keys() else 'radius' if not entered else 'validation' if not ok else 'shared'
  ev.append(dict(run=n,direction=e['direction'],history_m=l,query_m=r,frames=len(tp),before=sum(end<t[jj].min()),pairs=len(allpairs),max_gap=max([j-i for i,j in allpairs],default=-1),eligible=int(bool(gap)),min_est_m=min((mins[p]for p in gap if p in mins),default=''),returned=len(entered),accepted=len(ok),matched=int(bool(matches)),safe=int(bool(matches)and matches[0]in safe),pair=str(matches[0])if matches else '',reason=reason,ours_queries=len(oq),ours_hit=int(bool(oh))))
  for i,j in sorted(allpairs):details.append(dict(run=n,query=r,i=i,j=j,gap=j-i,min_m=mins.get((i,j),''),returned=int((i,j)in entered),entered=int((i,j)in ok)))
  mid=np.argmin(abs(s[ii[a]]-l)+abs(s[jj[b]]-r));x,y=tp[mid]
  for m in ['off','on','open','closed']:
   v=np.load(Q/'aligned'/f'{n}_four_{m}_0.npz');ix=v['t'].searchsorted([x,y])
   if max(ix)>=len(v['t']):continue
   err=v['error'][ix];revisit.append(dict(run=n,query=r,mode=m,history_s=x,query_s=y,residual_mm=np.linalg.norm(err[0]-err[1])))
 # Classify overlap by the closest pair of scans of each pair of submaps.
 def closest(i,j):
  x=np.where(h&(t>=begin[i]-.05)&(t<=end[i]+.05))[0];y=np.where(h&(t>=begin[j]-.05)&(t<=end[j]+.05))[0]
  if not len(x) or not len(y):return np.inf
  return cKDTree(g[x,:3,3]).query(g[y,:3,3])[0].min()
 for pair,u in hit.items():u.update(closest_m=closest(*pair))
 for rep in (1,2):
  more=[r for r in candidates if r['run']==n and r['rep']==str(rep)]
  if not more:continue
  _,ss,_=snapshots(n,rep);assert len(ss)==len(more)
  for c in more:
   a,b=ss[int(c['i']),int(c['j'])];c.update(sequence=a,initial_m=b)
  for u in edges:
   if u['run']==n and u['rep']==str(rep):u.update(closest_m=closest(int(u['i']),int(u['j'])))
 if scene in ['parking','logistics']:
  xy=pts[:,:3,3];v=np.interp(origin,t,s)
  for i in range(k):
   for j in range(i+1,k):
    if 7<=np.linalg.norm(xy[j]-xy[i])<=10 and abs(v[j]-v[i])>=330 and closest(i,j)>2:
     neg.append(dict(run=n,i=i,j=j,gap=j-i,eligible=int(j-i>=50),distance=np.linalg.norm(xy[j]-xy[i]),candidate=int((i,j)in seen),entered=int((i,j)in hit),large=hit.get((i,j),{}).get('large','')))
 first=min(r['before'] for r in ev if r['run']==n)
 f=getcsv(Q/'native'/f'{n}_off_0/frontend_frames.csv')
 graphrows.append(dict(run=n,nodes=k,first=first,keyframes=int(f[:,3].sum()),estimated_m=np.linalg.norm(np.diff(f[:,4:7],axis=0),axis=1).sum(),events=len(events),eligible=eligible,structure=int(k>=60 and eligible>=2),searches=seq,candidates=len(cand),passed=sum(int(r['valid'])for r in cand.values()),edges=len(hit),large=sum(int(u['large'])for u in hit.values()),true_edges=sum(u['valid']=='1'and u['large']=='0'and u['closest_m']<=1 for u in hit.values()),queries=len(queries),icp=sum(int(r['icp'])for r in queries),ours=len(ours)))
 if not len(ot):return
 pp,vv=at(*ref(n),ot.ravel(),.07)
 for (x,y),p,valid in zip(ot,pp.reshape(-1,2,4,4),vv.reshape(-1,2)):
  our_edges.append(dict(run=n,history=x,query=y,valid=int(valid.all()),distance=np.linalg.norm(p[0,:3,3]-p[1,:3,3]),dot=p[0,:3,0]@p[1,:3,0]))
if __name__=='__main__':
 subs=read(D/'submaps.csv');candidates=read(D/'candidates.csv');edges=read(D/'edges.csv')
 ev=[];growth=[];details=[];graphrows=[];neg=[];revisit=[];our_edges=[]
 for n in sys.argv[1:] or paths:one(n)
 for k,rows in [('eligibility',ev),('growth',growth),('event_pairs',details),('graph',graphrows),('negatives',neg),('revisit',revisit),('ours_edges',our_edges),('submaps_a',[r for r in subs if r['run'][:-1]in ['industrial','parking']]),('edges',edges),('candidates',candidates)]:
  if rows:save(D/(k+'.csv'),rows)
