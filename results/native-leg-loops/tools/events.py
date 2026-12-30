from score import *
from scipy.optimize import linear_sum_assignment
from stats import sel,one
hist=read(H/'week24/data/counts.csv');tr=read(H/'week24/data/trace.csv');neg=read(H/'week21f/data/formal_negative.csv')
runs=read(D/'runs.csv');subs=read(D/'submaps.csv');events=[];pairs=[];negative=[];miss=[]
for n in paths:
 a=one(runs,run=n,mode='on',rep=0);assert int(a['nodes'])<=20 and int(a['edges'])==0
 s=sel(subs,run=n,mode='on',rep=0)
 if n.startswith(('hold_13','hold_14')):
  x=one(neg,run=n,designed=1)
  v=sel(tr,run=n,phase=0,family='natural',negative=1)
  for r in v:
   miss.append(dict(run=n,history=r['hist'],query=r['query'],distance=r['distance'],ours=r['accepted'],author=0))
  negative.append(dict(run=n,start_ns=x['start'],end_ns=x['end'],historical_queries=x['queries'],natural_pairs=len(v),eligible=0,author_fp=0,ours_fp=sum(int(r['accepted'])for r in v)))
  continue
 direction='reverse';z=np.load(paths[n][2]);k=z['k'];labels=[]
 if n.startswith('hold'):
  x=one(read(H/'week24/data/ring_events.csv'),run=n,phase=0)
  events.append(dict(run=n,direction='same',labels=1,eligible=0,author=0,ours=x['event_hits'],mapped=0,old_queries=x['historical_positive']));continue
 if n.startswith('F'):
  labels=[[float(v[key])*1e-9 for key in ('hist_ns','query_ns')]for v in read(H/'week21/data'/(n+'_positive.csv'))]
 elif n.startswith(('wall','bay','pier')):
  labels=[[float(v[key]) for key in ('hist','query')]for v in read(H/'week21p/innovation'/n/'labels.csv')]
 else:
  g,h=at(*ref(n),k,.07);head=(g@np.linalg.inv(base))[:,:2,0]
  for j,t in enumerate(k):
   ix=np.where((t-k>=29.999999)&(head@head[j]<-.8)&h)[0]
   if len(ix)and h[j]:
    ds=np.linalg.norm(g[ix,:3,3]-g[j,:3,3],axis=1)
    if min(ds)<=1:labels.append([k[ix[ds.argmin()]],t])
 if n.startswith(('dock','vault','flume')):
  old=one(read(H/'week26/data/counts.csv'),run=n,mode='closed')
  pred=[[float(v[key])for key in ['history','query']]for v in sel(read(H/'week26/data/edges.csv'),run=n,mode='closed')]
 else:
  old=one(hist,run=n,phase=0,family='primary')
  pred=[[float(v[key])for key in ['hist','query']]for v in sel(tr,run=n,phase=0,family='primary',accepted=1)]
 hit=set()
 if labels and pred:
  c=np.max(abs(np.array(pred)[:,None]-np.array(labels)),axis=2)
  i,j=linear_sum_assignment(np.where(c<=1.100001,c,1e5));hit=set(j[c[i,j]<=1.100001])
 assert len(hit)==int(old['hits']),n
 mapped=0
 if labels:
  starts=np.array([float(x['start'])for x in s]);ends=np.array([float(x['end'])for x in s])
  for j,(l,r) in enumerate(labels):
   ix=np.searchsorted(starts,[l+.051,r+.051])-1;valid=min(ix)>=0 and all(ends[ix]+.051>=[l,r]);mapped+=int(valid)
   row=dict(run=n,history=l,query=r,mapped=int(valid),gap=int(ix[1]-ix[0])if valid else '',ours=int(j in hit),author=0)
   for m in ['off','on','open','closed']:
    f=Q/'aligned'/f'{n}_{m}.npz'
    if j==0:
     if m=='off':buf={}
     with np.load(f)as data:buf[m]=data['t'],data['error']
    t,e=buf[m];ii=np.array([abs(t-x).argmin()for x in (l,r)])
    row[m]=np.linalg.norm(e[ii[1]]-e[ii[0]])if np.max(abs(t[ii]-[l,r]))<=.051 else ''
   pairs.append(row)
 events.append(dict(run=n,direction=direction if labels else 'oneway',labels=len(labels),eligible=0,author=0,ours=len(hit),mapped=mapped,old_queries=''))
for k,a in [('recall',events),('negatives',negative),('negative_pairs',miss),('revisit',pairs)]:save(D/(k+'.csv'),a)
print(len(pairs),sum(int(r['ours'])for r in events),len(miss))
