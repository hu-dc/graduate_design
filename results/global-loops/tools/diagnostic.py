from common import *
one=[];p=H0/'week20/data';q=read(p/'query_funnel.csv')
for r in read(p/'loop_funnel.csv'):
 n=r['run'];m=r['mode']
 if 'b06' not in n:continue
 a=subset(q,run=n,mode=m);assert len(a)==int(r['kf']) and not sum(int(v['gt_positive']) for v in a) and int(r['committed'])==0
 one.append(dict(run=n,mode=m,queries=len(a),registered=r['registered'],positive=0,committed=0))
assert len(one)==8;save(D/'oneway.csv',one)
events=[];audit=[]
for n in ring:
 a=pick(read(F/'data/formal_events.csv'),run=n,mode='B_old')
 assert a['direction']=='same'
 z=np.load(joint(n)/'poses.npz');k=z['k'];x=z['x'];h=(x@np.linalg.inv(base))[:,:2,0]
 s=be.dead(F/'data/features'/n/'legs.csv',k,x)[:,:2]
 for phase in [0,1]:
  js=np.arange(phase,len(k),2);dt=k[js,None]-k;age=dt>=29.999999;rev=age&(h[js]@h.T<-.8);near=np.linalg.norm(s[js,None]-s,axis=2)<=1.1
  event=(k[js]>=int(a['start'])*1e-9)&(k[js]<=int(a['end'])*1e-9)
  assert not (rev&near).any()
  events.append(dict(run=n,phase=phase,direction=a['direction'],start_ns=a['start'],end_ns=a['end'],historical_positive=a['positive_queries'],budget=len(js),time_valid=age.any(1).sum(),reverse=rev.any(1).sum(),near_reverse=(near&rev).any(1).sum(),event_queries=event.sum(),event_near=(age&near)[event].any(1).sum(),event_hits=0))
 d=prevQ/'benchmark/kiss'/n;y=np.load(d/'poses.npz');t=y['t'];v=y['local'];ix=[0];last=np.eye(4)
 for i,u in enumerate(v):
  if np.linalg.norm(u[:3,3]-last[:3,3])>3:ix.append(i);last=u
 g,ok=at(*ref(n),t[ix],.07)
 for line in (d/'graph.g2o').read_text().splitlines():
  b=line.split()
  if b[0]!='EDGE_SE3:QUAT':continue
  i,j=map(int,b[1:3])
  if j==i+1:continue
  assert ok[i] and ok[j]
  obs=mat(np.array([b[3:10]],float))[0];truth=np.linalg.inv(g[i])@g[j]
  err=np.linalg.inv(truth)@obs;ang=np.degrees(Rot.from_matrix(err[:3,:3]).magnitude());ds=np.linalg.norm(err[:3,3])
  r=pick(read(prevQ/'data/native_edges.csv'),run=n,i=i,j=j)
  assert abs(float(r['meters'])-ds)<1e-6 and abs(float(r['degrees'])-ang)<1e-6
  audit.append(dict(run=n,i=i,j=j,gap=t[ix[i]]-t[ix[j]],meters=ds,degrees=ang,bad=int(ds>.5 or ang>10)))
assert len(audit)==37
save(D/'ring_events.csv',events);save(D/'kiss_edges.csv',audit)
for f,k in [('neg','stress'),('loops','historical')]:
 a=read(R0/'data'/(f+'.csv'))
 save(D/(k+'.csv'),a)
