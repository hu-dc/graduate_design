from common import *
rows=[]
for n in ['F01','F07']:
 d=joint(n);z=np.load(d/'poses.npz');edges=be.confirm(z['k'],read(d/'steps.csv'),0)
 p={'open':(z['t'],z['X']),'closed':be.solve(z,edges)}
 a=pick(read(D/'scores.csv'),run=n,mode='open')
 q,_=scans(n);q=q[(q>=float(a['start']))&(q<=float(a['end']))]
 g,h=at(*ref(n),q,.07);q=q[h];g=g[h];assert len(q)==int(a['N'])
 v={}
 for m,(t,x) in p.items():
  y,mask=at(t,x,q);assert mask.all()
  u=g[0]@np.linalg.inv(y[0])@y
  v[m]=np.linalg.norm((u-g)[:,:3,3],axis=1)*1000
  assert abs(float(pick(read(D/'scores.csv'),run=n,mode=m)['ate'])-np.mean(v[m]**2)**.5)<1e-5
 rows.extend(dict(run=n,seconds=t-q[0],open=v['open'][i],closed=v['closed'][i])for i,t in enumerate(q))
save(D/'timeline.csv',rows)
