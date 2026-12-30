from stats import *
import hashlib,json
segments=[];mark=[];traj=[];growth=read('growth')
for n in names:
 r=next(x for x in read('inputs')if x['run']==n)
 p=Q/'runs'/n
 rows=np.loadtxt(p/'driver.csv',skiprows=1,delimiter=',')
 c=json.load(open(p/'run.json'))
 a=rows[:,8].astype(int)
 body=np.memmap(Q/'body'/n/'kin.bin','float64','r').reshape(-1,35)
 for i in range(len(c['targets'])):
  z=rows[a==i]
  ms=(body[:,0]>=z[0,0])&(body[:,0]<=z[-1,0])
  key=[c['start']if not i else c['targets'][i-1],c['targets'][i]]
  segments.append(dict(run=n,segment=i,start=z[0,0],end=z[-1,0],distance=np.linalg.norm(np.subtract(*key)),sha=hashlib.sha256(json.dumps(key).encode()).hexdigest(),peak_height=max(z[:,3]),tilt=max(z[:,5]),light_support=int(sum((body[ms,-4:]<20).all(1)))))
 for label,idx in [('entry',np.argmax(rows[:,6]>.1)),('crest',np.argmax(rows[:,3])),('exit',-1)]+[('turn',int(idx))for idx in np.where(np.diff(a)==1)[0][:-1]]:
  t,x,y,z,yaw=rows[idx,:5]
  mark.append(dict(run=n,point=label,t=t,x=x,y=y,z=z,yaw=yaw,low_support=sum((body[abs(body[:,0]-t)<=1,-4:]<20).all(1))))
 for k,ms in [('on',['off','on']),('closed',['open','closed'])]:
  edges=sel(read('edges'),run=n,rep=0)if k=='on'else sel(read('ours_edges'),run=n)
  if not edges:continue
  # Retrospective split at earliest query only, not the asynchronous optimizer clock.
  t=min(float(e['query'])for e in edges)
  for m in ms:
   v=np.load(Q/'aligned'/f'{n}_four_{m}_0.npz')
   for z,h in [('before',v['t']<t),('after',v['t']>=t)]:
    if h.any():traj.append(dict(run=n,mode=m,query_s=t,side=z,N=sum(h),ate=np.sqrt((v['error'][h]**2).sum(1).mean())))
save('segments',segments);save('landmarks',mark);save('split',traj)
