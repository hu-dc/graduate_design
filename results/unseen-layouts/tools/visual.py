from common import *
def geo():
 status=[];results=[];index=[]
 for n in scenes:
  src=stream(n);d=inputs(n);meta=json.loads((src/'audit.json').read_text())
  cam=np.linalg.inv(np.array(meta['extrinsic']))@bodyE
  q=np.loadtxt(src/'assoc.txt',usecols=[0])/1000
  gt=np.load(d/'reference.npz')['truth'];g,v=at(gt[:,0]*1e-9,mat(gt[:,1:8])@base,q,.07)
  assert np.all(np.diff(q)>0) and len(q)==meta['pairs']
  z=np.load(Q/'release'/n/'poses.npz')
  paths={'open':at(z['t'],z['X'],q),'closed':at(z['t'],z['final'],q)}
  index.append(dict(run=n,pairs=len(q),depth_valid=meta['valid'],gap_ms=meta['gap_ms'],imu=meta['imu'],leg=meta['leg'],truth=v.mean(),edges=len((Q/'release'/n/'edges.csv').read_text().splitlines())-1))
  for j,i in product(range(3),range(2)):
   b=trial(n,j,i);log=(b/'log').read_text(errors='replace');code=int((b/'exit').read_text())
   cnt=[r.split()[-2:]for r in log.splitlines()if r.startswith('OdomUpdate ')]
   calls,ok=map(int,cnt[-1]) if cnt else (-1,-1)
   m=f'geo{j}{i}';cov=0;size=0
   if not code:
    x=np.loadtxt(next(b.glob('CameraTrajectory*')));size=len(x)
    y,h=at(x[:,0]/1000,mat(x[:,1:])@cam,q)
    cov=(v&h).mean()
    if (not i and calls==0)or(i and ok>0):paths[m]=(y,h)
   status.append(dict(run=n,mode=m,leg=i,pair=j+1,exit=code,initializations=log.count('Stereo Initialization Start'),defaults=log.count('Wrong path to settings'),saving=int('Saving camera trajectory' in log),calls=calls if cnt else '',updates=ok if cnt else '',stop_no_output=int(not list(b.glob('CameraTrajectory*'))),frames=size,coverage=cov,empty=log.count('Downsampled point cloud is empty'),lost=log.count('Fail to track local map'),valid=int(cov>=.95 and m in paths)))
  for label in ['main','overlap','ours']:
   keep=['open','closed']+[r['mode']for r in status if r['run']==n and r['mode'] in paths and (label=='overlap' or(label=='main' and r['valid']))]
   if len(keep)==2 and label!='ours':continue
   h=v&np.logical_and.reduce([paths[m][1]for m in keep])
   if label=='main' and h.mean()<.95:continue
   for m in keep:
    a=metrics(n,m,q[h],g[h],paths[m][0][h]);a.update(group=label,coverage=h.mean());results.append(a)
   print(n,label,round(h.mean(),3),[(r['mode'],round(r['ate'],1))for r in results[-len(keep):]])
 save(D/'trials.csv',status);save(D/'matched.csv',results);save(D/'bags.csv',index)
if __name__=='__main__': scenes=sys.argv[1:] or scenes; geo()
