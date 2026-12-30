from compute import *
def extra():
 rows=[];v=[]
 for n in list(hold)+new:
  d=root(n);r={'run':n}
  for f,k in zip(['cloud.bin','imu.bin','reference.npz'],['cloud','imu','ref']):
   r[k]=digest(d/f)
   assert r[k]==(one(Z/'data/inputs.csv',n)[k] if n in hold else one(home/'week21r/data/inputs.csv',n)[f])
  v.append(r)
  paths={m:mapped(m,n)for m in ('fast','point','A')}if n in hold else {'fast':traj(n,'fast')}
  j=home/'week21r/innovation/joint'/n/'poses.npz'
  if j.exists():
   z=np.load(j);paths['open']=(z['t'],z['X'])
  for a in assess(n,'extended',paths):
   a.update(layout=n[:7]if n in hold else n[:-1],pose_sha=hashlib.sha256(b''.join(x.tobytes() for x in paths[a['mode']])).hexdigest())
   rows.append(a)
 save(D/'extended.csv',rows);save(D/'extended_inputs.csv',v)
def versions():
 rows=[]
 for f in ['sources','aux_sha']:
  for a in read(Z/f'data/{f}.csv'):
   p=Path(a['path']);h=digest(p) if p.is_file() else 'missing'
   rows.append(dict(file=p.relative_to(Path.home()),expected=a['sha'],observed=h,match=int(h==a['sha'])))
 save(D/'versions.csv',rows)
 for a in rows:
  if not a['match']:print(a['file'])
def clocks():
 trials=read(W/'data/trials.csv');matched=read(W/'data/matched.csv');checks=[]
 for n in ['rgbd0','mosaic0','bump','hall']:
  p=home/'week21p'
  src={'rgbd0':p/'geo','mosaic0':p/'mosaic'}.get(n,W/'stream'/n)
  q=np.loadtxt(src/'assoc.txt',usecols=[0])/1000
  assert len(q)==int(one(W/'data/bags.csv',n)['pairs']) and np.all(np.diff(q)>0)
  gt=np.load((p if n in ['rgbd0','mosaic0']else W)/'inputs'/(n+'_l1')/'reference.npz')['truth']
  assert at(gt[:,0]*1e-9,mat(gt[:,1:8]),q,.07)[1].all()
  z=np.load(W/'release'/n/'poses.npz');masks={k:at(z['t'],z[f],q)[1]for k,f in [('open','X'),('closed','final')]}
  for a in subset(trials,run=n):
   m=a['mode'];d=home/'week21q/benchmark'/m if n=='mosaic0' else W/'benchmark'/n/m[-2:]
   assert int((d/'exit').read_text())==int(a['exit'])
   if int(a['exit']):continue
   x=np.loadtxt(next(d.glob('CameraTrajectory*')))
   masks[m]=at(x[:,0]/1000,mat(x[:,1:]),q)[1]
   assert abs(masks[m].mean()-float(a['coverage']))<1e-9
  for g in ('main','overlap','ours'):
   rows=subset(matched,run=n,group=g)
   if not rows:continue
   t=q[np.logical_and.reduce([masks[a['mode']]for a in rows])]
   assert all(len(t)==int(a['N']) and t[0]==float(a['start']) and t[-1]==float(a['end'])for a in rows)
   checks.append(dict(run=n,group=g,frames=len(q),shared=len(t),start=t[0],end=t[-1],coverage=len(t)/len(q)))
 save(D/'clocks.csv',checks)
 for f in ['system','matched','trials']:save(D/(f+'.csv'),read(W/'data'/(f+'.csv')))
if __name__=='__main__':versions();clocks();extra()
