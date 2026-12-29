import replay as r
from base import *
Z=R/'week21j'
ns=['gentle_1','gentle_2']+sorted(p.name for p in (D/'formal').glob('hold*') if (p/'paths.npz').exists())
six=ns[:2]+[next(n for n in ns if n.startswith('hold_'+k+'_21530'))for k in ['01','04','11','13']]
main='ciFsplitwalkhighplanefasteveryspectguard'
G=main+'-audit'
dual=main+'dual-audit'
subsetJ=ns[:2]+[next(n for n in ns if n.startswith('hold_'+k+'_21530'))for k in ['04','05','06','07']]
abl=[main+'novel',main+'nohist',main.replace('spectguard','plain'),main.replace('guard','only')]
variants=[dual]+abl
def dest(n,m):return Z/'outputs'/m/n
r.front=dest
def feed(n):
 import metrics_f as f
 paths=[R/'week21d/outputs/B'/n,prevE/'outputs/cisplitwalkhighplane'/n]if n in ns[:2]else [O/'B'/n,O/f.EM/n]
 a=[]
 for p in paths:
  t,x=f.scans(p,f.frames(p,n)[0].extrinsic)
  if not a:q=t
  assert np.array_equal(q,t)
  up=f.up(p);axis=np.cross([0.,1.,0.],up);axis/=np.linalg.norm(axis)
  a.append((x[:,:3,3]-x[0,:3,3])@np.stack([axis,np.cross(up,axis),up],axis=1))
 np.c_[q[1:]*1e-9,a[0][1:,:2],(a[1]-a[0])[1:,2],a[0][1:,2],np.zeros(len(q)-1)].tofile(Z/'data'/(n+'.bin'))
def run(pair):
 n,m=pair
 if m==dual:feed(n)
 r.replay(pair,dict(H_PAIR=str(Z/'data'/(n+'.bin'))))
if __name__=='__main__':
 if sys.argv[1]=='main':
  with ProcessPoolExecutor(9) as pool:
   list(pool.map(run,[(n,m) for m,a in [(G,ns)]+[(v,subsetJ)for v in abl] for n in a]))
 else:
  for i,n in enumerate(six):
   for m in ['B-time',main+'-time'][::(-1)**i]:run((n,m))
