from backend import *
from measure import compare
from reps import pairs
targets=list(dict.fromkeys(rep+cal+focus))
def locations(n,m):
 a=m[1:];p=U/'outputs'/('B'+a)/n if a in ('2','3') else front(n,'B'+a)
 return p,front(n,m),O/('yaw'+a)/n
def make(arg):
 n,m=arg;p,g,out=locations(n,m)
 if n in hold:assert (C/'selection.json').is_file()
 fs=frames(p,n);u=up(p);ls=lines(n,m)
 keep={r['token'] for r in read(g/'updates.csv') if r['status']=='committed'}
 ls=[l for l in ls if l.startswith('N ') or l.split()[1] in keep]
 s=time.monotonic();it=hard(out,fs,u,ls)
 dump(out/'run.json',dict(graph=sha(g/'graph_input.txt'),iterations=it,seconds=time.monotonic()-s,kept=len(keep),raw=sha(p/'keyframes/keyframes.csv')))
def lock():
 rows=[]
 for n in targets:
  for j,m in enumerate(['D']+[k for k in pairs(n) if k!='D']):
   p,g,o=locations(n,m)
   a=compare(n,{'yaw':(p,o)})[0][0];a.update(replay=j+1,**js(o/'run.json'));rows.append(a)
 save('yaw_repeats.csv',rows)
 v=js(C/'tolerance.yaml');tols={}
 for k in ['z','xy','ate']:
  def get(n):return [x[k] for x in rows if x['run']==n]
  diff=[abs(get(n)[0]-get(n+'_2')[0]) for n in rep];ran=max(np.ptp(get(n)) for n in rep+cal)
  tols[k]=dict(difference=diff,repeat=ran,threshold=max(.005,np.median(diff),ran,v['D'][k]),focus_span=max(np.ptp(get(n)) for n in focus))
 dump(C/'candidate_lock.yaml',dict(front='unchanged',backend='yaw + xyz, batch, same committed loop factors',repeats=tols,independent_min=2,reduction=.10,max_regression_factor=2,slope=.05,coverage=.95,history=.50,gate='no change to native graph guard',reason='fixed leg controls fail worst bag, tilt preservation reduces both harmful historical cases; compare one graph only'))
 dump(C/'selection.json',{str(p.relative_to(H)):sha(p) for p in [C/'candidate_lock.yaml',C/'tolerance.yaml',C/'graph_control.json',C/'adaptive.json',H/'scripts/backend.py',Path(__file__),H/'scripts/jobs.py',H/'scripts/graphs.py',D/'front_ablation.csv',D/'backend_ablation.csv']})
 print(tols)
if __name__=='__main__':
 if 'lock' in sys.argv:lock()
 else:
  ns=hold if 'hold' in sys.argv else list(dict.fromkeys(known+cal))
  with ProcessPoolExecutor(3) as pool:list(pool.map(make,[(n,m) for n in ns for m in (list(dict.fromkeys(['D']+pairs(n))) if n in targets else ['D'])]))
