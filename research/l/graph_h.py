from go import *
from trackgraph import *
from go import G
from validator import matrix,validate,keep
import metrics_f as f
import time
def joint(n):
 p=dest(n,G);d=Z/'graph'/n
 while not (p/'done.json').exists():
  if 'Traceback' in (Z/'main.log').read_text():raise RuntimeError(n)
  time.sleep(3)
 d.mkdir(parents=True,exist_ok=True)
 raw=d/'raw'
 if not (raw/'perf.json').exists():rungraph(n,p,raw,'new')
 fs=frames(p,n);cfg=js(W/'configs/graph_final.json')
 es=[e for e in common.edges(raw/'candidates.jsonl') if e['accepted']]
 audit=[];choices=['raw','gate']
 if n.startswith('hold_11'):
  checks=validate(fs,es);choices+=['pcm','both']
 for k,e in enumerate(es):
  i,j=e['history_index'],e['query_index']
  v=(fs[i].lidar@matrix(e))[:3,3]-fs[j].lidar[:3,3]
  audit.append(dict(i=i,j=j,xy=np.linalg.norm(v[:2]),z=abs(v[2]),gate=np.linalg.norm(v[:2])<=.25 and abs(v[2])<=.35,pcm=keep(checks[k],'full') if len(choices)>2 else True))
 if audit:save(d/'gate.csv',audit)
 for key in choices[1:]:
  out=d/key
  use=[e for e,a in zip(es,audit)if (key=='pcm'or a['gate'])and(key=='gate'or a['pcm'])]
  text,_=build(fs,use,cfg,weight=cfg['main_weight'],robust=True)
  graphs.solve(out,text)
  write_edges(out/'candidates.jsonl',use);dump(out/'reuse.json',dict(source=str(raw)))
  ids={(e['history_index'],e['query_index'])for e in use}
  assert all((int(r['i']),int(r['j']))in ids for r in read(out/'updates.csv')if r['kind']=='L')
 lab=getlab(n,p);ref=getlab(n,O/'B'/n)
 y=np.load(D/'formal'/n/'paths.npz');q=y['t'];T=y['truth'];result=[]
 for key in choices:
  g=d/key;counts,events,ed=evaluate(n,key,p,g,lab,ref)
  if ed:save(g/'scores.csv',ed)
  if events:save(g/'events.csv',events)
  rev=[a for a in events if a['direction']=='reverse']
  t,x,z,_=sample(n,p,g);ok=np.isin(q,t);ix=t.searchsorted(q[ok]);A=T[ok]
  def ate(X):
   v=A[0]@np.linalg.inv(X[ix[0]])@X[ix]
   return 1000*np.sqrt(np.mean(np.sum((v[:,:3,3]-A[:,:3,3])**2,axis=1)))
  result.append(dict(counts[0],layout=n[:7],before=len(es),refused=sum(not a['gate']for a in audit)if key in ('both','gate') else 0,reverse=len(rev),detected=sum(a['direction_hit']for a in rev),coverage=ok.mean(),initial=ate(x),ate=ate(z)))
 save(d/'stats.csv',result);print(n,[(a['mode'],a['big'],a['detected'])for a in result],flush=True)
 return result
if __name__=='__main__':
 with ProcessPoolExecutor(3)as pool:save(Z/'data/backend.csv',sum(pool.map(joint,ns[2:]),[]))
