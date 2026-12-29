from eventscore import *
from regloop import four
from time import perf_counter as clock
import detector,reverse,resource
from graph_io import build
from common import write_edges
def rungraph(n,p,out,tag,seq=3,variant='dual',diag=False):
 if (out/'perf.json').exists():return
 out.mkdir(parents=True,exist_ok=True);d=[];calls=[];original=detector.align;backup=reverse.align
 def timed(a,b,*args):
  t=clock();res=original(a,b,*args);calls.append(dict(N=len(a.points)+len(b.points),ms=(clock()-t)*1e3,success=int(res is not None)))
  return res
 detector.align=reverse.align=timed
 try:
  t=clock()
  if tag=='old':
   fs=[];edges=[];rows=[];engine=detector.Detector(fs,js(W/'configs/loop_w18.json'))
   for f in frames(p,n,False):
    fs.append(f);l=len(calls);r,x=engine.step(len(fs)-1);edges.extend(x)
    rows.append(dict(q=r['q'],ranked=r['ranked'],candidates=r['candidates'],calls=len(calls)-l,total_ms=r['total_ms'],desc_ms=r.get('descriptor_ms'),retrieval_ms=r['retrieval_ms']))
  else:
   fs,rows,edges=reverse.find(p,n,diag=diag,seq=seq,variant=variant)
  cost=clock()-t
  t=clock();cfg=js(W/'configs/graph_final.json');g,_=build(fs,edges,cfg,weight=cfg['main_weight'],robust=True)
  graphs.solve(out,g);graph_s=clock()-t;write_edges(out/'candidates.jsonl',edges)
  for label,obj in [('detector',rows),('solves',calls)]:
   (out/(label+'.json')).write_text(json.dumps(obj,default=lambda x:x.item(),allow_nan=False))
  times=[r['total_ms']for r in rows];available=0;pending=[];peak=0
  for f,c in zip(fs,times):
   u=f.ns*1e-9;pending=[t for t in pending if t>u];available=max(u,available)+c*.001;pending.append(available);peak=max(peak,len(pending))
  dump(out/'perf.json',dict(run=n,mode=p.parent.name,graph=tag,total=cost,graph_s=graph_s,solver_s=sum(i['ms']for i in calls)*1e-3,p95=np.percentile(times,95),kf=len(fs),peak=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,calls=len(calls),points=sum(i['N']for i in calls),model_queue=peak,modeled_drain=available-u,hash=sha(p/'keyframes/keyframes.csv')))
 finally:detector.align=original;reverse.align=backup
def ablate_seq(n,p,src,out,kind):
 # Identical candidates and registration, re-evaluate only the causal sequence and sparsification.
 from types import SimpleNamespace
 if (out/'updates.csv').exists():return
 rows=js(src/'detector.json');fs=frames(p,n);cfg=js(W/'configs/graph_final.json');edges=[];det=detector.Detector(fs,js(W/'configs/loop_w18.json'))
 for r in rows:
  valid=[]
  for c in r['candidates']:
   if c['reason'] not in ['accepted','pending','alias']:continue
   if 'sequence'in c:
    a,b=c['sequence'];ok={'one':True,'forward':a>=3,'five':max(a,b)>=5,'alias':max(a,b)>=3}[kind]
    if not ok:continue
   elif c['level']!='LC-A':continue
   valid.append(c)
  if not valid:continue
  c=min(valid,key=lambda c:c.get('quality',c['gicp']['rank']+.05*c['dist'] if 'dist'in c else c['gicp']['rank']))
  if c['reason']=='alias' and kind!='alias':continue
  if 'sequence' in c and any(abs(fs[c['i']].ns-fs[z['i']].ns)>8e9 and abs(z['gicp']['rank']-c['gicp']['rank'])<.014 and np.linalg.norm(fs[c['i']].lidar[:3,3]-fs[z['i']].lidar[:3,3])>1.8 for z in valid) and kind!='alias':continue
  c['level']='LC-A';z=c['gicp']
  from register import Alignment
  ob=Alignment(np.array(z['matrix']),z['count'],z['overlap'],z['rmse'],z['plane_rmse'],z['iterations'],z['converged'],np.eye(6))
  # Keep fixed-weight graph. Reconstruct actual Hessian by repeating the same fit.
  i,j=c['i'],c['j'];h=fs[i];f=fs[j];mp=det.maps
  if 'sequence'in c:
   ob=detector.align(mp.cloud(j,1,j),mp.cloud(i,5,min(j-1,i+2)),inv(h.lidar)@f.lidar,'gicp',1.,26)
   assert np.max(abs(ob.matrix-np.array(z['matrix'])))<1e-7
  else:
   _,ob=det.register(i,j,c['descriptor'],c['heading'],c['columns'])
  edges.append(det.edge(i,j,c,ob))
 g,_=build(fs,edges,cfg,weight=cfg['main_weight'],robust=True);graphs.solve(out,g);write_edges(out/'candidates.jsonl',edges)
def devjob(n):
 p=oldfront(n,'B');base=front(n,'test6')
 rungraph(n,p,base,'new')
 for tag in ['one','forward','five','alias']:ablate_seq(n,p,base,front(n,'test'+tag),tag)
 four(p,base,n)
 print('dev',n,flush=True)
if __name__=='__main__':
 from evalcore import oldfront
 with ProcessPoolExecutor(1)as pool:list(pool.map(devjob,accepted(['开发'])+['rich_2','start_hold_21321']))
