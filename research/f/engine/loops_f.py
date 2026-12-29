from metrics_f import *
from validator import validate,keep
from trackgraph import rungraph,build,four
import time
def oldp(n,key):
 if key=='B':return (prevD if n in old68 else prevE)/'outputs/B'/n
 return next(prevE/'outputs'/m/n for m in [EM,Ebase] if (prevE/'outputs'/m/n/'keyframes/keyframes.csv').is_file())
def egraph(n,p,which='new'):
 if n in old68 and which=="new"and p.parent.name=="B":return prevE/"outputs/Bfinal"/n
 if not fresh(n)and p.parent.name!=FM:
  for k in [p.parent.name+which+'6',p.parent.name+which,p.parent.name+'6' if which=='old'else '.none']:
   for root in [prevE,prevD]:
    g=root/'outputs'/k/n
    if (g/'detector.json').is_file()and(g/'updates.csv').is_file()and(g/'candidates.jsonl').exists():return g
 g=front(n,p.parent.name+which+'6');rungraph(n,p,g,which);return g
def check(n,p,g,variant='full',fs=None,es=None,evidence=None):
 out=front(n,p.parent.name+'-check-'+variant)
 if (out/'ready.json').exists():return out
 if fs is None:fs=frames(p,n)
 if es is None:es=[e for e in common.edges(g/'candidates.jsonl')if e['accepted']]
 tick=time.perf_counter()
 if evidence is None:evidence=validate(fs,es)
 use=[e for e,r in zip(es,evidence)if keep(r,variant)]
 cfg=js(W/'configs/graph_final.json')
 text,_=build(fs,use,cfg,weight=cfg['main_weight'],robust=True)
 graphs.solve(out,text);common.write_edges(out/'candidates.jsonl',use)
 dump(out/'reuse.json',dict(source=str(g)));dump(out/'ready.json',dict(before=len(es),after=len(use),seconds=time.perf_counter()-tick,extra_calls=sum(a['calls']for a in evidence)))
 return out
def compare_graphs(n,key,p,g,variants,ref):
 out=D/'validation'/n/key;out.mkdir(exist_ok=True,parents=True)
 if (out/'done.json').is_file():return
 fs=frames(p,n);lab=getlab(n,p)if key!='B'else ref
 es=[e for e in common.edges(g/'candidates.jsonl')if e['accepted']]
 ev=validate(fs,es);assert len(ev)==len(es)
 if ev:save(out/'validation.csv',ev)
 r=[[],[],[]]
 for k in ['original']+variants:
  u=g if k=='original'else check(n,p,g,k,fs,es,ev)
  for a,b in zip(r,evaluate(n,key+'_'+k,p,u,lab,ref)):a+=b
 for k,a in zip(['counts','events','edges'],r):
  if a:save(out/(k+'.csv'),a)
 dump(out/'done.json',dict(run=n,key=key,count=len(ev)))
 print(n,key,len(ev),[(a['mode'],a['hits'],a['big'])for a in r[0][:2]],flush=True)
def one(n):
 p=front(n,'B')if fresh(n)else oldp(n,'B')
 ref=getlab(n,p)
 for key in ['B','E']:
  path=(p if key=='B'else front(n,EM)) if fresh(n)else oldp(n,key)
  g=egraph(n,path);variants=['full']
  if n in ['w19_b02_t1','garage_hold_21321','hold_04_21421','gentle_1']or fresh(n):variants+=['multi','independent','one','three','five','no_multi','no_single','no_pcm']
  compare_graphs(n,key,path,g,variants,ref)
if __name__=='__main__':
 for n in dict.fromkeys(['w19_b02_t1','grade_8_long_21331_resume1','hold_04_21421','gentle_1']+archived):
  try:one(n)
  except:traceback.print_exc();print('FAILED',n,flush=True)
