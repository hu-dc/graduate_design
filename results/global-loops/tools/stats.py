from pathlib import Path
import csv,numpy as np
Q=Path.cwd();D=Q/'data'
def read(k):
 with (D/(k+'.csv')).open()as f:return list(csv.DictReader(f))
def save(k,a):
 with (D/(k+'.csv')).open('w')as f:
  w=csv.DictWriter(f,a[0],lineterminator='\n');w.writeheader();w.writerows(a)
def sel(a,**kw):return [r for r in a if all(r[k]==str(v)for k,v in kw.items())]
def val(a,k):return np.array([float(r[k])for r in a])
def layout(n):return n if n.startswith('F')else n[:7] if n.startswith('hold')else n[:-1]
def result(d):return 'win'if d>1 else 'loss'if d< -1 else 'tie'
metrics=['ate','xy','z','endpoint','rpe_mm','rpe_deg']
scores=read('scores');runs=list(dict.fromkeys(r['run']for r in scores));layouts=list(dict.fromkeys(map(layout,runs)))
assert len(layouts)==13 and len(runs)==18
strata={'all':layouts,'factorial':layouts[:8],'rich':layouts[:4],'weak':layouts[4:8],'rough':[layouts[i]for i in [2,3,6,7]],'both':layouts[6:8],'extended':layouts[8:11],'ring':layouts[11:],'weak_extra':layouts[4:10]}
pairs=[('closed','open'),('closed','kiss'),('closed','carto'),('kiss','kisslocal'),('carto','local'),('carto','off'),('high','off'),('high','carto'),('off','local'),('closed','high'),('closed','off')]
def compute():
 cells=[];diffs=[];summary=[];effects=[];recall=[]
 for l in layouts:
  a=[r for r in scores if layout(r['run'])==l]
  for m in dict.fromkeys(r['mode']for r in a):
   b=sel(a,mode=m);assert len(b)==(1 if l.startswith('F')else 2)
   cells.append(dict(layout=l,mode=m,repeats=len(b),**{k:np.median(val(b,k))for k in metrics}))
  d={r['mode']:r for r in sel(cells,layout=l)}
  for m,v in pairs:
   if m not in d or v not in d:continue
   a={k:d[v][k]-d[m][k]for k in metrics};diffs.append(dict(layout=l,candidate=m,reference=v,**a,result=result(a['ate'])))
 for group,ll in strata.items():
  rows=[r for r in cells if r['layout']in ll]
  for m in dict.fromkeys(r['mode']for r in rows):
   b=sel(rows,mode=m);x=val(b,'ate')
   summary.append(dict(group=group,mode=m,n=len(x),q1=np.quantile(x,.25),q3=np.quantile(x,.75),**{k:np.median(val(b,k))for k in metrics}))
  for m,v in pairs:
   b=[r for r in sel(diffs,candidate=m,reference=v)if r['layout']in ll]
   if not b:continue
   x=val(b,'ate')
   effects.append(dict(group=group,candidate=m,reference=v,n=len(x),win=sum(x>1),tie=sum(abs(x)<=1),loss=sum(x< -1),q1=np.quantile(x,.25),q3=np.quantile(x,.75),**{k:np.median(val(b,k))for k in metrics}))
  for phase in (0,1):
   b=[r for r in sel(read('counts'),phase=phase,family='primary')if layout(r['run'])in ll and r['positive']]
   if not b:continue
   a={k:int(val(b,k).sum())for k in ('budget','candidates','accepted','rejected','lag','positive','hits','bad','missing','negative','gray','fp')}
   recall.append(dict(group=group,phase=phase,**a,max_lag=max(val(b,'max_lag')),rate=a['hits']/a['positive']))
 for k,a in [('layouts',cells),('differences',diffs),('summary',summary),('effects',effects),('recall',recall)]:save(k,a)
if __name__=='__main__':compute()
