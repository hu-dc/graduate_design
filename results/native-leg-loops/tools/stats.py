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
from statistics import median
ls=['F%02d'%i for i in range(1,9)]+['wall','pier','bay','hold_11','hold_12','dock','flume','vault']
strata=dict(all=ls,dev=ls[:8],rich=ls[:4],weak=ls[4:8]+ls[14:],rough=ls[2:4]+ls[6:8]+['dock','vault'],both=['F07','F08','vault'],extended=ls[8:11],ring=ls[11:13],used=ls[13:],weak_extra=ls[4:10]+ls[14:])
def one(a,**kw):
 b=sel(a,**kw);assert len(b)==1,kw
 return b[0]
def med(a,k):return median(float(x[k])for x in a)
contrasts=dict(local=[('open','front')],global_pair=[('closed','on')],loops=[('on','off')],ours=[('closed','open')],four=[('closed','on'),('closed','open'),('on','off')],adapter=[('front','port')],others=[('on','carto'),('on','kiss'),('closed','carto'),('closed','kiss')])
def compute():
 a=read('scores');r=read('runs')
 assert len(r)==75 and min(val(a,'coverage'))>=.95 and all(x['valid']=='1'for x in a)
 s=sel(a,rep=0);layouts=[];summary=[];effects=[];changes=[]
 for g,pairs in contrasts.items():
  b=sel(s,group=g)
  for m in dict.fromkeys(t['mode'] for t in b):
   for l in ls:
    v=[x for x in b if layout(x['run'])==l and x['mode']==m]
    if not v:continue
    assert len(v)==(1 if l.startswith('F')else 2)
    layouts.append(dict(group=g,layout=l,mode=m,n=len(v),**{k:med(v,k)for k in metrics},min_mm=min(val(v,'ate')),max_mm=max(val(v,'ate'))))
   for st,ll in strata.items():
    v=[x for x in sel(layouts,group=g,mode=m)if x['layout']in ll]
    if not v:continue
    summary.append(dict(group=g,stratum=st,mode=m,n=len(v),**{k:med(v,k)for k in metrics}))
  for m,ref in pairs:
   delta={}
   for x in sel(layouts,group=g,mode=m):
    l=x['layout'];y=one(layouts,group=g,mode=ref,layout=l)
    delta[l]=y['ate']-x['ate'];changes.append(dict(group=g,layout=l,candidate=m,reference=ref,gain=delta[l],result=result(delta[l])))
   for st,ll in strata.items():
    v=np.array([delta[l]for l in ll if l in delta])
    if not len(v):continue
    effects.append(dict(group=g,stratum=st,candidate=m,reference=ref,n=len(v),absent=len(ll)-len(v),win=sum(v>1),tie=sum(abs(v)<=1),loss=sum(v< -1),median=median(v),lo=min(v),hi=max(v)))
   if all(l in delta for l in ls[:8]):
    v=np.array([median([delta[u],delta[v]])for u,v in zip(ls[:8:2],ls[1:8:2])])
    effects.append(dict(group=g,stratum='texture_blocks',candidate=m,reference=ref,n=4,absent=0,win=sum(v>1),tie=sum(abs(v)<=1),loss=sum(v< -1),median=median(v),lo=min(v),hi=max(v)))
 repeat=[]
 for n in ['F07','hold_11_21530','dock0','vault0']:
  for m in ['off','on']:
   v=sel(a,run=n,mode=m,group='loops');u=sel(r,run=n,mode=m);assert len(v)==len(u)==3
   repeat.append(dict(run=n,mode=m,success=len(u),span=np.ptp(val(v,'ate')),median=med(v,'ate'),hashes=len({x['graph']for x in u}),edges=len({x['edge_sha']for x in u})))
 for k,v in [('layouts',layouts),('summary',summary),('effects',effects),('changes',changes),('repeats',repeat),('sensitivity',sel(s,group='diagnostic')),('failures',[dict(run=x['run'],group=x['group'],mode=x['mode'],valid=x['valid'],severe=int(float(x['ate'])>10000),coverage=x['coverage'],tail=x['tail_s'])for x in s])]:save(k,v)
if __name__=='__main__':compute()
