import csv
from pathlib import Path
import numpy as np
Q=Path.cwd();D=Q/'data'
def read(f):
 with (D/(f+'.csv')).open()as h:return list(csv.DictReader(h))
def save(f,t):
 with (D/(f+'.csv')).open('w')as h:
  w=csv.DictWriter(h,t[0].keys(),lineterminator='\n');w.writeheader();w.writerows(t)
def stat(a):
 a=np.array(a);q,m,p=np.percentile(a,[25,50,75])
 return dict(n=len(a),q1=q,median=m,q3=p)
def outcome(x):return 'tie' if abs(x)<=1 else 'win' if x>0 else 'loss'
def result(a):
 return dict(**stat(a),**{k:sum(outcome(x)==k for x in a)for k in ['win','tie','loss']})
rows=read('front');modes=list(dict.fromkeys(r['mode']for r in rows));runs=sorted(set(r['run']for r in rows))
def vector(m,k='ate'):return np.array([float(next(r[k]for r in rows if r['mode']==m and r['run']==n))for n in runs])
groups={'all':range(8),'rough':[2,3,6,7],'weak':[4,5,6,7],'rich_flat':[0,1],'rich_rough':[2,3],'weak_flat':[4,5],'weak_rough':[6,7]}
pairs=[('point','fast'),('A','fast'),('A','point'),('B','A'),('bodyB','bodyA'),('leg10','leg00'),('bodyA','leg00'),('bodyB','leg10'),('bodyA','A'),('bodyB','B')]+[('open',m)for m in modes if m!='open']
def compute():
 assert len(rows)==88 and min(float(a['coverage'])for a in rows)>=.95
 summary=[];details=[];paired=[];factors=[];ext=[];totals=[]
 for m in modes:
  x=vector(m)
  for g,i in groups.items():
   a=x[list(i)]
   summary.append(dict(mode=m,scene=g,**stat(a),over10m=sum(a>10000),invalid=0,**{k:np.median(vector(m,k)[list(i)])for k in ('xy','z','endpoint','rpe_mm','rpe_deg')}))
  for k,bit in [('weak',4),('rough',2),('sparse',1)]:
   for i in range(8):
    if i&bit:continue
    factors.append(dict(mode=m,factor=k,before=runs[i],after=runs[i+bit],delta=x[i+bit]-x[i]))
 for a,b in pairs:
  d=vector(b)-vector(a)
  for n,x in zip(runs,d):details.append(dict(candidate=a,reference=b,run=n,benefit=x,result=outcome(x)))
  for g,i in groups.items():paired.append(dict(candidate=a,reference=b,scene=g,**result(d[list(i)])))
  for g in ['blocks','blocks_rough','blocks_weak','blocks_both']:
   v=np.median(d.reshape(4,2),axis=1)[{'blocks':[0,1,2,3],'blocks_rough':[1,3],'blocks_weak':[2,3],'blocks_both':[3]}[g]]
   paired.append(dict(candidate=a,reference=b,scene=g,**result(v)))
 e=read('extended')
 assert min(float(a['coverage'])for a in e)>=.95
 for a,b in [('point','fast'),('A','fast'),('A','point'),('open','fast'),('open','point')]:
  s=[]
  for l in sorted(set(r['layout']for r in e)):
   v={m:{r['run']:float(r['ate'])for r in e if r['layout']==l and r['mode']==m}for m in (a,b)}
   if not all(v.values()):continue
   assert v[a].keys()==v[b].keys() and len(v[a])==2
   x,y=[np.median(list(v[m].values()))for m in (a,b)]
   s.append(y-x);ext.append(dict(candidate=a,reference=b,layout=l,repeats=2,ate=x,baseline=y,benefit=y-x,result=outcome(y-x)))
  totals.append(dict(candidate=a,reference=b,**result(s)))
 for f,t in [('summary',summary),('directions',details),('paired',paired),('factors',factors),('layouts',ext),('repeated',totals)]:save(f,t)
if __name__=='__main__':compute()
