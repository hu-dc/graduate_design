from pathlib import Path
from statistics import mean,median
import numpy as np,csv
Q=Path.cwd();D=Q/'data'
def read(k):
 with (D/(k+'.csv')).open() as f:return list(csv.DictReader(f))
def save(k,a):
 with (D/(k+'.csv')).open('w')as f:
  w=csv.DictWriter(f,a[0],lineterminator='\n');w.writeheader();w.writerows(a)
def sel(a,**kv):return [r for r in a if all(str(v)==r[k]for k,v in kv.items())]
def total(a,k):return sum(int(r[k])for r in a)
def avg(a,k):return mean(float(r[k])for r in a) if a else ''
def ratio(n,d):return n/d if d else ''
def win(x):return 1 if x>1 else -1 if x< -1 else 0
scenes=[r['scene'] for r in read('worlds')]
names=[r['run']for r in read('graph')]
scores=read('scores');runs=read('runs');graphs=read('graph');ev=read('eligibility')
pairs=dict(local=('front','open'),loops=('off','on'),ours=('open','closed'),global_pair=('on','closed'),four=('off','on','open','closed'))
metrics=['ate','endpoint','xy','z','rpe_mm','rpe_deg','mm100','jump']
def main():
 effects=[];layouts=[];summary=[];repeats=[];rec=[];subset=[]
 for g,ms in pairs.items():
  for n in names:
   a=sel(scores,run=n,group=g,rep=0);assert len(a)==len(ms)
   for left,right in [ms[:2]]if g!='four'else [('off','on'),('open','closed'),('on','closed')]:
    x,y=[sel(a,mode=m)[0]for m in (left,right)];diff=float(x['ate'])-float(y['ate'])
    effects.append(dict(run=n,group=g,left=left,right=right,valid=x['valid'],causal=int(x['same_front']=='1'and x['drained']=='1'),left_mm=x['ate'],right_mm=y['ate'],gain=diff,win=win(diff),endpoint_gain=float(x['endpoint'])-float(y['endpoint']),tail_s=x['tail_s']))
  for m in ms:
   rows=sel(scores,group=g,mode=m,rep=0,valid=1)
   for s in scenes:
    z=[r for r in rows if r['run'][:-1]==s]
    if len(z)==2:layouts.append(dict(group=g,mode=m,scene=s,**{k:median(float(x[k])for x in z)for k in metrics}))
   a=sel(layouts,group=g,mode=m)
   summary.append(dict(group=g,mode=m,scenes=len(a),bags=len(rows),**{k:avg(a,k)for k in metrics}))
   for typ,z in [('full',rows),('structure',[r for r in rows if sel(graphs,run=r['run'])[0]['structure']=='1']),('recent',[r for r in rows if float(r['tail_s'])<=.5])]:
    subset.append(dict(group=g,mode=m,subset=typ,bags=len(z),ate=avg(z,'ate'),endpoint=avg(z,'endpoint')))
 edges=read('edges')
 for n in names:
  if n.endswith('1'):continue
  for m in ['off','on']:
   a=sel(scores,run=n,mode=m,group='loops');rr=sel(runs,run=n,mode=m)
   if len(a)!=3:continue
   sets=[{(e['i'],e['j'])for e in sel(edges,run=n,mode=m,rep=i)}for i in range(3)]
   values=[float(r['ate'])for r in a]
   repeats.append(dict(run=n,mode=m,low=min(values),high=max(values),span=max(values)-min(values),fronts=len({r['trajectory']for r in rr}),edge_union=len(set.union(*sets)),edge_common=len(set.intersection(*sets)),equal=int(sets[0]==sets[1]==sets[2]),cpu_s=avg(rr,'cpu_s'),rss_mb=max(float(r['rss_mb'])for r in rr)))
 for key in ['all','same','reverse','cross']+scenes:
  z=[r for r in ev if key in ('all',r['direction'],r['run'][:-1])]
  a=sel(z,eligible=1);count=total(z,'matched')
  rec.append(dict(stratum=key,events=len(z),eligible=len(a),native=count,native_recall=ratio(count,len(z)),eligible_recall=ratio(total(a,'matched'),len(a)),safe=total(z,'safe'),ours=total(z,'ours_hit'),ours_recall=ratio(total(z,'ours_hit'),len(z))))
 for k,z in [('effects',effects),('layouts',layouts),('summary',summary),('subsets',subset),('recall',rec),('repeats',repeats),('coverage',[{k:r[k]for k in ['run','mode','rep','group','individual','coverage','N','truth','tail_frames','tail_s','valid']}for r in scores])]:
  if z:save(k,z)
if __name__=='__main__':main()
