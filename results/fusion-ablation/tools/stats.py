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
base=[f'F{i:02d}'for i in range(1,9)];ext=['wall','pier','bay'];layouts=base+ext
groups=dict(all=layouts,main=base,rich=base[:4],weak=base[4:],rough=base[2:4]+base[6:],both=base[6:],transfer=ext[:2],pillar=ext[2:])
def name(n):return n if n in base else n[:-1]
def med(b,k):return np.median(val(b,k))
def result(x):return 'win'if x>1 else 'loss'if x< -1 else 'tie'
def stats(x):
 a=np.asarray(x);u,m,v=np.percentile(a,[25,50,75])
 return dict(n=len(a),median=m,q1=u,q3=v,win=sum(a>1),tie=sum(abs(a)<=1),loss=sum(a< -1))
modes=['fixed','adaptive','residual','fixed_loop','adaptive_loop']
def compute():
 cells=[];effects=[];summary=[];interaction=[];ablation=[];recall=[];hgt=[];sensitivity=[]
 for l in layouts:
  rows=[a for a in read('matrix')if name(a['run'])==l]
  for m in modes:
   b=sel(rows,mode=m)
   cells.append(dict(layout=l,mode=m,repeats=len(b),**{k:med(b,k)for k in ('ate','xy','z','endpoint','rpe_mm','rpe_deg')}))
  for k in ['ate','xy','z','endpoint','rpe_mm']:
   a={r['mode']:r[k]for r in sel(cells,layout=l)}
   fixed=a['fixed']-a['fixed_loop'];adaptive=a['adaptive']-a['adaptive_loop']
   interaction.append(dict(layout=l,metric=k,**a,fixed_gain=fixed,adaptive_gain=adaptive,interaction=adaptive-fixed))
 for g,ll in groups.items():
  b=[r for r in interaction if r['layout']in ll and r['metric']=='ate']
  for m in modes:summary.append(dict(group=g,mode=m,n=len(b),**{k:med([a for a in cells if a['mode']==m and a['layout']in ll],k)for k in ['ate','xy','z','endpoint','rpe_mm']}))
  for m,v in [('adaptive','fixed'),('adaptive','residual'),('fixed_loop','fixed'),('adaptive_loop','adaptive'),('adaptive_loop','fixed_loop')]:
   effects.append(dict(group=g,candidate=m,reference=v,**stats([r[v]-r[m]for r in b])))
  effects.append(dict(group=g,candidate='interaction',reference='zero',**stats([r['interaction'] for r in b])))
  if g in ['all','transfer','pillar']:continue
  for imu in ['lidar','body']:
   a=sel(read('leg'),imu=imu)
   x,y=[[float(sel(a,run=n,enabled=e)[0]['ate'])for n in ll]for e in [0,1]]
   ablation.append(dict(group=g,imu=imu,off=np.median(x),on=np.median(y),**stats(np.subtract(x,y))))
 for j in ('gravity','height'):
  for e in [0,1]:
   b=sel(read('historical'),module=j,enabled=e);a=sel(read('levels'),module=j,enabled=e)
   for scope in ['within','common']:
    if scope=='common':
     b=[r for r in b if r['run'][:7]in ['hold_04','hold_05','hold_06','hold_07']];a=[r for r in a if r['run'][:7]in ['hold_04','hold_05','hold_06','hold_07']]
    ids=set(r['run'] for r in a)
    hgt.append(dict(module=j,enabled=e,scope=scope,n=len(b),**{k:med(b,k)for k in ['z','xy','ate','loop']},level_layouts=len(ids),levels=len(a),passed=int(sum(val(a,'passed'))),level_error=np.median([med(sel(a,run=n),'absolute')for n in ids])))
  for k in ['ate','z','loop']:
   a=sel(read('historical'),module=j);v=[float(r[k])-float(sel(a,run=r['run'],enabled=1)[0][k])for r in sel(a,enabled=0)]
   sensitivity.append(dict(module=j,metric=k,**stats(v)))
 for phase in [0,1]:
  for m in ['single','gate','strict','delayed','guard']:
   for g,ll in groups.items():
    b=[r for r in sel(read('loops'),family='primary',phase=phase,mode=m)if name(r['run'])in ll]
    a={k:int(sum(val(b,k)))for k in ['candidates','accepted','positive','hits','bad','missing','negative','gray','fp','lag','above']}
    recall.append(dict(group=g,phase=phase,mode=m,**a,rate=a['hits']/a['positive']))
 for k,a in [('cells',cells),('summary',summary),('effects',effects),('interaction',interaction),('velocity',ablation),('recall',recall),('height',hgt),('historical_effect',sensitivity)]:save(k,a)
if __name__=='__main__':compute()
