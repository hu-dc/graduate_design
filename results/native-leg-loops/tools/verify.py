from stats import *
from math import isclose,sqrt
def eq(a,b):assert abs(float(a)-float(b))<=1e-4,(a,b)
def check():
 rr=read('runs');a=read('scores');u=read('inputs');v=read('raw');e=read('effects');b=read('layouts');log=[]
 def ok(test,count):log.append(dict(test=test,checked=count,result='pass'))
 assert len(u)==len(v)==len({x['sha']for x in v})==28 and all(x['check']=='same'for x in v)
 assert len(rr)==75 and all(int(x['exit'])==0 and int(x['support'])>0 and float(x['reconstruction'])<1e-6 for x in rr)
 ok('input',len(u));ok('native_export',len(rr))
 for r in sel(rr,mode='off'):
  x=one(rr,run=r['run'],rep=r['rep'],mode='on')
  for k in ['trajectory','submaps','graph','edge_sha','updates','support']:assert x[k]==r[k],(x['run'],k)
  assert int(x['nodes'])<=20 and int(x['edges'])==int(r['edges'])==int(x['eligible'])==0
 ok('paired_runs',36)
 assert len(read('candidates'))==18 and sum(val(read('candidates'),'fetched'))==len(read('edges'))==10
 ok('short_gap',3)
 for r in a:
  eq(float(r['ate']),sqrt(float(r['xy'])**2+float(r['z'])**2))
  assert float(r['coverage'])>=.95
 ok('axes',len(a))
 for r in b:
  x=[t for t in sel(a,group=r['group'],mode=r['mode'],rep=0)if layout(t['run'])==r['layout']]
  for k in metrics:eq(median(float(t[k]) for t in x),r[k])
 ok('layout_statistics',len(b)*len(metrics))
 for r in e:
  if r['stratum']=='texture_blocks':continue
  g=r['group'];m=r['candidate'];ref=r['reference'];x=[]
  for l in strata[r['stratum']]:
   v=[j for j in sel(a,group=g,mode=m,rep=0)if layout(j['run'])==l]
   if not v:continue
   h=[one(a,run=i['run'],group=g,mode=ref,rep=0)for i in v]
   for i,j in zip(v,h):
    for k in ['N','start','end','coverage']:assert i[k]==j[k]
   x.append(med(h,'ate')-med(v,'ate'))
  for k in ['win','tie','loss']:eq(sum(result(t)==k for t in x),r[k])
  eq(median(x),r['median'])
 ok('paired_statistics',sum(x['stratum']!='texture_blocks' for x in e))
 for n in ['hold_11_21530','vault0','dock0','F07']:
  for m in ['off','on','open','closed']:
   y=sel(read('timeline'),run=n,mode=m,group='four');z=one(a,group='four',mode=m,run=n)
   eq(len(y),z['N']);eq(sqrt(sum(float(j['error'])**2 for j in y)/len(y)),z['ate']);eq(y[-1]['error'],z['endpoint'])
 ok('trace',16)
 save('check',log)
if __name__=='__main__':check()
