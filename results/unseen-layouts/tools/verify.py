from stats import *
from statistics import median
from math import isclose,sqrt
def eq(a,b):assert isclose(float(a),float(b),abs_tol=1e-7),(a,b)
rows=[]
def report(test,n):rows.append(dict(test=test,checked=n,status='pass'))
s=read('scores');t=read('timeline');w=read('windows')
assert len(s)==66 and len(w)==12
for r in s:
 eq(float(r['ate'])**2,float(r['xy'])**2+float(r['z'])**2)
 if r['mode'] in ['fixed','open','closed']:
  v=sel(t,run=r['run'],mode=r['mode']);eq(len(v),r['N']);eq(v[-1]['error'],r['endpoint']);eq(sqrt(sum(float(a['error'])**2 for a in v)/len(v)),r['ate'])
report('rms_axes',66);report('trace_rms_endpoint',18)
for r in read('counts'):
 v=sel(read('edges'),run=r['run'],mode=r['mode'])
 eq(len(v)+int(r['missing']),r['edges']);eq(sum(float(x['distance'])>2 for x in v),r['fp'])
 eq(sum(float(x['error'])>.5 or float(x['degrees'])>10 for x in v),r['bad'])
 assert int(r['hits'])<=min(int(r['labels']),int(r['edges']))
report('edges',len(read('edges')))
for r in read('layouts'):
 for key in keys:eq(r[key],median(float(one(s,mode=r['mode'],run=r['layout']+i)[key])for i in '01'))
report('layout_metrics',33*len(keys))
def check(table,a):
 for r in read(table):
  win=tie=loss=0;gains=[]
  for l in groups[r['group']]:
   b=[[float(x['ate'])for x in a if x['run'][:-1]==l and x['mode']==m]for m in (r['reference'],r['method'])]
   if min(map(len,b))!=2:continue
   g=median(b[0])-median(b[1]);gains.append(g)
   if g>1:win+=1
   elif g< -1:loss+=1
   else:tie+=1
  eq(win,r['win']);eq(tie,r['tie']);eq(loss,r['loss']);eq(len(gains),r['n']);eq(len(gains)+int(r['excluded']),len(groups[r['group']]))
  if gains:eq(median(gains),r['gain_mm'])
 report(table,len(read(table)))
check('effects',s)
trials=read('trials');m=read('matched');assert len(trials)==36
for r in trials:
 v=sel(m,run=r['run'],mode=r['mode'],group='main')
 if v:
  assert r['exit']=='0'and r['valid']=='1'and float(v[0]['coverage'])>=.95
  assert (r['leg']=='0'and r['calls']=='0')or(r['leg']=='1'and int(r['updates'])>0)
 if r['exit']!='0':assert not v
 assert int(r['defaults'])>0
for r in read('systems'):
 b=[x for x in sel(m,group='main',run=r['run'])if (['off','on'][int(x['mode'][-1])] if x['mode'].startswith('geo')else x['mode'])==r['mode']]
 eq(len(b),r['n'])
 for k in keys:eq(median(float(x[k])for x in b),r[k])
report('visual_runs',len(trials));check('visual_effects',read('systems'))
assert len(sel(read('locks'),source='seal'))>=20
assert sum(x['file']=='active.yaml'for x in read('locks'))==36
report('manifest_records',len(read('locks')))
save('check',rows)
