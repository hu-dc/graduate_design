from statistics import median
import csv,math
from pathlib import Path
def load(k):
 with open('data/'+k+'.csv')as f:return list(csv.DictReader(f))
s=load('scores');runs={r['run'] for r in s}
assert len(runs)==18 and len(s)==124 and min(float(r['coverage'])for r in s)>=.95
for n in runs:
 a=[r for r in s if r['run']==n]
 assert len({(r['start'],r['end'],r['N'])for r in a})==1
 for r in a:assert abs(math.hypot(float(r['xy']),float(r['z']))-float(r['ate']))<1e-6
checks=[]
for r in load('differences'):
 def pick(m,k):
  a=[float(v[k]) for v in s if v['mode']==m and v['run'].startswith(r['layout'])]
  assert len(a)in (1,2)
  return median(a)
 err=max(abs(pick(r['reference'],k)-pick(r['candidate'],k)-float(r[k]))for k in ['ate','xy','z','endpoint','rpe_mm','rpe_deg'])
 assert err<1e-8
 checks.append(dict(layout=r['layout'],candidate=r['candidate'],reference=r['reference'],error=err))
with open('data/check.csv','w')as f:
 w=csv.DictWriter(f,checks[0],lineterminator='\n');w.writeheader();w.writerows(checks)
trace=load('trace')
for r in load('counts'):
 rows=[i for i in trace if all(i[k]==r[k]for k in ['family','run','phase'])]
 assert len(rows)==int(r['candidates'])==int(r['accepted'])+int(r['rejected'])
 assert all(float(v['query'])-float(v['hist'])>=29.999999 and int(v['j'])%2==int(v['phase'])for v in rows)
 for k in ('accepted','missing','negative','fp','bad','gray'):assert sum(int(i[k])for i in rows)==int(r[k])
for r in load('stress'):
 if r['mode']!='guard' or r['sub']!='both':continue
 b=[a for a in trace if (a['family'] in ('drift+','drift-','slow+','slow-')if r['family']=='drift' else a['family']==r['family'])]
 assert len(b)==int(r['negative']) and all(int(a['negative'])and not int(a['accepted'])for a in b)
print('checked',len(checks),'deltas,',len(s),'scores,',len(trace),'candidates',min(float(r['coverage'])for r in s))
