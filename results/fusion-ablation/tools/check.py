from statistics import median
from collections import defaultdict
import csv,math
def rows(k):
 with open('data/'+k+'.csv')as f:return list(csv.DictReader(f))
a=rows('matrix');assert len(a)==70 and min(float(r['coverage'])for r in a)>=.95
out=[]
for n in set(r['run']for r in a):
 b=[r for r in a if r['run']==n]
 assert len(b)==5 and len({(r['N'],r['start'],r['end'])for r in b})==1
 assert max(abs(float(r['past_delta_mm']))for r in b if r['past_delta_mm'])<1e-5
for i in rows('interaction'):
 def score(m):return median(float(v[i['metric']])for v in a if v['mode']==m and v['run'].startswith(i['layout']))
 d=(score('fixed_loop')-score('adaptive_loop'))-(score('fixed')-score('adaptive'))
 assert abs(d-float(i['interaction']))<1e-7
 out.append(dict(layout=i['layout'],metric=i['metric'],by_frontend=d,discrepancy=d-float(i['interaction'])))
assert len(out)==55
with open('data/check.csv','w')as f:
 w=csv.DictWriter(f,out[0],lineterminator='\n');w.writeheader();w.writerows(out)
for r in rows('updates'):assert float(r['history_max_mm'])==0
for r in rows('levels'):assert (abs(float(r['error']))<=float(r['limit']))==bool(int(r['passed']))
c=defaultdict(list)
for r in rows('candidates'):c[r['run'],r['family'],r['phase'],r['mode']].append(r)
for r in rows('loops'):
 b=c[r['run'],r['family'],r['phase'],r['mode']];accepted=[v for v in b if int(v['accepted'])]
 assert len(accepted)==int(r['accepted']) and sum(float(i['distance'])>2 for i in accepted)==int(r['fp'])
 assert sum(float(i['distance'])>2 for i in b)==int(r['negative'])
 assert sum(1<float(i['distance'])<=2 for i in b)==int(r['gray'])
for r in rows('stress'):
 if r['sub']!='both':continue
 fam=['slow+','slow-','drift+','drift-']if r['family']=='drift'else [r['family']]
 b=[a for a in rows('loops')if a['family']in fam and r['mode']==a['mode']]
 for k in ['negative','fp','gray','bad','candidates']:assert sum(int(i[k])for i in b)==int(r[k])
print(len(a),min(float(r['coverage'])for r in a),len(out),len(rows('candidates')))
