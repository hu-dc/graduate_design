from score import *
import math,re
checks=[];groups={};records=[];fail=[]
for r in read(D/'scores.csv'):
 n=r['run'];m=r['mode'];g=r['group'];i=r['rep']
 z=np.load(f'aligned/{n}_{g}_{m}_{i}.npz');a=z['truth'];b=z['x']
 diff=(b[:,:3,3]-b[0,:3,3])@b[0,:3,:3]@a[0,:3,:3].T-(a[:,:3,3]-a[0,:3,3])
 value=1000*math.sqrt(math.fsum((diff**2).sum(1))/len(a));err=abs(value-float(r['ate']))
 assert err<=.0001
 checks.append(dict(run=n,group=g,mode=m,rep=i,rmse=value,delta_mm=err))
 groups.setdefault((n,g,i),{})[m]=(value,float(r['ate']))
 for k,bad in [('coverage',r['valid']=='0'),('tail',float(r['tail_s'])>.5),('severe',r['severe']=='1'),('order',r['same_front']=='0'),('pending',r['drained']=='0')]:
  if bad:fail.append(dict(run=n,mode=m,rep=i,reason=k,detail=g))
for (n,g,i),values in groups.items():
 for m1,m2 in zip(list(values)[::2],list(values)[1::2]):
  a,b=values[m1];c,d=values[m2];e=abs(a-c-(b-d));assert e<=.0001
  checks.append(dict(run=n,group=g,mode=m1+'-'+m2,rep=i,rmse=a-c,delta_mm=e))
for r in read(D/'runs.csv'):
 n,m,i=r['run'],r['mode'],r['rep'];d=Q/'out'/f'{n}_{m}_{i}';s=(d/'log').read_text()
 a=re.findall('Adding loop closure edge between (\\d+) and (\\d+)',s)
 expected=[(v['i'],v['j'])for v in read(Q/'native'/d.name/'loop_edges.csv')]
 assert sorted(a)==sorted(expected)
 records.append(dict(run=n,mode=m,rep=i,logged=len(a),optimizations=s.count('FactorGraph optimization done'),optimized=int(s.rfind('FactorGraph optimization done')>s.rfind('Adding loop closure edge')),keyframes=int(getcsv(Q/'native'/d.name/'frontend_frames.csv')[:,3].sum())))
for r in read(D/'eligibility.csv'):
 if r['matched']=='0':fail.append(dict(run=r['run'],mode='on',rep=0,reason=r['reason'],detail=r['query_m']))
 if r['ours_hit']=='0':fail.append(dict(run=r['run'],mode='closed',rep=0,reason='no_confirm'if int(r['ours_queries'])else 'no_query',detail=r['query_m']))
for r in read(D/'edges.csv'):
 if r['large']=='1' or r['valid']=='0':fail.append(dict(run=r['run'],mode='on',rep=r['rep'],reason='large_or_missing',detail=r['i']+'-'+r['j']))
save(D/'crosscheck.csv',checks);save(D/'optimization.csv',records);save(D/'failures.csv',fail)
print(len(checks),max(x['delta_mm']for x in checks))
