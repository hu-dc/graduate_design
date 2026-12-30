from stats import *
import hashlib
rows=[]
for r in read('inputs'):
 n=r['run']
 for m,d in [('open',Q/'release'/n),('fixed',Q/'benchmark/fixed'/n)]:
  p=d/'est/horizontal.csv';z=np.loadtxt(p,delimiter=',')
  step=np.linalg.norm(z[:,5:8],axis=1)*1000;gate=z[:,3]>0
  assert gate.any()and (m=='open'or np.all(z[gate,4]==1))
  rows.append(dict(run=n,mode=m,windows=sum(gate),active=sum(step>0),weight=z[gate,4].mean(),residual_mm=np.median(z[gate,3])*1000,step_sum_mm=step.sum(),max_vertical_mm=max(abs(z[:,8]))*1000,sha=hashlib.sha256(p.read_bytes()).hexdigest()))
save('windows',rows)
