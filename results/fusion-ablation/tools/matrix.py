from fixed import *
import time
prior=read(R0/'data/front.csv');old=read(R0/'data/joint.csv')
def collect(n):
 p=Q/'fixed'/n
 for _ in range(360):
  if (p/'done').exists():break
  time.sleep(1)
 assert (p/'done').exists(),n
 legs=src(n)/'data/features'/n/'legs.csv'
 assert sha(legs)==pick(read(H0/'week24/data/inputs.csv'),run=n)['legs.csv']
 if not (p/'poses.npz').is_file():
  z,rows=be.retrieve(p/'est',legs,root(n)/'cloud.bin',0)
  save(p/'steps.csv',rows);np.savez(p/'poses.npz',**z)
 paths={};aud=[]
 for m,d in [('fixed',p),('adaptive',joint(n))]:
  z=np.load(d/'poses.npz');rows=[a for a in read(d/'steps.csv')if int(a['j'])%2==0]
  e=be.confirm(z['k'],rows,0);paths[m]=(z['t'],z['X']);paths[m+'_loop']=be.solve(z,e)
  t,x=post((p if m=='fixed'else R0/'innovation/g'/n)/'est')
  assert np.array_equal(z['t'],t) and np.allclose(x,z['X'],rtol=0,atol=1e-10)
  cmp=post(prevQ/'innovation/a'/n/'est')if m=='fixed'else (t,x)
  assert np.array_equal(t,cmp[0])
  h=np.loadtxt((p if m=='fixed'else R0/'innovation/g'/n)/'est/horizontal.csv',delimiter=',')
  audit=dict(run=n,mode=m,history_max_mm=np.linalg.norm((x-cmp[1])[:,:3,3],axis=1).max()*1000,active=int((np.linalg.norm(h[:,5:8],axis=1)>0).sum()),candidates=len(rows),edges=len(e),input_sha=sha(legs),pose_sha=sha(d/'poses.npz'))
  aud.append(audit)
 paths['residual']=post(R0/'innovation/mid'/n/'est')
 scores=assess(n,'matrix',paths);assert scores[0]['coverage']>=.95
 for a in scores:
  m=a['mode'];b=None
  if m in ('adaptive','fixed','residual'):b=pick(prior,run=n,mode={'adaptive':'g','fixed':'a','residual':'mid'}[m])
  if m=='adaptive_loop':b=pick(old,run=n,mode='guard',group='0')
  a['past_delta_mm']='' if not b else a['ate']-float(b['ate'])
  if b and m!='fixed':assert abs(a['past_delta_mm'])<1e-5
 print(n,aud[0]['history_max_mm'],[round(v['ate'],2)for v in scores],flush=True)
 return scores,aud
if __name__=='__main__':
 with ThreadPoolExecutor(3)as pool:res=list(pool.map(collect,test))
 for i,f in enumerate(['matrix','updates']):save(D/(f+'.csv'),sum([a[i]for a in res],[]))
