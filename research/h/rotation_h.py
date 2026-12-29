from graph_h import *
def test(n):
 d=Z/'graph'/n;p=dest(n,G);fs=frames(p,n)
 cfg=js(W/'configs/graph_final.json')
 use=list(common.edges(d/'gate/candidates.jsonl'))
 base,factors=build(fs,use,cfg,weight=cfg['main_weight'],robust=True)
 assert base==(d/'gate/graph_input.txt').read_text()
 lab=getlab(n,p);ref=getlab(n,O/'B'/n)
 y=np.load(D/'formal'/n/'paths.npz');q=y['t'];T=y['truth'];result=[]
 for mult in [100,10000]:
  key='rot'+str(mult);g=d/key
  _,factors=build(fs,use,cfg,weight=cfg['main_weight'],robust=True)
  for z in factors:
   if z.kind=='O':z.information[:3,:3]*=mult
  text=''.join(factors[int(x.split()[1])].serialize() if x.startswith('E ')else x for x in base.splitlines(True))
  graphs.solve(g,text);dump(g/'reuse.json',dict(source=str(d/'raw')))
  counts,events,ed=evaluate(n,key,p,g,lab,ref)
  rev=[a for a in events if a['direction']=='reverse']
  t,x,z,_=sample(n,p,g);ok=np.isin(q,t);ix=t.searchsorted(q[ok]);A=T[ok]
  def ate(X):
   v=A[0]@np.linalg.inv(X[ix[0]])@X[ix]
   return 1000*np.sqrt(np.mean(np.sum((v[:,:3,3]-A[:,:3,3])**2,axis=1)))
  result.append(dict(counts[0],layout=n[:7],refused=0,reverse=len(rev),detected=sum(a['direction_hit']for a in rev),coverage=ok.mean(),initial=ate(x),ate=ate(z)))
 print(n,flush=True)
 return result
if __name__=='__main__':
 with ProcessPoolExecutor(2)as pool:save(Z/'data/rotation.csv',sum(pool.map(test,ns[2:]),[]))
