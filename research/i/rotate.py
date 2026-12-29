from graph_h import *
old=R/'week21h'
hh='ciFsplitwalkhighplanefastspect-audit'
def test(n,fixed=True):
 d=(old if fixed else Z)/'graph'/n;p=old/'outputs'/hh/n if fixed else dest(n,G)
 fs=frames(p,n);cfg=js(W/'configs/graph_final.json')
 use=list(common.edges(d/'gate/candidates.jsonl'))
 base,_=build(fs,use,cfg,weight=cfg['main_weight'],robust=True)
 assert base==(d/'gate/graph_input.txt').read_text()
 lab=getlab(n,p);ref=getlab(n,O/'B'/n)
 y=np.load(D/'formal'/n/'paths.npz');q=y['t'];T=y['truth'];result=[]
 for key in (['gravity100','gravity10000','adapt']if fixed else ['adapt']):
  g=Z/('fixed' if fixed else 'graph')/n/key
  _,factors=build(fs,use,cfg,weight=cfg['main_weight'],robust=True)
  up=f.up(p)
  for z in factors:
   if z.kind!='O':continue
   u=fs[z.j].lidar[:3,:3].T@up
   yaw=np.outer(u,u);tilt=np.eye(3)-yaw
   length=np.linalg.norm(z.measurement[:3,3])
   a=1+min(9999.,(length/.006)**2) if key=='adapt' else int(key[7:])
   b=1+min(99.,(length/.06)**2) if key=='adapt' else 1.
   z.information[:3,:3]=z.information[0,0]*(a*tilt+b*yaw)
  text=''.join(factors[int(x.split()[1])].serialize() if x.startswith('E ')else x for x in base.splitlines(True))
  graphs.solve(g,text);dump(g/'reuse.json',dict(source=str(d/'raw')))
  counts,events,ed=evaluate(n,key,p,g,lab,ref)
  rev=[a for a in events if a['direction']=='reverse']
  t,x,z,_=sample(n,p,g);ok=np.isin(q,t);ix=t.searchsorted(q[ok]);A=T[ok]
  def ate(X):
   v=A[0]@np.linalg.inv(X[ix[0]])@X[ix]
   return 1000*np.sqrt(np.mean(np.sum((v[:,:3,3]-A[:,:3,3])**2,axis=1)))
  result.append(dict(counts[0],layout=n[:7],reverse=len(rev),detected=sum(a['direction_hit']for a in rev),coverage=ok.mean(),initial=ate(x),ate=ate(z)))
 print(n,flush=True)
 return result
def freshjob(n):
 a=joint(n)
 return a+test(n,False)
if __name__=='__main__':
 with ProcessPoolExecutor(3)as pool:save(Z/'data/fixed.csv',sum(pool.map(test,ns[2:]),[]))
 with ProcessPoolExecutor(3)as pool:save(Z/'data/backend.csv',sum(pool.map(freshjob,ns[2:]),[]))
