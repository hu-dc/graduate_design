from eval_k import *
from summary import *
def run(n):
 q,T,p=get(n)
 y=np.load(D/'formal'/n/'paths.npz')
 u=R/'week21i';m='ciFsplitwalkhighplanefastvertical-audit'
 ts,x,z,_=sample(n,u/'outputs'/m/n,u/'graph'/n/'adapt')
 Hpath=R/'week21h/outputs/ciFsplitwalkhighplanefastspect-audit'/n
 t,hx=f.scans(Hpath,f.frames(Hpath,n)[0].extrinsic)
 mask=np.isin(q,ts)&np.isin(q,t);ix=ts.searchsorted(q[mask]);A=T[mask]
 r={k:align(p[k][mask],A)for k in ['full','adapt','yawplus','frontplus','onlyvel','front']}
 r.update(ig=align(z[ix],A),hb=align(hx[t.searchsorted(q[mask])],A))
 return [dict(a,coverage=mask.mean())for a in score(n,q[mask],A,r)]
if __name__=='__main__':
 with ProcessPoolExecutor(4) as pool:r=sum(pool.map(run,ns[2:]),[])
 save(K/'data/strong.csv',r)
 for m in ['ig','hb','full','adapt','yawplus','frontplus','onlyvel']:
  a=np.array([float(x['ate'])for x in sel(r,m)]).reshape(-1,2).mean(1);y=np.array([float(x['ate'])for x in sel(r,'full')]).reshape(-1,2).mean(1)
  print(m,np.median(a),np.median(a-y),sum(a>y),max(y-a))
 print(min(x['coverage']for x in r))
