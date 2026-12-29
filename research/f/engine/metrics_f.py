from evalcore import *
from sweep import Fmain,Ebase,choices,accepted
from metrics import rpe
from scipy.ndimage import gaussian_filter1d
import traceback
common.root_for=src
FM=Fmain+'-audit';EM=Ebase+'-audit'
archived=[r['run']for r in read(D/'ledger.csv')]
devroles=['开发','复采','单因素']
def template(n):
 if fresh(n):return js(H/'runs'/n/'run.json')
 if n in hist:return {}
 return js((prevD if n in old24 else prevE)/'runs'/n/'run.json')
def pick(n):
 if n.startswith('gentle'):
  a=[r for r in read(D/'legacy_exact.csv') if r['run']==n and r['mode']=='B'];assert len(a)==97
  return {k:np.array([int(i[k])for i in a])for k in ['ti','tj']}
 if n in hist:return None
 if fresh(n):return pairset(n) if template(n)['stops'] else None
 p=(prevD if n in old24 else prevE)/'data/match'/(n+'.npz')
 return dict(np.load(p)) if p.is_file() else None
def previous(n):
 return np.load(prevE/('data/regression/'+n+'/open.npz' if n in old68 else 'data/matrix/'+n+'/paths.npz'))
def take(n,modes):
 if fresh(n):
  q,T,c=trajectory_set(n,modes);return q,T,{k:y for (k,g),y in c.items()}
 with previous(n) as a:
  q=a['t'];T=a['truth'];paths={k:a[k]for k in a.files if k not in ['t','truth','transport','AE','A']}
  for m in modes:
   t,x,_,e=sample(n,front(n,m));ii=t.searchsorted(q).clip(0,len(t)-1)
   if not np.array_equal(t[ii],q):
    ok=t[ii]==q;assert np.mean(ok)>=.95,(n,len(t),len(q),sum(~ok));q=q[ok];T=T[ok];ii=ii[ok];paths={k:T[0]@inv(z[ok][0])@z[ok]for k,z in paths.items()}
   paths[m]=T[0]@inv(x[ii[0]])@x[ii]
  return q,T,paths
def tag(k):
 return {FM:'F','A'+Fmain:'AF',EM:'E','A'+Ebase:'AE',Ebase:'E','hybrid':'D','Cout':'C',Fmain.replace('plane',''):'tilt','A'+Fmain.replace('plane',''):'Atilt',Fmain+'notilt':'plane','A'+Fmain+'notilt':'Aplane'}.get(k,k.removeprefix(Fmain))
def details(n,q,T,paths,first=0):
 c=template(n);match=pick(n);rows=[];bands=[]
 x=T[:,0,3];xy=T[:,:2,3];ds=np.diff(xy,axis=0)
 length=np.linalg.norm(ds,axis=1).sum()
 v=np.gradient(gaussian_filter1d(xy,6,axis=0),axis=0);v/=np.maximum(1e-9,np.linalg.norm(v,axis=1)[:,None])
 mask=q<(first or 10**19);wk=c.get('weak',[])
 if wk:mask&=np.any([(x>=a)&(x<=b) for a,b in wk],0)
 mask&=np.linalg.norm(np.gradient(xy,axis=0),axis=1)>.009
 for m,Y in paths.items():
  r=score(n,tag(m),'open',q,T,Y,Y,first=first,match=match)
  err=Y[:,:2,3]-xy;rel=Y[:,:3,:3]@T[:,:3,:3].transpose(0,2,1)
  r.update(first_ns=q[0],rpe1=rpe(q,T,Y,1)[0],rpe10=rpe(q,T,Y,10)[0],length=length,drift=np.linalg.norm(Y[-1,:3,3]-T[-1,:3,3])/length,axial=norm(np.sum(err[mask]*v[mask],axis=1)),lateral=norm(np.cross(err[mask],v[mask])),heading=norm(np.rad2deg(np.arctan2(rel[mask,1,0],rel[mask,0,0]))),weak_frames=int(mask.sum()),designated=int(bool(wk)))
  if match is not None:
   ti,tj=match['ti'],match['tj'];i=q.searchsorted(ti).clip(0,len(q)-1);j=q.searchsorted(tj).clip(0,len(q)-1)
   for idx,ts in [(i,ti),(j,tj)]:idx-=(idx>0)&(abs(q[idx-1]-ts)<abs(q[idx]-ts))
   ok=(abs(q[i]-ti)<=100)&(abs(q[j]-tj)<=100);i=i[ok];j=j[ok];assert len(i)==r['pairs']
   dz=Y[:,2,3]-T[:,2,3]
   for u,w in zip(i,j):bands.append(dict(run=n,mode=r['mode'],x=x[u],y=xy[u,1],ti=q[u],tj=q[w],out=dz[u],back=dz[w],error=dz[u]-dz[w]))
   if len(i)>2:r['trend']=np.polyfit(x[i],dz[i]-dz[j],1)[0]
   if c.get('segments'):
    l,h=sorted(c['segments'][0][:2]);r['oldcov']=r.pop('coverage',None)
    if 'bin' in match:
     starts=np.unique(match['bin'][ok])*.25
     a,b=sorted(abs(u-c['start'][0]) for u in (l,h))
     r['coverage']=np.clip(np.minimum(starts+.25,b)-np.maximum(starts,a),0,.25).sum()/max(1e-8,b-a)
  rows.append(r)
 return rows,bands
def compute(n,allm=None,folder='check'):
 out=D/folder/n;out.mkdir(exist_ok=True,parents=True)
 if (out/'done.json').exists():return
 modes=(['B','A','hybrid',EM,'A'+Ebase]+list(choices(n)) if fresh(n) else [FM])if allm is None else allm
 q,T,paths=take(n,modes)
 rows,bands=details(n,q,T,paths)
 save(out/'open.csv',rows)
 if bands:save(out/'pairs.csv',bands)
 if fresh(n):
  parts,sp=terrain(n,q,T,{tag(k):v for k,v in paths.items()});save(out/'height.csv',parts);save(out/'spans.csv',sp)
 numeric=[cvalid(n,front(n,k))for k in modes if k==FM]
 if numeric:save(out/'numeric.csv',numeric)
 dump(out/'done.json',dict(run=n,count=len(rows),scans=len(q)))
 print(n,[(r['mode'],round(1000*r['z'],2),round(1000*r.get('revisit',0),2))for r in rows][:8],flush=True)
if __name__=='__main__':
 import time
 while True:
  for n in archived+accepted(devroles):
   out=D/'check'/n
   if (out/'done.json').exists()or not (front(n,FM)/'done.json').exists():continue
   if fresh(n)and not ((O/(n+'.npz')).exists()and all((front(n,m)/'done.json').exists()for m in choices(n))):continue
   try:compute(n)
   except Exception:traceback.print_exc();sys.exit(1)
  if len(list((D/'check').glob('*/done.json')))==112:break
  time.sleep(30)
