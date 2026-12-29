"""Causal place recognition. This file consumes only keyframes, never labels."""
from base import *
from register import Submaps,align,initialize
from detector import Detector,result_fields
from scan_context import Database,descriptor
from keyframes import inv,errors,rz
from graph_io import build
from graphs import solve
from common import write_edges
from scipy.spatial import cKDTree
from itertools import combinations
from time import perf_counter as clock
import resource
def shape(f):
 # Orientation in the local odometry frame, common origins removed.
 x=f.cloud@f.lidar[:3,:3].T
 x=x[(np.linalg.norm(x,axis=1)<14)&(abs(x[:,2])<4)]
 a=np.zeros((24,24),np.float32);ij=np.clip(np.floor(x[:,:2]+12).astype(int),0,23)
 np.maximum.at(a,(ij[:,0],ij[:,1]),np.clip(x[:,2]+1,.08,4))
 # Triangle side signatures on occupied sectors with greatest range.
 y=f.cloud@f.level.T;s=np.floor(np.arctan2(y[:,1],y[:,0])*6/np.pi).astype(int)
 v=np.linalg.norm(y[:,:2],axis=1);ix=[np.argmax(v*(s==k)) for k in np.unique(s)]
 tri=np.zeros(512,np.float32)
 if len(ix)>2:
  d=y[ix][np.array(list(combinations(range(len(ix)),3)))]
  c=np.sort(np.linalg.norm(d-np.roll(d,1,axis=1),axis=2),axis=1)
  tri[np.clip(np.floor(c/1.5),0,7).astype(int)@np.array([64,8,1])]=1.
 return np.r_[a.ravel()/max(1e-8,np.linalg.norm(a)),tri/max(1e-8,np.linalg.norm(tri))]
def yaw4(A,U,pts,ref):
 # Restricted ICP about the leveled vertical, keep full translation.
 B=A.copy();h=U[:,2];tree=cKDTree(ref)
 for _ in range(6):
  v=pts@B[:3,:3].T;x=v+B[:3,3];d,l=tree.query(x);ok=d<.32
  if ok.sum()<50:return None
  y=ref[l[ok]]-x[ok];omega=np.cross(h,v[ok]);a=omega-omega.mean(0)
  delta=np.sum(a*y)/max(1e-8,np.sum(a*a))
  B[:3,:3]=U@rz(delta)@U.T@B[:3,:3];B[:3,3]+=(y-delta*omega).mean(0)
 return B
def find(p,n,diag=False,seq=3,variant='dual'):
 fs=frames(p,n,False);cfg=js(W/'configs/loop_w18.json');det=Detector(fs,cfg);db=det.db;mp=det.maps
 records=[];edges=[];pos=np.array([f.lidar[:3,3] for f in fs]);arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(pos,axis=0),axis=1))]
 shapehist=[];chain=[];prev=-1
 for j,f in enumerate(fs):
  tick=clock();desc=descriptor(f,20,60,20.,True);code=shape(f);end=clock()
  raw=db.query(f,desc);polar=[db.indices[k] for k,*_ in raw];ids=np.array(polar,dtype=int);shapehist.append(code)
  row=dict(q=j,polar=polar,dual=[],triangle=[],selected=[],candidates=[],calls=0,points=0)
  if len(ids):
   m=np.stack([shapehist[i]for i in ids]);cart=m[:,:576]@code[:576];tri=m[:,576:]@code[576:]
   d=np.linalg.norm(pos[ids]-pos[j],axis=1);v=np.array([a[1] for a in raw]);rank=.5*v+.5*(1-cart)+.45*d/(d+1)
   row['dual']=ids[np.argsort(rank)].tolist();row['triangle']=ids[np.argsort(1-tri+.18*d/(d+2))].tolist()
  db.insert(f,desc,j)
  search=clock()
  def reg(src,dst,A):
   row['calls']+=1;row['points']+=len(src.points)+len(dst.points)
   return align(src,dst,A,'gicp',1.,26)
  # Route same-orientation revisits through the original multistart and consensus tests.
  while det.nearby and (f.ns-det.nearby[0][0])*1e-9>cfg['gates']['neighbor_s']:det.nearby.popleft()
  similar_ids=[i for i in polar if np.trace(fs[i].lidar[:3,:3].T@f.lidar[:3,:3])>2.4 and np.linalg.norm(pos[i]-pos[j])<2.8]
  same_pool=[]
  for i in similar_ids:
   if raw[polar.index(i)][1]<.20 and not any(abs(fs[i].ns-fs[k].ns)<2.e9 for k in same_pool):same_pool.append(i)
  chosen=(same_pool+ [i for i in row[variant] if i not in same_pool])[:3]
  row['chosen']=chosen
  for i in chosen:
   if i in same_pool:
    _,score,heading,cols=raw[polar.index(i)]
    row['selected'].append(i)
    rr,ob=det.register(i,j,score,heading,cols);row['candidates'].append(rr)
    row['calls']+=1+int('alt' in rr)+int(rr.get('cycle')is not None)
    row['points']+=len(mp.cloud(j,1,j).points)+len(mp.cloud(i,5,min(j-1,i+2)).points)
    if rr['level']=='LC-A' and rr['odom_delta']<1.85 and ob.rmse<.165 and ob.plane_rmse<.065 and rr['gicp']['geometry_ratio']>.013:
     rr['quality']=float(ob.rank_score+.05*score);rr['_obj']=ob
    elif rr['level']=='LC-A':rr.update(level='LC-C',reason='repeat_guard')
    continue
   if np.trace(fs[i].lidar[:3,:3].T@f.lidar[:3,:3])>2.4:continue
   dist=np.linalg.norm(pos[i]-pos[j])
   if dist>1.25:continue
   k=polar.index(i);_,score,heading,cols=raw[k];row['selected'].append(i)
   h=fs[i];src=mp.cloud(j,1,j);dst=mp.cloud(i,5,min(j-1,i+2));A=inv(h.lidar)@f.lidar
   a=reg(src,dst,A);r=dict(i=i,j=j,descriptor=score,columns=cols,heading=heading,dist=dist,reason='registration',level='LC-C')
   row['candidates'].append(r)
   if a is None:continue
   dx,da=errors(A,a.matrix);r.update(odom_delta=dx,odom_angle=da,gicp=result_fields(a))
   if diag:
    for tag,theta in [('scan',heading),('back',np.pi)]:
     test=reg(src,dst,initialize(h,f,theta,'combined'))
     if test:r[tag]=[test.rmse,*errors(A,test.matrix)]
    B=yaw4(A,h.level.T,src.points,dst.points)
    if B is not None:r['restricted']=B.tolist()
   # Repetitive aisles: demand a coherent neighborhood, not a lone high-ranked alias.
   similar=np.trace(A[:3,:3])>2.4
   if not similar and sum(np.linalg.norm(pos[h]-pos[j])<1.8 for h in row[variant][:3])<3:
    r['reason']='sparse_neighborhood';continue
   if dx>(1.15 if similar else .22) or da>min(4,cfg['gates']['max_odom_angle']) or np.linalg.norm(a.matrix[:3,3])>.83:r['reason']='odometry';continue
   if a.count<100 or a.overlap<.48 or a.rmse>.205 or a.plane_rmse>.11:r['reason']='geometry';continue
   if a.observability()[2][0]<(2 if similar else 4):r['reason']='unobservable';continue
   b=reg(dst,src,inv(a.matrix))
   if not b:continue
   r['cycle']=errors(inv(a.matrix),b.matrix)
   if r['cycle'][0]>.16 or r['cycle'][1]>3:r['reason']='inverse';continue
   if r['gicp']['geometry_ratio']<.012:
    perturb=A.copy();perturb[:3,3]+=.83*a.observability()[-1][:,0]
    alt=reg(src,dst,perturb)
    if alt and abs(a.rank_score-alt.rank_score)<.014 and errors(alt.matrix,a.matrix)[0]>.44:r['reason']='ambiguity';continue
   corr=h.lidar@a.matrix@inv(f.lidar)
   cnt=[set(),set()]
   for l,b,P in chain:
    if l>=j or j-l>8:continue
    dx,da=errors(P@f.lidar,corr@f.lidar)
    if dx>(.25 if similar else .18) or da>3:continue
    for z,sign in enumerate([1,-1]):
     if abs(arc[j]-arc[l]-sign*(arc[i]-arc[b]))<.64:cnt[z].add(l)
   chain.append((j,i,corr));r['sequence']=[1+len(z) for z in cnt];r['reason']='pending'
   if max(r['sequence'])<seq:continue
   r.update(reason='accepted',level='LC-A');r['quality']=float(a.rank_score+.05*dist)
   r['_obj']=a
  strong=[r for r in row['candidates'] if '_obj' in r]
  strong.sort(key=lambda r:r['quality'])
  for k,r in enumerate(strong):
   ob=r.pop('_obj')
   if k:continue
   if any(abs(fs[r['i']].ns-fs[z['i']].ns)>8e9 and z['quality']-r['quality']<.014 and np.linalg.norm(pos[r['i']]-pos[z['i']])>1.8 for z in strong[1:]):
    r.update(reason='alias',level='LC-C');continue
   edges.append(det.edge(r['i'],j,r,ob))
  row.update(desc_ms=(end-tick)*1e3,retrieval_ms=(search-end)*1e3,verify_ms=(clock()-search)*1e3,total_ms=(clock()-tick)*1e3)
  records.append(row)
 return fs,records,edges
def graph(p,n,out,diag=False,seq=3,variant='dual'):
 if (out/'timing.json').is_file():return
 out.mkdir(exist_ok=True,parents=True);tick=clock()
 fs,rec,edges=find(p,n,diag,seq,variant);mid=clock();cfg=js(W/'configs/graph_final.json')
 g,_=build(fs,edges,cfg,weight=cfg['main_weight'],robust=True);solve(out,g)
 cost=clock()-mid;write_edges(out/'candidates.jsonl',edges)
 (out/'detector.json').write_text(json.dumps(rec,default=lambda x:x.item(),allow_nan=False))
 dump(out/'timing.json',dict(kf=len(fs),edges=len(edges),calls=sum(r['calls']for r in rec),detect=mid-tick,graph=cost,p95=np.percentile([r['total_ms']for r in rec],95),peak=resource.getrusage(resource.RUSAGE_SELF).ru_maxrss,input=sha(p/'keyframes/keyframes.csv')))
