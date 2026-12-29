"""Uses only causal native keyframes and the detector output."""
from base import *
from common import pose,inv
from register import Submaps,align
from keyframes import errors
import time
from scipy.spatial.transform import Rotation
def matrix(e):return pose(e['relative_translation'],e['relative_quaternion'])
def validate(fs,es,multi=True):
 mp=Submaps(fs,js(W/'configs/loop_w18.json')['registration']);evidence=[];history=[]
 for e in es:
  if not e['accepted']:continue
  start=time.perf_counter();i,j=e['history_index'],e['query_index'];a,b=fs[i],fs[j];Z=matrix(e);A=inv(a.lidar)@b.lidar
  corr=a.lidar@Z@inv(b.lidar);same=np.trace(A[:3,:3])>2.4
  dx,da=errors(A,Z);near=[(h,k,P)for h,k,P in history if 0<b.ns-fs[k].ns<=10e9 and h!=i]
  def compatible(P,Q):
   d,r=errors(P@b.lidar,Q@b.lidar);return d<=.19 and r<=2.5
  chosen=[corr];qs=set();hs=set()
  for h,k,P in reversed(near):
   if k not in qs and h not in hs and all(compatible(P,Q)for Q in chosen):
    qs.add(k);hs.add(h);chosen.append(P)
  item=dict(i=i,j=j,same=int(same),dx=dx,da=da,pcm=len(chosen),multi=True,independent=True,calls=0,delay=(b.ns-min([fs[k].ns for k in qs]+[b.ns]))*1e-9)
  if same and multi:
   src=mp.cloud(j,1,j);ref=mp.cloud(i,5,min(j-1,i+2));solo=mp.cloud(i,1,i)
   H=np.array(e['information_matrix_6x6']);v=np.linalg.eigh(H[:3,:3])[1][:,0];solutions=[]
   for key,dst,step in [('single',solo,0.),('plus',ref,.8),('minus',ref,-.8)]:
    U=Z.copy();U[:3,3]+=v*step
    alt=align(src,dst,U,'gicp',1.,26);item['calls']+=1
    if not alt:
     if key=='single':item['independent']=False
     continue
    shift,rot=errors(Z,alt.matrix)
    item.update({key+'_m':shift,key+'_deg':rot,key+'_rmse':alt.rmse})
    if key=='single':item['independent']=shift<.16 and rot<3 and alt.overlap>=.35 and alt.rmse<.22
    elif shift>.38 and alt.rmse<.175 and alt.overlap>.48:item['multi']=False
  if dx<1.85 and da<6:history.append((i,j,corr))
  item.update(ms=(time.perf_counter()-start)*1000);evidence.append(item)
 return evidence
def keep(a,v):
 if v=='original':return True
 if a['da']>=6 or a['dx']>=1.85:return False
 if v=='multi':return a['multi']
 if v=='independent':return a['independent']
 if v in ('one','three','five'):return a['pcm']>={'one':1,'three':3,'five':5}[v]
 if not a['same']:return True
 return (a['multi'] or v=='no_multi')and(a['independent'] or v=='no_single')and(a['pcm']>=3 or v=='no_pcm')
