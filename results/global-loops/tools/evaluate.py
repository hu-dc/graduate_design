from common import *
from replay import sha
from scipy.optimize import linear_sum_assignment
def audit(n):
 row=pick(read(R0/'data/inputs.csv'),run=n)
 a=dict(run=n,source='replay' if n in ring else 'cache')
 for k in ('cloud.bin','imu.bin','reference.npz'):
  a[k]=sha(root(n)/k);assert a[k]==row[k]
 d=(F if n in hold else src(n))/'data/features'/n
 for f in ('legs.csv','observations_l1.bin'):a[f]=sha(d/f)
 a['poses']=sha(joint(n)/'poses.npz')
 return a
def confirm(n,z,phase,family,rows):
 k=z['k'];s=[a for a in rows if a['family']==family and int(a['j'])%2==phase]
 edges=be.confirm(k,s,phase);chosen={j for i,j,v in edges}
 delays={};past=[]
 for a in s:
  i,j=int(a['i']),int(a['j']);v=np.array([a['dx'],a['dy']],float)
  assert k[j]-k[i]>=29.999999
  if not int(a['icp'])or float(a['sep'])>1.1 or np.linalg.norm(v)>2.5:continue
  for b,l,u in past[-3:]:
   if 0<k[j]-k[l]<4 and np.linalg.norm(v-u)<.24 and -1.15<=k[b]-k[i]<5:
    delays.setdefault(j,0);delays.setdefault(l,k[j]-k[l])
  past.append((i,j,v))
 assert set(delays)==chosen
 gt,h=at(*ref(n),k,.07);hits=0;labels=[];pairs=[];trace=[]
 if n in primary:labels=[[float(a[w])*1e-9 for w in ('hist_ns','query_ns')]for a in read(M/'data'/(n+'_positive.csv'))]
 if n in new:labels=[[float(a[w])for w in ('hist','query')]for a in read(I/n/'labels.csv')]
 if labels:assert min(b-a for a,b in labels)>=29.99999
 for a in s:
  i,j=int(a['i']),int(a['j']);yes=j in chosen;valid=h[i] and h[j];dist=ds=angle='';flag=fp=gray=neg=0
  if valid:
   dist=np.linalg.norm(gt[i,:3,3]-gt[j,:3,3]);neg=int(dist>2);gray=int(1<dist<=2)
   x=z['x'];y=x[j].copy();y[:2,3]+=np.array([a['dx'],a['dy']],float)
   err=np.linalg.inv(gt[j])@gt[i]@np.linalg.inv(x[i])@y
   ds=np.linalg.norm(err[:3,3]);angle=np.degrees(Rot.from_matrix(err[:3,:3]).magnitude())
   flag=int(yes and (ds>.5 or angle>10));fp=int(yes and neg)
   if yes:pairs.append([k[i],k[j]])
  trace.append(dict(run=n,phase=phase,family=family,i=i,j=j,hist=k[i],query=k[j],accepted=int(yes),delay=delays.get(j,''),distance=dist,ds=ds,angle=angle,bad=flag,fp=fp,negative=neg,gray=gray,missing=int(yes and not valid)))
 if pairs and labels:
  c=np.max(abs(np.array(pairs)[:,None]-np.array(labels)),axis=2);ii,jj=linear_sum_assignment(np.where(c<=1.100001,c,1e4));hits=sum(c[ii,jj]<=1.100001)
 b=dict(run=n,phase=phase,family=family,budget=len(k[phase::2]),candidates=len(s),accepted=len(edges),rejected=len(s)-len(edges),lag=sum(v>0 for v in delays.values()),max_lag=max(delays.values(),default=0),positive=len(labels)if labels else '',hits=hits if labels else '',**{u:sum(a[u]for a in trace)for u in ('bad','missing','negative','gray','fp')})
 if n not in ring:
  prev=pick(old,run=n,family=family,phase=phase,mode='guard')
  for u in ('accepted','budget','candidates','lag','bad','missing','negative','gray','fp','positive','hits'):
   assert int(b[u]or 0)==int(prev[u])+(int(prev['missing'])if u=='accepted'else 0),(n,u,b,prev)
 return edges,b,trace
def carto(n,m,d):
 a=np.loadtxt(d/'nodes.txt');e=np.loadtxt(d/'edges.txt');v=np.loadtxt(d/'local.txt');r=mat(e[:,3:])
 assert np.all(a[:,0]==np.arange(len(a)))
 t,x=ref(n);g,h=at(t,x@np.linalg.inv(bodyE),a[:,1],.07);inter=remote=valid=bad=0
 for sub in np.unique(e[:,0]):
  i=np.where((e[:,0]==sub)&(e[:,2]==0))[0];j=np.where((e[:,0]==sub)&(e[:,2]==1))[0]
  if not len(j):continue
  ids=e[i,1].astype(int);u=e[j,1].astype(int)
  k=i[np.abs(a[ids,None,1]-a[u,1]).argmin(0)];w=e[k,1].astype(int)
  far=np.maximum(a[ids,1].min()-a[u,1],a[u,1]-a[ids,1].max())>=30
  z=np.linalg.inv(g[u])@g[w]@np.linalg.inv(r[k])@r[j];ok=far&h[u]&h[w]
  inter+=len(j);remote+=sum(far);valid+=sum(ok);bad+=sum(ok&((np.linalg.norm(z[:,:3,3],axis=1)>.5)|(np.rad2deg(Rot.from_matrix(z[:,:3,:3]).magnitude())>10)))
 if m=='off':assert inter==0
 if n in ring:
  oldrow=pick(read(R0/'data/edges.csv'),run=n,mode=m)
  assert int(oldrow['remote'])==remote and int(oldrow['inter'])==inter
 native.append(dict(run=n,mode=m,nodes=len(a),native='',inter=inter,remote=remote,valid=valid,large_proxy=bad,bad='',graph_sha=sha(d/'edges.txt')))
 tr=mat(v[:,1:])@bodyE;delta,mask=at(a[:,1],mat(a[:,9:16])@np.linalg.inv(mat(a[:,2:9])),v[:,0],.5)
 return (v[:,0],tr),(v[mask,0],(delta@tr)[mask])
def evaluate(n):
 z=np.load(joint(n)/'poses.npz');f=joint(n)/'steps.csv';rows=read(f)if f.exists()else []
 paths={'open':(z['t'],z['X'])}
 for phase in (0,1):
  for family in (['natural','alias','drift+','drift-','slow+','slow-']if n in hard else ['primary']):
   edges,b,trace=confirm(n,z,phase,family,rows);counts.append(b);details.extend(trace)
   if family=='primary' and phase==0:paths['closed']=be.solve(z,edges)
 if n in hard:return
 if n in test:
  for m in paths:
   r=assess(n,'check',{m:paths[m]})[0];a=pick(integrated,run=n,mode=m)
   assert abs(r['ate']-float(a['ate']))<1e-6
 d=(prevQ if n in ring else P)/'benchmark/kiss'/n;y=np.load(d/'poses.npz')
 paths.update(kisslocal=(y['t'],y['local']),kiss=(y['t'],y['final']))
 j=json.loads((d/'done.json').read_text());cnt=len(j['edges'])
 refrow=pick(read((prevQ if n in ring else P)/'data/native.csv'),run=n)
 assert cnt==int(refrow.get('edges',refrow.get('native')))
 native.append(dict(run=n,mode='kiss',nodes=j['nodes'],native=cnt,inter='',remote=refrow.get('long',0),valid=refrow.get('valid',0),large_proxy='',bad=refrow.get('bad',0),graph_sha=sha(d/'graph.g2o')))
 basepath=(prevQ if n in ring else O0 if n in primary else P)/'benchmark'
 for m in (['carto','off','high'] if n in ring else ['carto','off'] if n in primary else ['carto']):
  c=(R0/'benchmark'/m if n in ring and m!='carto'else basepath/('carto_off'if m=='off'else m))/n
  local,paths[m]=carto(n,m,c)
  if m=='carto':paths['local']=local
  else:assert np.allclose(local[0],paths['local'][0]) and np.allclose(local[1],paths['local'][1],atol=1e-6)
 a=assess(n,'global',paths);assert a[0]['coverage']>=.95
 for r in a:
  t,x=paths[r['mode']];r['sha']=hashlib.sha256(t.tobytes()+x.tobytes()).hexdigest()
 scores.extend(a);print(n,[(b['mode'],round(b['ate'],2))for b in a],flush=True)
if __name__=='__main__':
 counts=[];details=[];native=[];scores=[];inputs=[]
 old=read(R0/'data/loops.csv');integrated=read(W/'data/integrated.csv')
 for n in test+ring+hard:inputs.append(audit(n));evaluate(n)
 for f,rows in [('inputs',inputs),('scores',scores),('trace',details),('counts',counts),('native',native)]:save(D/(f+'.csv'),rows)
