from common import *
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
 native.append(dict(run=n,mode=m,nodes=len(a),native='',inter=inter,remote=remote,valid=valid,large_proxy=bad,bad='',graph_sha=sha(d/'edges.txt')))
 tr=mat(v[:,1:])@bodyE;delta,mask=at(a[:,1],mat(a[:,9:16])@np.linalg.inv(mat(a[:,2:9])),v[:,0],.5)
 return (v[:,0],tr),(v[mask,0],(delta@tr)[mask])
def loops(n,m,d,z):
 k=z['k'];x=z['x'];g,v=at(*ref(n),k,.07);heading=(g@np.linalg.inv(base))[:,:2,0];labels=[]
 for j in range(len(k)):
  ids=np.where((k[j]-k>=29.999999)&(heading@heading[j]<-.8)&v)[0]
  if not v[j] or not len(ids):continue
  ds=np.linalg.norm(g[ids,:3,3]-g[j,:3,3],axis=1)
  if min(ds)<=1:labels.append([k[ids[ds.argmin()]],k[j]])
 a=read(d/'edges.csv');pairs=[];bad=fp=missing=gray=0
 for r in a:
  t,u=float(r['history_s']),float(r['query_s']);i,j=k.searchsorted([t,u]);assert j%2==0 and u-t>=29.999999
  if not v[i] or not v[j]:missing+=1;continue
  y=x[j].copy();y[:2,3]+=np.array([r['dx_m'],r['dy_m']],float)
  err=np.linalg.inv(g[j])@g[i]@np.linalg.inv(x[i])@y
  ds=np.linalg.norm(err[:3,3]);ang=np.degrees(Rot.from_matrix(err[:3,:3]).magnitude());dist=np.linalg.norm(g[j,:3,3]-g[i,:3,3])
  bad+=int(ds>.5 or ang>10);fp+=dist>2;gray+=1<dist<=2;pairs.append([t,u])
  edge_list.append(dict(run=n,mode=m,history=t,query=u,distance=dist,error=ds,degrees=ang))
 hits=0
 if pairs and labels:
  c=np.max(abs(np.array(pairs)[:,None]-np.array(labels)),axis=2);i,j=linear_sum_assignment(np.where(c<=1.100001,c,1e4));hits=sum(c[i,j]<=1.100001)
 counts.append(dict(run=n,mode=m,budget=len(k[::2]),labels=len(labels),hits=hits,edges=len(a),missing=missing,bad=bad,fp=fp,gray=gray))
def run(n):
 b=Q/'benchmark';paths={}
 for m in ['fast','point','leg10']:
  d=b/m/n;assert json.loads((d/'done.json').read_text())['code']==0
  a=np.loadtxt(d/'poses.txt');x=mat(a[:,1:])
  if m=='point':x[:,:3,:3]=Rot.from_euler('z',-90,degrees=True).as_matrix()@x[:,:3,:3]
  paths[m]=(a[:,0],x@(bodyE if m=='leg10'else E))
 for m,mode,d in [('open','closed',Q/'release'/n),('fixed','fixed_loop',b/'fixed'/n)]:
  z=np.load(d/'poses.npz');paths[m]=(z['t'],z['X']);paths[mode]=(z['t'],z['final']);loops(n,mode,d,z)
 paths['local'],paths['carto']=carto(n,'carto',b/'carto'/n)
 d=b/'kiss'/n;z=np.load(d/'poses.npz');paths['kisslocal']=(z['t'],z['local']);paths['kiss']=(z['t'],z['final'])
 j=json.load((d/'done.json').open());native.append(dict(run=n,mode='kiss',nodes=j['nodes'],native=len(j['edges']),inter='',remote=0 if not j['edges']else '',valid='',large_proxy='',bad='',graph_sha=sha(d/'graph.g2o')))
 q=scans(n);g,v=at(*ref(n),q,.07);h=v.copy();ys={};mask={}
 for m,(t,x)in paths.items():
  y,ok=at(t,x,q);ys[m]=y;mask[m]=ok&v
  if mask[m].sum()/v.sum()>=.95:h&=ok
 assert h.sum()/v.sum()>=.95
 for m,y in ys.items():
  eligible=mask[m].sum()/v.sum()>=.95;keep=h if eligible else mask[m]
  a=metrics(n,m,q[keep],g[keep],y[keep])
  a.update(coverage=keep.sum()/v.sum(),individual=mask[m].sum()/v.sum(),valid=int(eligible),truth=v.mean(),sha=hashlib.sha256(paths[m][0].tobytes()+paths[m][1].tobytes()).hexdigest());scores.append(a)
  if m in ['open','closed','fixed']:
   u=g[keep][0]@np.linalg.inv(y[keep][0])@y[keep];err=np.linalg.norm((u-g[keep])[:,:3,3],axis=1)*1000
   timeline.extend(dict(run=n,mode=m,t=t-q[keep][0],error=e)for t,e in zip(q[keep],err))
 print(n,[(a['mode'],round(a['ate'],2),round(a['coverage'],3))for a in scores if a['run']==n])
if __name__=='__main__':
 scores=[];native=[];counts=[];edge_list=[];timeline=[]
 for n in sys.argv[1:]or scenes:run(n)
 for k,a in [('scores',scores),('native',native),('counts',counts),('edges',edge_list),('timeline',timeline)]:
  if a:save(D/(k+'.csv'),a)
