from prefix import *
from scipy.sparse import coo_matrix
from scipy.sparse.linalg import spsolve
import subprocess
def params(n,m):
 p=front(n,'A' if m=='C' else 'B');fs=frames(p,n);u=up(p);a=lines(n,m);edges=[]
 for k,line in enumerate(a):
  q=line.split()
  if q[0]!='E' or q[2]!='L':continue
  i,j=map(int,q[3:5]);Z=edge(q);r=lie_log(inv(Z)@inv(fs[i].lidar)@fs[j].lidar);axis=fs[j].lidar[:3,:3].T@u
  tilt=fs[j].lidar[:3,:3]@np.cross(axis,r[:3])
  edges.append((k,i,j,axis,tilt,r))
 return p,fs,u,a,edges
def modify(Q,u,mode,k):
 A=np.eye(6);P=np.outer(u,u)
 if mode=='all':A/=k
 if mode in ['tilt','cond']:A[:3,:3]+=(1/k-1)*(np.eye(3)-P)
 if mode=='z':A[3:,3:]+=(1/k-1)*P
 M=A.T@Q@A
 assert np.linalg.eigvalsh(M).min()>0 and np.allclose(M,M.T)
 if mode in ['tilt','cond']:assert np.allclose(M[:3,:3]@u,Q[:3,:3]@u) and np.array_equal(M[3:,3:],Q[3:,3:])
 return M
def test():
 a=np.array([1,2,3])/np.sqrt(14);b=np.cross(a,[0,1,0]);b/=np.linalg.norm(b)
 M=modify(np.eye(6),a,'tilt',4)
 assert abs(b@M[:3,:3]@b-1/16)<1e-10
 calset=bump[:2]+['F01','F04']
 assert set(calset)==set(['w18_b03_t1','w18_b03_t2','F01','F04'])
 theta=[np.linalg.norm(e[4]) for n in calset for m in 'CD' for e in params(n,m)[4]]
 dump(C/'graph_control.json',dict(cal=calset,N=len(theta),p95=np.percentile(theta,95),unit='radian',axis_test=True,vertical_rise_4dof=True))
def hard(out,fs,u,ls):
 # Exact 4-variable state per node, anchor fixed. Sparse GN, identical whitened SE3 residuals, block Huber.
 rows=[l.split() for l in ls if l.startswith('E ')];X=np.array([f.lidar for f in fs]);N=len(fs)
 i,j=np.array([[int(q[3]),int(q[4])] for q in rows]).T;Z=np.linalg.inv([edge(q) for q in rows]);W=np.linalg.cholesky(np.array([q[13:] for q in rows],float).reshape(-1,6,6)).transpose(0,2,1)
 k=np.array([float(q[5]) or 1e20 for q in rows])
 def pose4(a,B):
  res=B.copy();res[:,:3,:3]=Rotation.from_rotvec(a[:,3:]*u).as_matrix()@B[:,:3,:3];res[:,:3,3]+=a[:,:3];return res
 def err(l,r):
  A=pose4(l,X[i]);B=pose4(r,X[j]);E=Z@np.linalg.inv(A)@B;v=Rotation.from_matrix(E[:,:3,:3]).as_rotvec();t=E[:,:3,3];theta=np.maximum(np.linalg.norm(v,axis=1),.0001);c=(1-.5*theta/np.tan(.5*theta))/theta**2
  cross=np.cross(v,t);x=np.c_[v,t-.5*cross+c[:,None]*np.cross(v,cross)]
  return np.einsum('nij,nj->ni',W,x)
 a=np.zeros((N,4))
 for it in range(25):
  l,r=a[i],a[j];z=err(l,r);w=np.sqrt(np.minimum(1,k/np.maximum(1e-12,np.linalg.norm(z,axis=1))))[:,None]
  if np.max(abs(z))<1e-9:break
  J=np.stack([(f-z)*w/1e-6 for h in (0,1) for d in np.eye(4)*1e-6 for f in [err(l+d,r) if h==0 else err(l,r+d)]],axis=2)
  col=(np.stack([i,j],axis=1)[:,:,None]*4+np.arange(4)).reshape(-1,8)
  mat=coo_matrix((J.ravel(),(np.repeat(np.arange(z.size),8),np.repeat(col,6,axis=0).ravel())),shape=(z.size,4*N)).tocsr()[:,4:]
  dx=spsolve(mat.T@mat,-mat.T@(w*z).ravel());a[1:]+=dx.reshape(-1,4)
  if abs(dx).max()<1e-7:break
 Y=pose4(a,X);assert np.max(abs((Y[:,:3,:3]-X[:,:3,:3]).transpose(0,2,1)@u))<1e-9
 out.mkdir(exist_ok=True,parents=True)
 with (out/'trajectory.csv').open('w') as f:
  f.write('id,epoch,stamp_ns,x,y,z,qx,qy,qz,qw\n')
  for frame,x in zip(fs,Y):f.write(f'{frame.id},{frame.epoch},{frame.ns},'+native_pose(x).replace(' ',',')+'\n')
 return it
def plane(f,u):
 x=f.filtered(2.4);v=f.lidar[:3,:3].T@u;z=x@v;x=x[(z<-.20)&(z>-.72)]
 if len(x)<22:return
 for _ in range(3):
  p=x.mean(0);a=np.linalg.eigh(np.cov(x.T))[1][:,0];a*=np.sign(a@v);d=-p@a;dev=x@a+d
  if abs(a@v)<.99 or d<.22 or d>.68:return
  x=x[abs(dev)<.025]
  if len(x)<22:return
 if np.std(dev)>.014:return
 return f.lidar[:3,:3]@a,a,d,len(x),np.std(dev)
def auxiliary(n,fs,u,ground=False):
 rows=[];anchor=None
 imu=np.fromfile(inp(n)/'imu.bin',dtype=[('t','i8'),('v','6f8')])
 for f in fs:
  if ground:
   p=plane(f,u);t=f.lidar[:3,3]
   if p is None:anchor=None;continue
   b,v,d,_,_=p
   if anchor is None or np.linalg.norm(t-prev)>.95 or b@normal<np.cos(np.deg2rad(1.2)) or abs(normal@t-anchor-d)>.04:
    normal=b;anchor=b@t-d;prev=t;continue
   prev=t;rows.append([f.id,*normal,*v,.035,anchor+d,.08])
  else:
   lo,hi=imu['t'].searchsorted([f.ns-300000000,f.ns]);x=imu['v'][lo:hi]
   if len(x)<45 or np.max(np.linalg.norm(x[:,:3],axis=1))>.12 or np.linalg.norm(x[:,3:].std(0))>.28:continue
   v=x[:,3:].mean(0);mag=np.linalg.norm(v);v=f.extrinsic[:3,:3].T@v/mag
   if abs(mag-9.81)<.15 and u@f.lidar[:3,:3]@v>.999:rows.append([f.id,*u,*v,.035,0,0])
 return rows
def aux(out,ls,rows):
 out.mkdir(exist_ok=True,parents=True);np.savetxt(out/'prior.txt',np.array(rows).reshape(-1,10),fmt=['%d']+['%.17g']*9)
 os.environ['AUX']=str(out/'prior.txt');(out/'graph_input.txt').write_text('\n'.join(ls)+'\n')
 subprocess.run([str(H/'release/aux'),'incremental',*[str(out/k) for k in ['graph_input.txt','trajectory.csv','updates.csv','cost.csv']],'2.5','25'],check=True,stdout=subprocess.DEVNULL)
def back(arg):
 n,m=arg;p,fs,u,ls,edges=params(n,m);th=js(C/'graph_control.json')['p95'];logs=[]
 for mode in ['all','tilt','z','cond','cap','hard','gravity']+(['ground'] if m=='D' and n in runs[:4]+single else []):
  s=time.monotonic();out=O/'backend'/n/m/mode;v=ls.copy();marks=[];count=0
  for l,(k,i,j,axis,tilt,r) in enumerate(edges):
   q=v[k].split();Q=np.array(q[13:],float).reshape(6,6);scale=2.
   if mode=='cond':
    neighbors=[a for a in edges[:l] if fs[j].ns-fs[a[2]].ns<20e9 and abs(fs[i].ns-fs[a[1]].ns)<20e9]
    scale=1.
    if np.linalg.norm(tilt)>th and neighbors and np.linalg.norm(np.median([a[4] for a in neighbors],axis=0)-tilt)>th:scale=4 if np.linalg.norm(tilt)>2*th else 2
   if mode=='cap':
    count=1 if not l or fs[j].ns-fs[edges[l-1][2]].ns>7e9 else count+1
    scale=1 if count==1 else np.sqrt(count*(count-1))
   if scale>1:marks.append(j)
   M=modify(Q,axis,'all' if mode=='cap' else mode,scale)
   v[k]=' '.join(q[:13]+list(map(str,M.ravel())))
  count=0
  if mode=='hard':count=hard(out,fs,u,ls)
  elif mode in ('gravity','ground'):
   rows=auxiliary(n,fs,u,mode=='ground');count=len(rows)
   aux(out,[l for l in ls if not(mode=='ground' and l.startswith('E ') and l.split()[2]=='L')],rows)
  else:solve(out,'\n'.join(v)+'\n')
  logs.append(dict(run=n,mode=m,backend=mode,N=count,changed=len(marks) if mode not in ['gravity','ground','hard'] else '',nodes=marks if mode=='cond' else '',elapsed=time.monotonic()-s))
 print(n,m,flush=True);return logs
if __name__=='__main__':
 test()
 with ProcessPoolExecutor(4) as pool:save('backend_runtime.csv',sum(pool.map(back,[(n,m) for n in gdiag for m in 'CD']),[]))
