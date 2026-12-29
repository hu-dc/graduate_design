from backend import *
import yaml,struct
from scipy.spatial.transform import Rotation as Rot
from measure import sample
def unit(a):return a/np.maximum(np.linalg.norm(a,axis=-1,keepdims=True),1e-12)
def body(n):
 jt=[];imu=[]
 with (inp(n)/'leg_inputs.bin').open('rb') as f:
  while hd:=f.read(13):
   ns,k,m=struct.unpack('<qBI',hd);b=f.read(m)
   if k==5:
    assert m==572 and b[28:40]==b'FR_hip_joint' and b[264:268]==b'\x0c\0\0\0'
    jt.append((ns,*struct.unpack_from('<12d',b,268)))
   if k==0:imu.append((ns,*struct.unpack_from('<3d',b,m-192),*struct.unpack_from('<3d',b,m-96)))
 return np.array(jt),np.array(imu)
def gyro(imu,t):
 tm=imu[:,0];omega=imu[:,1:4];s=(tm<=t[0])&(tm>t[0]-1e9)
 b=np.median(omega[s],axis=0) if np.std(omega[s])<.035 else np.zeros(3)
 dt=np.diff(tm,prepend=tm[0])*1e-9
 arr=Rot.from_rotvec((omega-b)*np.clip(dt,0,.02)[:,None]).as_matrix()
 # prefix products in index order
 h=1
 while h<len(arr):arr[h:]=arr[:-h]@arr[h:];h*=2
 ix=np.maximum(0,tm.searchsorted(t,side='right')-1);z=arr[ix]
 return z[0].T@z,b
def calc(n):
 start=time.monotonic();p=front(n,'B');fs=frames(p,n);t,x,_,e=sample(n,p);u=up(p)
 cfg=yaml.safe_load((C/'sensors.yaml').read_text())['transforms']['T_base_lidar']
 E=np.eye(4);E[:3,:3]=np.array(cfg['rotation_row_major']).reshape(3,3);E[:3,3]=cfg['xyz_m']
 bodypose=x@inv(E);R=bodypose[:,:3,:3];r=bodypose[:,:3,3];jt,imu=body(n)
 ii=np.maximum(0,jt[:,0].searchsorted(t,side='right')-1)
 # Leg order fixed by ROS joint names. URDF hip, thigh and calf origins in metres.
 h,a,b=jt[ii,1:].reshape(-1,4,3).transpose(2,0,1);side=np.array([-1,1,-1,1])
 y=.0955*side;z=-.213*(np.cos(a)+np.cos(a+b))
 feet=np.stack([.1934*np.array([1,1,-1,-1])-.213*(np.sin(a)+np.sin(a+b)),.0465*side+y*np.cos(h)-z*np.sin(h),y*np.sin(h)+z*np.cos(h)],axis=2)
 offset=(feet-E[:3,3])@R.transpose(0,2,1)
 c=np.loadtxt(obs(n)/'contact_features.csv',delimiter=',',skiprows=1,usecols=[0,2,4,7,8,*[28+7*k for k in range(4)],*[29+7*k for k in range(4)]])
 j=(c[:,0].searchsorted(t,side='right')-1).clip(min=0);f=c[j];weight=f[:,9:13];ok=(f[:,1]>0)&(f[:,2]>=2)&(t-f[:,0]<25e6)&(f[:,3]<.045)&(f[:,4]<2.4)&(t-jt[ii,0]<25e6)
 trusted=ok&(np.where(weight>0,f[:,5:9],1).min(1)>.04)
 footweight=weight/np.maximum(1e-10,weight.sum(1)[:,None])
 g,bias=gyro(imu,t)
 # map direction of initial vertical propagated by a body gyro, independent of lidar updates
 gup=unit((R@g.transpose(0,2,1)@(R[0].T@u)))
 l1=np.fromfile(inp(n)/'imu.bin',dtype=[('t','i8'),('v','6f8')]);g2,b2=gyro(np.c_[l1['t'],l1['v']],t)
 RI=x[:,:3,:3]@e[:3,:3].T;gup2=unit(RI@g2.transpose(0,2,1)@(RI[0].T@u))
 planes=np.full((len(t),6),np.nan)
 for frame in fs:
  p=plane(frame,u)
  if p is not None:planes[t.searchsorted(frame.ns)]=[*p[0],*p[2:]]
 # Estimate gravity in the map via low-pass specific force minus velocity change.
 v=np.loadtxt(front(n,'B')/'scans.csv',delimiter=',',skiprows=1,usecols=[0,28,29,30]);v=v[(v[:,0]*1e9).round().astype('i8').searchsorted(t),1:]
 acc=l1['v'][:,3:];tm=l1['t'];ix=(t.searchsorted(tm,side='right')-1).clip(0,len(t)-1)
 # integrate angular rates for the partial scan interval
 phi=l1['v'][:,:3]*((tm-t[ix])*1e-9)[:,None]
 acc=np.einsum('nij,nj->ni',RI[ix],Rot.from_rotvec(phi).apply(acc))
 dt=np.diff(tm,prepend=tm[0])*1e-9;s=np.cumsum(acc*np.clip(dt,0,.02)[:,None],0)
 si=(tm.searchsorted(t,side='right')-1).clip(0,len(tm)-1);lo=t.searchsorted(t-2400000000)
 av=unit(s[si]-s[si[lo]]-v+v[lo]);av[t-t[0]<2e9]=u
 out=D/'measurements';out.mkdir(exist_ok=True)
 np.savez(out/(n+'.npz'),ns=t,u=u,X=x,body=bodypose,foot=offset,w=footweight,ok=ok,trusted=trusted,plane=planes,gyro=gup,gyro2=gup2,gravity=av,bias=bias,bias2=b2)
 print(n,len(t),len(fs),sum(np.isfinite(planes[:,0])),sum(trusted),round(time.monotonic()-start,2),flush=True)
if __name__=='__main__':
 with ProcessPoolExecutor(3) as pool:list(pool.map(calc,dev if 'dev' in sys.argv else review()))
