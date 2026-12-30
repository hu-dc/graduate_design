from fbase import *
import cv2,sqlite3,struct,yaml,time,rosbag2_py as rb
from rclpy.serialization import deserialize_message as des
from sensor_msgs.msg import Image, CameraInfo,PointCloud2,Imu
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import Odometry
cv2.setNumThreads(1)
legs=['/sim/body_imu']+['/sim/foot_force/'+k for k in ('FR','FL','RR','RL')]+['/sim/joint_states']
dt=np.dtype([(k,'<f4') for k in ['x','y','z','intensity','time']]+[('ring','<u2'),('padding','<u2')])
def cloud(b):
 m=des(b,PointCloud2);p=np.zeros(m.width,dtype=dt)
 for k in m.fields:
  p[k.name]=np.ndarray(m.width,dt[k.name],m.data,k.offset,(m.point_step,))
 return p
def pack(n):
 f=H/'runs'/n
 if (f/'audit.json').exists():return
 cfg=js(f/'run.json'); raw=next((f/'raw').glob('*.db3'));db=sqlite3.connect(raw.as_uri()+'?mode=ro',uri=True)
 t0=round((float(read(f/'driver.csv')[0]['t'])+15)*1e9);t1=t0+int(min(cfg['duration'],js(f/'completion.json')['sim_duration'])*1e9);cfg['duration']=(t1-t0)*1e-9
 topic={i:k for i,k in db.execute('select id,name from topics')}
 assert set(topic.values())==set(cfg['topics'])
 main=False; eligible=True
 dst=inp(n) if eligible else f/'quality';dst.mkdir(exist_ok=True)
 noise=np.random.default_rng(cfg['seeds']['rgb']).integers(-1,2,(360,640,3),dtype='i2')
 np.save(f/'rgb_fixed_pattern.npy',noise)
 clk={k:[] for k in topic.values()};force=[];truth=[];imu=[];l1=[];leg=[];rawsc={};filtered={};clouds=[];klt=[];delay=[];frames={};queue=[];peak=0
 if main:
  wr=rb.SequentialWriter();wr.open(rb.StorageOptions(uri=str(f/'bag'),storage_id='sqlite3'),rb.ConverterOptions('',''))
  for name,typ,qos in db.execute('select name,type,offered_qos_profiles from topics'):
   if 'truth' not in name and 'cmd' not in name:wr.create_topic(rb.TopicMetadata(name=name,type=typ,serialization_format='cdr',offered_qos_profiles=qos))
 sha_cloud=hashlib.sha256(); old=None;ct=0
 tstart=time.monotonic()
 for i,arrival,b in db.execute('select topic_id,timestamp,data from messages order by id'):
  k=topic[i]
  if k.startswith('/camera/'):continue
  if k=='/tf_static':
   ts=t0; tf=des(b,TFMessage);tfobj={m.child_frame_id:[m.header.frame_id,*[getattr(m.transform.translation,a) for a in 'xyz'],*[getattr(m.transform.rotation,a) for a in 'xyzw']] for m in tf.transforms}
   dump(f/'tf.json',tfobj)
  elif k=='/sim/cmd_vel':ts=arrival
  else:
   sec,ns=struct.unpack_from('<iI',b,4);ts=sec*10**9+ns
   if k!='/clock':
    size=struct.unpack_from('<I',b,12)[0];frame=b[16:15+size].decode()
    assert frames.setdefault(k,frame)==frame
  if ts<t0 or ts>=t1:continue
  clk[k].append(ts)
  if k in legs and eligible:leg.append((ts,legs.index(k),b))
  if 'ground_truth' in k:
   truth.append((ts,*struct.unpack_from('<7d',b,36),*struct.unpack_from('<6d',b,380)))
  elif k.endswith('imu'):
   x=(ts,*struct.unpack_from('<3d',b,len(b)-192),*struct.unpack_from('<3d',b,len(b)-96))
   if len(clk[k])==1:
    m=des(b,Imu);assert x[1]==m.angular_velocity.x and x[4]==m.linear_acceleration.x
   (l1 if k=='/utlidar/imu' else imu).append(x)
  elif 'foot_force' in k:force.append((ts,legs.index(k),*struct.unpack_from('<3d',b,28)))
  elif 'cloud' in k:
   p=cloud(b);assert len(p)>0
   if k=='/utlidar/cloud':rawsc[ts]=p
   else:filtered[ts]=p;sha_cloud.update(p.tobytes())
  elif 'camera_info' in k:
   m=des(b,CameraInfo);assert m.width==640 and m.height==360 and m.k[0]==465.6014847 or (m.width==640 and m.height==360 and abs(m.k[0]-465.6014847)<1e-5)
   assert m.distortion_model=='plumb_bob' and not any(m.d)
  elif 'image_raw' in k:
   if not ct:
    m=des(b,Image);assert (m.width,m.height,m.step,m.encoding)==(640,360,1920,'rgb8')
   a=np.frombuffer(b,'u1',offset=72).reshape(360,640,3)
   im=cv2.add(a,noise,dtype=cv2.CV_8U)
   b=b[:72]+im.tobytes()
   delay.append([ts,(ts-arrival)*1e-6])
   if main and not n.endswith('_3') and ct%15<5:
    gray=cv2.cvtColor(im,cv2.COLOR_RGB2GRAY)
    if ct%15==0:
     points=cv2.goodFeaturesToTrack(gray,350,.01,6,blockSize=5);t_first=ts
    elif points is not None and len(points):
     q,st,err=cv2.calcOpticalFlowPyrLK(old,gray,points,None,winSize=(21,21),maxLevel=3)
     points=q[(st.ravel()==1)&(err.ravel()<20)&(q[:,0,0]>=0)&(q[:,0,0]<640)&(q[:,0,1]>=0)&(q[:,0,1]<360)]
    if ct%15==4:klt.append([t_first,0 if points is None else len(points)])
    old=gray
   ct+=1
  if main and 'truth' not in k and 'cmd' not in k:
   wr.write(k,b,max(t0,arrival))
 if main:del wr
 print(n,'packed',round(time.monotonic()-tstart,1),flush=True)
 with (dst/'cloud.bin').open('wb') as file:
  for ts,p in sorted(filtered.items()):
   e=ts+round(float(p['time'].max())*1e9)
   if eligible:file.write(struct.pack('<qqI',ts,e,len(p)));p.tofile(file)
   r=rawsc.get(ts)
   if r is None:continue
   # Match exact preserved records using unique ring and time groups, including xyz.
   same=np.array_equal(p,r) if len(r)==len(p) else set(p.tobytes()[i:i+24] for i in [])==set()
   if len(r)!=len(p):
    u=np.frombuffer(r.tobytes(),'V24');v=np.frombuffer(p.tobytes(),'V24')
    same=np.isin(v,u).all()
   clouds.append([ts,e,len(r),len(p),r['ring'].min(),r['ring'].max(),r['time'].min(),r['time'].max(),p['ring'].min(),p['ring'].max(),p['time'].min(),p['time'].max(),int(same)])
 if not eligible:(dst/'cloud.bin').unlink()
 else:
  with (dst/'imu.bin').open('wb') as fp:
   for x in sorted(l1):fp.write(struct.pack('<q6d',*x))
  with (dst/'leg_inputs.bin').open('wb') as fp:
   for ts,i,b in sorted(leg):fp.write(struct.pack('<qBI',ts,i,len(b)));fp.write(b)
 np.savez(f/'quality.npz',truth=truth,gyro=imu,l1=l1,forces=force,delay=delay,klt=klt,clouds=clouds)
 if eligible:np.savez(dst/'reference.npz',truth=truth)
 info=[]
 for k,a in clk.items():
  d=np.diff(a)*1e-9
  info.append(dict(run=n,topic=k,frame=frames.get(k,''),count=len(a),start_s=(a[0]-t0)*1e-9 if a else None,end_s=(a[-1]-t0)*1e-9 if a else None,hz=len(a)/cfg['duration'],max_gap=max(d,default=0),duplicates=int(sum(d==0)),reverse=int(sum(d<0))))
 a=np.array(clouds)
 out=dict(streams=info,start_ns=t0,end_ns=t1,raw_sha=sha(raw),cloud_sha=sha_cloud.hexdigest(),tf=sha(f/'tf.json'),paired=len(a),preserved=int(a[:,12].sum()),min_ring=a[:,[4,8]].min(),max_ring=a[:,[5,9]].max(),min_time=a[:,[6,10]].min(),max_time=a[:,[7,11]].max(),info_synced=None,rgb_sha=sha(f/'rgb_fixed_pattern.npy'),raw_bytes=raw.stat().st_size)
 if main:
  b=next((f/'bag').glob('*.db3'));out.update(bag_sha=sha(b),bag_bytes=b.stat().st_size)
 dump(f/'audit.json',out)
 print(n,[(i['topic'],i['count'],round(i['max_gap'],3),i['reverse']) for i in info],flush=True)
if __name__=='__main__':
 for n in sys.argv[1:]:pack(n)
