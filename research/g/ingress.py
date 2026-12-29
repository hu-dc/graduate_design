from go import *
from go2_leg_odometry.msg import LegVelocity
from rclpy.serialization import deserialize_message,serialize_message
import struct
records=[]
for folder in sorted((H/'injections').iterdir()):
 n=folder.name; src=folder/'clean'
 b=js(src/'manifest.json')['start'];end=b+500000000
 for k in ['normal','back','spike','nan','drop']:
  d=Z/'ingress'/n/k;d.mkdir(parents=True,exist_ok=True)
  prev=-1;bad=rej=miss=false=0;recover=None
  with open(src/'observations_l1.bin','rb') as fi,open(d/'observations_l1.bin','wb')as fo:
   while hd:=fi.read(4):
    buf=fi.read(struct.unpack('<I',hd)[0]);msg=deserialize_message(buf,LegVelocity)
    st=msg.header.stamp;t=st.sec*10**9+st.nanosec
    injected=b<=t<end and k!='normal'
    if injected:
     bad+=1
     if k=='drop':continue
     if k=='back':st.sec-=2
     if k=='spike':msg.velocity.x=8.
     if k=='nan':msg.velocity.x=float('nan')
     buf=serialize_message(msg)
    obj=deserialize_message(buf,LegVelocity);v=obj.velocity;u=obj.header.stamp;ts=u.sec*10**9+u.nanosec
    if ts<=prev or not np.linalg.norm([v.x,v.y,v.z])<=3:
     rej+=int(injected);false+=int(not injected);continue
    miss+=int(injected)
    if prev>=0 and ts-prev>100000000 and k=='drop':rej+=1
    if ts>=end and recover is None and obj.valid:recover=(ts-end)*1e-9
    prev=ts;fo.write(hd+buf)
  records.append(dict(run=n,case=k,affected=bad,rejected_or_gap=rej,leak=miss,false=false,recovery=recover,sha=sha(d/'observations_l1.bin')))
save(Z/'data/ingress.csv',records)
