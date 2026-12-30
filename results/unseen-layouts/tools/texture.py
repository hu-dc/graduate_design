from stats import *
import cv2
cv2.setNumThreads(1)
orb=cv2.ORB_create(nfeatures=1500,fastThreshold=2)
rows=[]
for r in read('inputs'):
 n=r['run'];d=Q/'stream'/n
 v=[];times=[]
 for line in (d/'assoc.txt').read_text().splitlines():
  t,im,depth=line.split();times.append(float(t));assert Path(im).stem==Path(depth).stem
  v.append(len(orb.detect(cv2.imread(str(d/im),0),None)))
 assert len(v)==int(r['pairs'])
 z=dict(run=n,frames=len(v),median=np.median(v),p95=np.percentile(v,95),maximum=max(v),above500=sum(x>500 for x in v))
 for m in ['imu','odom']:
  s=np.loadtxt(d/'imu'/(m+'.txt'),delimiter=',')[:,0]
  z[m+'_gap_ms']=max(np.diff(s));z[m+'_window']=np.mean((np.array(times)>=s[0])&(np.array(times)<=s[-1]))
 rows.append(z)
save('texture',rows)
