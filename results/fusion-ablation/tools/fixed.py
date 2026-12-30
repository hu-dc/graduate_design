from common import *
import hashlib
from concurrent.futures import ThreadPoolExecutor
def sha(p):
 h=hashlib.sha256()
 with p.open('rb') as f:
  for a in iter(lambda:f.read(1048576),b''):h.update(a)
 return h.hexdigest()
def run(n):
 d=root(n);l=src(n)/'data/features'/n/'observations_l1.bin';z=Q/'fixed'/n
 r=pick(read(H0/'week24/data/inputs.csv'),run=n)
 for f in [d/'cloud.bin',d/'imu.bin',d/'reference.npz',l]:assert sha(f)==r[f.name]
 if not (z/'done').exists():
  z.mkdir(exist_ok=True,parents=True)
  with (z/'log').open('w') as f:subprocess.run([sys.executable,R0/'tools/ours.py',d,l,z/'est'],env=dict(os.environ,ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID=str(100+test.index(n)),Q_HORIZONTAL='a'),stdout=f,stderr=f,check=True)
  (z/'done').write_text(sha(z/'est/scans.csv'))
 print(n,flush=True)
if __name__=='__main__':
 for w,k in [('week22','frozen'),('week21r','locked'),('week21r','auxiliary')]:subprocess.run(['sha256sum','--quiet','-c','data/'+k+'.sha'],cwd=H0/w,check=True)
 assert (R0/'data/picked').read_text().strip()=='g'
 with ThreadPoolExecutor(4)as ex:list(ex.map(run,test))
