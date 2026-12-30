from pathlib import Path
import os,hashlib,subprocess,sys,csv
from concurrent.futures import ThreadPoolExecutor
q=Path.cwd();R=q.parent/'week21r';F=q.parent/'week21f'
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
def run(r):
 n=r['run'];d=F/'inputs'/(n+'_l1');l=F/'data/features'/n/'observations_l1.bin';z=q/'innovation/g'/n
 assert not (R/'innovation/g'/n).exists()
 for k in ['cloud.bin','imu.bin','reference.npz']:assert sha(d/k)==r[k]
 if (z/'done').exists():return
 z.mkdir(exist_ok=True,parents=True)
 with (z/'log').open('w')as f:
  subprocess.run([sys.executable,R/'tools/ours.py',d,l,z/'est'],env=dict(os.environ,ROS_LOCALHOST_ONLY='1',ROS_DOMAIN_ID=str(70+int(n[5:7])*2+int(n[-1])),Q_HORIZONTAL='g'),stdout=f,stderr=f,check=True)
 (z/'done').write_text(sha(l));print(n,'done',flush=True)
if __name__=='__main__':
 for d,f in [('week22','frozen'),('week21r','locked'),('week21r','auxiliary')]:subprocess.run(['sha256sum','--quiet','-c','data/'+f+'.sha'],cwd=q.parent/d,check=True)
 a=[r for r in csv.DictReader((R/'data/inputs.csv').open())if r['run'].startswith(('hold_11','hold_12'))];assert len(a)==4
 with ThreadPoolExecutor(4)as ex:list(ex.map(run,a))
