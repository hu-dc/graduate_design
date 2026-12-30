import os,sys,time,subprocess,numpy as np
from pathlib import Path
q=Path.cwd();m=q.parent/'week21m'
for n in ['dock0','flume0','vault0','dock1','flume1','vault1']:
 a=q/'benchmark/leg10'/n
 while not (a/'done.json').exists():time.sleep(2)
 d=q/'benchmark/contact'/n;d.mkdir(parents=True,exist_ok=True)
 if not (d/'contacts.bin').exists():
  with (d/'log').open('w')as f:subprocess.run([m/'bin/contact','--config_file='+str(m/'config/leg10.yaml'),'--viewer=false','--save_results=true','--result_dir='+str(d/'map')],cwd=d,env=dict(os.environ,IN=str(q/'inputs'/(n+'_l1')),BODY=str(q/'benchmark/body'/n),ROS_DOMAIN_ID='189',ROS_LOG_DIR=str(d/'ros')),stdout=f,stderr=f,check=True)
 assert (d/'poses.txt').read_bytes()==(a/'poses.txt').read_bytes()
 z=np.fromfile(d/'contacts.bin',dtype='u1');print(n,len(z),sum(z>0),flush=True)
