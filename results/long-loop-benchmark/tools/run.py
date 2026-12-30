import csv,yaml,os,json,sys,time,subprocess,hashlib,resource
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
q=Path.cwd();a=q.parent/'week26b/upstream/legkilo';paths=json.load(open('paths.json'))
orig=yaml.safe_load((a/'config/legkilo_go1_velodyne.yaml').read_text())
cfg=orig.copy()
cfg.update(imu_topic='/sim/body_imu',lidar_topic='/go2_fastlio2/cloud_self_filtered',kinematic_topic='/sim/combined_highstate',redundancy=False,min_range=.35,max_range=30.,leg_offset_x=.1934,leg_offset_y=.0465,leg_thigh_offset=.0955,contact_force_threshold_up=30,contact_force_threshold_down=20,extrinsic_T=[.31502,0,-.089145],extrinsic_R=[-.965512233,0,.260357693,0,1,0,-.260357693,0,-.965512233])
assert cfg['sensor_type']=='KILO' and cfg['loop_min_id_separation']==50
def run(n,m,rep,slot):
 pilot=rep in ['plain','audit'];exe=rep if pilot else 'audit'
 case=f'{n}_{m}_{rep}';out=q/'out'/case;stage=a/'result'/case
 if (out/'done.json').is_file():return
 assert not stage.exists()
 out.mkdir(parents=True,exist_ok=True)
 d,k,z=paths[n];cloud=Path(d)/'cloud.bin'
 c=yaml.safe_load((q/'configs'/(m+'.yaml')).read_text());c['temp_result_save_folder']=case
 f=out/'run.yaml';f.write_text(yaml.safe_dump(c))
 tm=time.monotonic()
 with (out/'log').open('w')as l:
  cmd=['/usr/bin/time','-f','%U %S %M','-o','usage','timeout','900','taskset','-c',f'{14+slot*2}-{14+slot*2+1}',q/'build'/exe,f,cloud,k,stage,'180'if pilot else '100000']
  code=subprocess.run(cmd,cwd=out,env=dict(os.environ,ROS_DOMAIN_ID=str(161+slot),ROS_LOG_DIR=str(out/'ros')),stdout=l,stderr=l).returncode
 r=dict(run=n,mode=m,rep=rep,slot=slot,exit=code,wall=time.monotonic()-tm)
 (out/'done.json').write_text(json.dumps(r));print(case,code,round(r['wall'],2),flush=True)
 import shutil
 if stage.exists():shutil.move(str(stage),str(q/'native'/case))
if __name__=="__main__":
 for _ in range(10):
  while not (ns:=[n for n in paths if (q/'logs'/(n+'.packed')).exists() and not(q/'logs'/(n+'.ldone')).exists()]):time.sleep(2)
  n=ns[0]
  for m in ['off','on']:run(n,m,0,0)
  (q/'logs'/(n+'.ldone')).touch()
