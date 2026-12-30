import csv,yaml,os,json,sys,time,subprocess,hashlib,resource
from pathlib import Path
from concurrent.futures import ThreadPoolExecutor
q=Path.cwd();a=q/'upstream/legkilo';paths=json.load(open('paths.json'))
orig=yaml.safe_load((a/'config/legkilo_go1_velodyne.yaml').read_text())
cfg=orig.copy()
cfg.update(imu_topic='/sim/body_imu',lidar_topic='/go2_fastlio2/cloud_self_filtered',kinematic_topic='/sim/combined_highstate',redundancy=False,min_range=.35,max_range=30.,leg_offset_x=.1934,leg_offset_y=.0465,leg_thigh_offset=.0955,contact_force_threshold_up=30,contact_force_threshold_down=20,extrinsic_T=[.31502,0,-.089145],extrinsic_R=[-.965512233,0,.260357693,0,1,0,-.260357693,0,-.965512233])
assert cfg['sensor_type']=='KILO' and cfg['loop_min_id_separation']==50
def export():
 with open('data/config_diff.csv','w')as f:
  w=csv.writer(f);w.writerow(['parameter','example','adapted'])
  for k in cfg:w.writerow([k,orig[k],cfg[k]])
 for m in ['off','on','short']:
  p=q/'configs'/(m+'.yaml');p.write_text(yaml.safe_dump(dict(cfg,loop_closure_enable=m!='off',loop_min_id_separation=5 if m=='short'else 50)))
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
  cmd=['/usr/bin/time','-f','%U %S %M','-o','usage','timeout','360','taskset','-c',f'{slot*3}-{slot*3+2}',q/'build'/exe,f,cloud,k,stage,'180'if pilot else '100000']
  code=subprocess.run(cmd,cwd=out,env=dict(os.environ,ROS_DOMAIN_ID=str(161+slot),ROS_LOG_DIR=str(out/'ros')),stdout=l,stderr=l).returncode
 r=dict(run=n,mode=m,rep=rep,slot=slot,exit=code,wall=time.monotonic()-tm)
 (out/'done.json').write_text(json.dumps(r));print(case,code,round(r['wall'],2),flush=True)
def job(lane):
 i,ns=lane
 for n in ns:
  for rep in ([0,1,2]if n in ['F07','hold_11_21530','dock0','vault0']else [0]):
   for m in (['on','off']if rep%2 else ['off','on']):run(n,m,rep,i)
if __name__=='__main__':
 if sys.argv[1]=='pilot':
  export()
  def pilot(i):
   for r in ['plain','audit']:run(['F01','F07'][i],'off',r,i)
  with ThreadPoolExecutor(2)as pool:list(pool.map(pilot,range(2)))
 if sys.argv[1]=='main':
  ns=sorted(paths,key=lambda n: (0 if n in ['F07','hold_11_21530','dock0','vault0']else 1,n))
  with ThreadPoolExecutor(5)as pool:list(pool.map(job,[(i,ns[i::5])for i in range(5)]))
