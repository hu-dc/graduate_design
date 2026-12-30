from pathlib import Path
import sys
P=Path.cwd();sys.path.insert(0,str(P.parent/'week21m/tools'))
import jobs as j
from jobs import *
n=sys.argv[1]
j.inp=lambda n:P/'inputs'/(n+'_l1')
j.out=lambda m,n:P/'benchmark'/m/n
j.raw=lambda n:P/'runs'/n/'raw/raw_0.db3'
j.M=P
if sys.argv[2]=='front':
 j.run((sys.argv[3],n))
else:
 a=j.inp(n);d=j.out('carto',n);d.mkdir(exist_ok=True,parents=True);o=P.parent/'week21o'
 with (a/'leg_inputs.bin').open('rb')as f,(d/'body.bin').open('wb')as w:
  while z:=f.read(13):
   t,k,size=struct.unpack('<qBI',z);b=f.read(size)
   if not k:w.write(struct.pack('<q6d',t,*struct.unpack_from('<3d',b,len(b)-192),*struct.unpack_from('<3d',b,len(b)-96)))
 with open(d/'log','w')as l:subprocess.run([o/'deps/carto',o/'config',o/'deps/opt/ros/humble/share/cartographer/configuration_files',d/'body.bin',a/'cloud.bin'],stdout=l,stderr=l,cwd=d,check=True)
