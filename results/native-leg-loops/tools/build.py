from pathlib import Path
import shlex,subprocess,sys
q=Path.cwd();b=q/'build';d=b/'CMakeFiles/legkilo.lib.dir'
flags={k:shlex.split(v)for k,v in [l.split(' = ',1)for l in (d/'flags.make').read_text().splitlines()if l.startswith('CXX_')]}
for unit in sys.argv[1:]:
 if unit=='link':
  for name in ['plain','audit']:
   cmd=shlex.split((b/'CMakeFiles/legkilo_node.dir/link.txt').read_text());i=cmd.index('-o');cmd[i+1]=name;cmd[i-1:i]=['driver.o']+(['audit.o']if name=='audit'else [])
   subprocess.run(cmd,cwd=b,check=True)
  continue
 src=q/'tools/driver.cc';extra=['-fno-access-control']
 if unit=='audit':
  s=(q/'upstream/legkilo/src/core/slam/frontend/KILO.cc').read_text(encoding='utf-8-sig')
  k='eskf_->updateByKinImu(obs_shared);';assert s.count(k)==1
  src=b/'counts.cc';src.write_text(s.replace(k,k+'\n    static FILE* audit=fopen("contacts.bin","wb"); fputc(contact_nums,audit);'));extra=[]
 subprocess.run(['c++']+flags['CXX_DEFINES']+flags['CXX_INCLUDES']+flags['CXX_FLAGS']+extra+['-c',str(src),'-o',unit+'.o'],cwd=b,check=True)
