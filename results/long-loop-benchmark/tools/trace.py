from pathlib import Path
import shlex,subprocess
q=Path.cwd();b=q.parent/'week26b/build';d=b/'CMakeFiles/legkilo.lib.dir'
flags={k:shlex.split(v)for k,v in [l.split(' = ',1)for l in (d/'flags.make').read_text().splitlines()if l.startswith('CXX_')]}
src=b.parent/'upstream/legkilo/src/core/slam/backend/loop_closure/loop_closure.cc'
s=src.read_text(encoding='utf-8-sig');k='const auto detect_result = detector_->detectLatest(*cur_input);'
assert s.count(k)==1
f=q/'build/trace.cc';f.write_text('#include <fstream>\n'+s.replace(k,k+"""
        static std::ofstream audit("snapshots.txt");
        static int seq=0;
        ++seq;
        audit.precision(16);
        for (auto &p:*cur_input) {
          audit << seq << " " << p.first;
          auto M=p.second.matrix();
          for(int r=0;r<3;r++)for(int c=0;c<4;c++) audit << " " << M(r,c);
          audit << "\\n";
        }
        for(auto ij:detect_result) audit << seq << " -1 " << ij.first << " " << ij.second << "\\n";
        audit.flush();
"""))
obj=str(q/'build/trace.o')
subprocess.run(['c++']+flags['CXX_DEFINES']+flags['CXX_INCLUDES']+flags['CXX_FLAGS']+['-I'+str(src.parent),'-c',str(f),'-o',obj],cwd=b,check=True)
cmd=shlex.split((b/'CMakeFiles/legkilo_node.dir/link.txt').read_text());i=cmd.index('-o');cmd[i+1]=str(q/'build/audit');cmd[i-1:i]=['driver.o','audit.o',obj]
subprocess.run(cmd,cwd=b,check=True)
