from stats import *
import hashlib,subprocess
rows=[]
for f in ['data/freeze.sha']:
 for line in Path(f).read_text().splitlines():
  h,name=line.split(maxsplit=1);rows.append(dict(file=Path(name).name,sha=h))
for f in ['config/legkilo_go1_velodyne.yaml','src/core/slam/backend/backend.cc','src/core/slam/backend/loop_closure/loop_closure.cc','src/core/slam/backend/factor_graph/factor_graph.cc','src/core/slam/frontend/KILO.cc','src/preprocess/kinematics.cc','src/core/slam/tool/slam_result_saver.cc']:
 rows.append(dict(file=f,sha=hashlib.sha256((Q/'upstream/legkilo'/f).read_bytes()).hexdigest()))
save('sources',rows)
