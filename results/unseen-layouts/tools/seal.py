import sys,json,hashlib,subprocess
from pathlib import Path
Q=Path.cwd();G=Path.home()/'go2_gazebo/src/go2_gazebo/worlds/week03'
for w,f in [('week22','frozen'),('week21r','locked'),('week21r','auxiliary'),('week21o','frozen')]:subprocess.run(['sha256sum','--quiet','-c','data/'+f+'.sha'],cwd=Q.parent/w,check=True)
prior=[p for p in G.rglob('*.world')if not p.parent.name.startswith('w26_')]
sha=lambda p:hashlib.sha256(p.read_bytes()).hexdigest()
files=[*G.glob('w26_*/*'),*Path('configs').glob('*'),Path('design.md'),Path('scripts/worlds.py'),Path('scripts/rgb.py'),Path('../plan/week26/README.md'),Path('../week22/tools/backend.py'),Path('../week21r/build/recursive_mapping'),Path('../week21p/tools/joined'),Path('../week21p/tools/kiss.py'),Path('../week21o/deps/carto'),Path('../week21o/config/carto.lua'),Path('../week21m/bin/fast'),Path('../week21m/bin/point')]
routes=json.load(open('configs/routes.json'))
assert len(routes)==6 and len({r['seed']for r in routes.values()})==6
for f in Q.parent.glob('week*/configs/routes.json'):
 if f.parent.parent==Q:continue
 obj=json.load(f.open())
 if isinstance(obj,dict):
  for v in obj.values():
   if isinstance(v,dict):assert not any(v.get('targets')==r['targets']for r in routes.values())
assert not {sha(p)for p in prior}&{sha(f)for f in files if f.suffix=='.world'}
assert not any(Path('runs').iterdir())
with open('data/seal.sha','x')as out:
 for f in files:print(sha(f),f,file=out)
print('old worlds',len(prior),'locked',len(files))
