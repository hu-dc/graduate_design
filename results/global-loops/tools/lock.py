from replay import *
repo=Path.home()/'graduate_design'
for w,k in [('week21o','frozen'),('week21p','algorithm'),('week21q','locked'),('week21r','locked'),('week21r','auxiliary'),('week22','frozen')]:
 subprocess.run(['sha256sum','--quiet','-c',f'data/{k}.sha'],cwd=q.parent/w,check=True)
files=[R/'tools/ours.py',R/'build/recursive_mapping',q.parent/'week22/tools/backend.py',q.parent/'week21o/config/carto.lua',q.parent/'week21o/config/off/carto.lua',R/'configs/high/carto.lua',R/'configs/off/carto.lua',q.parent/'week21o/deps/carto',q.parent/'plan/week24/README.md']
for f in ['tools/frontend.json','tools/go2_l1.yaml','src/fast_lio/vqf_side.py']:
 assert subprocess.check_output(['git','show','adaptive-loop-v1.0.0:'+f],cwd=repo)==(repo/f).read_bytes()
 files.append(repo/f)
files+=sorted(q.parent.glob('week21[pq]/benchmark/kiss/*/config.json'))
with open('data/frozen.csv','w')as f:
 w=csv.writer(f);w.writerow(['file','sha256'])
 for p in files:w.writerow([p.relative_to(Path.home()),sha(p)])
print(len(files))
