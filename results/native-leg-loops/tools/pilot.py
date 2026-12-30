from pathlib import Path
import csv,hashlib,json
with open('data/pilot.csv','w')as f:
 w=csv.writer(f);w.writerow(['run','updates','support','trajectory','sha'])
 for n in ['F01','F07']:
  a,b=[Path('out')/(n+'_off_'+s)for s in ['plain','audit']]
  c=(b/'contacts.bin').read_bytes()
  assert 0<max(c)<=4 and all(json.load((d/'done.json').open())['exit']==0 for d in [a,b])
  for p in (a/'trajectories').glob('*.txt'):
   assert p.read_bytes()==(b/p.relative_to(a)).read_bytes()
   w.writerow([n,len(c),sum(v>0 for v in c),p.name,hashlib.sha256(p.read_bytes()).hexdigest()])
