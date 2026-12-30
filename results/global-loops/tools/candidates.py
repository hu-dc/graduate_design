from common import *
from concurrent.futures import ProcessPoolExecutor
def build(n):
 d=joint(n);d.mkdir(exist_ok=True,parents=True);rows=[]
 assert (Q/'innovation/g'/n/'done').exists()
 for phase in (0,1):
  z,r=be.retrieve(Q/'innovation/g'/n/'est',F/'data/features'/n/'legs.csv',root(n)/'cloud.bin',phase)
  rows.extend(dict(family='primary',**a) for a in r)
 np.savez(d/'poses.npz',**z)
 if rows:save(d/'steps.csv',rows)
 print(n,len(rows),flush=True)
if __name__=='__main__':
 with ProcessPoolExecutor(3) as ex:list(ex.map(build,ring))
