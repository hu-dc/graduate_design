from pathlib import Path
import sys,csv
sys.path.insert(0,str(Path('../week22/tools').resolve()))
import backend as be
original=be.retrieve
out=Path(sys.argv[4])
def trace(*args):
 z,rows=original(*args)
 with open(out/'queries.csv','w') as f:
  w=csv.DictWriter(f,['i','j','dx','dy','icp','sep']);w.writeheader();w.writerows(rows)
 return z,rows
be.retrieve=trace
print(be.export(*map(Path,sys.argv[1:5]),0))
