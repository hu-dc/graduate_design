import run as a
from pathlib import Path
import sys
p=Path.cwd()
a.C=p/'configs';a.D=p/'data';a.inp=lambda n:p/'inputs'/(n+'_l1')
a.leg(sys.argv[1])
