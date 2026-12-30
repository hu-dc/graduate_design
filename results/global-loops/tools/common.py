from pathlib import Path
import sys
H0=Path.cwd().parent
sys.path[:0]=[str(H0/'week22/tools'),str(H0/'week21r/tools')]
from rbase import *
import backend as be
R0=H0/'week21r';W=H0/'week22';O0=H0/'week21o'
def pick(rows,**kw):
 a=subset(rows,**kw);assert len(a)==1,(len(a),kw);return a[0]
def joint(n):
 return (Q if n in ring else R0)/'innovation/joint'/n
