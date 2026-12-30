from pathlib import Path
import json,hashlib,csv,os,sys
import numpy as np
from concurrent.futures import ProcessPoolExecutor
H=Path(__file__).resolve().parents[1]; R=H.parent; P=R/'sim_benchmark_plan'
W=R/'week19'; F=(Path.home()/'go2_fastlio2'); G=(Path.home()/'go2_gazebo/src/go2_gazebo/worlds/week03')
D=H/'data'; C=H/'configs'; O=H/'outputs'; L=H/'logs'; T=H/'reports'
M=R/'results/week03_simulation/onnx_matrix_20261210'
def js(p):return json.loads(Path(p).read_text())
def dump(p,x):
    Path(p).parent.mkdir(parents=True,exist_ok=True)
    Path(p).write_text(json.dumps(x,indent=2,ensure_ascii=False,allow_nan=False,default=lambda z:z.item() if hasattr(z,'item') else str(z))+'\n')
def read(p):
    with Path(p).open() as f:return list(csv.DictReader(f))
def save(name,r):
    p=D/name
    with p.open('w') as f:
        w=csv.DictWriter(f,list(dict.fromkeys(k for a in r for k in a)))
        w.writeheader();w.writerows(r)
def sha(p):
    h=hashlib.sha256()
    with Path(p).open('rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):h.update(b)
    return h.hexdigest()
runs=['F%02d'%i for i in range(1,9)]
rep=['F01','F06','F08']
def src(n):return H
def front(n,m):return O/m/n
def inp(n):return H/'inputs'/(n+'_l1')
def old(n,m):return W/'outputs/c2/w19_b02_t1'
def frames(path,n,lazy=True):
    from keyframes import parse_frame
    return [parse_frame(path/'keyframes',row,n,lazy) for row in read(path/'keyframes/keyframes.csv')]
sys.path.extend([str(W/'scripts'),str(R/'week18/scripts')])
routes=js(C/'routes.json') if (C/'routes.json').exists() else {}
