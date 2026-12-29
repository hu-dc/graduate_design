"""Read immutable Week 17–19 inputs without rewriting archived files."""
from hashlib import sha256
from pathlib import Path
import csv
import json
import os
import sys
import numpy as np
from scipy.spatial.transform import Rotation,Slerp

ROOT=Path(__file__).resolve().parents[1]
W18=ROOT.parent/'week18'
W17=ROOT.parent/'week17'
sys.path.append(str(W18/'scripts'))
from keyframes import parse_frame, inv, pose, errors
from groundtruth import BASE_TO_IMU, BASE_IMU_ROT
import groundtruth

DEV=tuple(f'w18_b{i:02d}_d1' for i in range(1,7))
FORMAL=tuple(f'w18_b{i:02d}_t{j}' for i in range(1,7) for j in (1,2))
HISTORY=('w17_l01','w17_l04','w17_l07')


def root_for(run):
    return {'w17':W17,'w18':W18,'w19':ROOT}[run[:3]]


def frame_path(run):
    return root_for(run)/'outputs/c2'/run/'keyframes'


def frames(run,lazy=False):
    path=frame_path(run)
    with (path/'keyframes.csv').open() as f:
        return [parse_frame(path,r,run,lazy=lazy) for r in csv.DictReader(f)]


def truth(run,fs):
    data=np.load(root_for(run)/'inputs'/f'{run}_l1'/'reference.npz')['truth']
    _,i=np.unique(data[:,0],return_index=True)
    s=data[i]
    t=(s[:,0]-s[0,0])*1e-9
    f=(np.array([x.ns for x in fs])-s[0,0])*1e-9
    if np.min(f)<t[0]-.02 or np.max(f)>t[-1]+.02:
        raise ValueError(f'{run}: truth coverage')
    q=np.clip(f,t[0],t[-1])
    r=Slerp(t,Rotation.from_quat(s[:,4:8]))(q)
    b=np.column_stack([np.interp(q,t,s[:,k]) for k in (1,2,3)])
    arr=np.repeat(np.eye(4)[None],len(fs),axis=0)
    arr[:,:3,:3]=(r*BASE_IMU_ROT).as_matrix()
    arr[:,:3,3]=b+r.apply(BASE_TO_IMU)
    return arr@np.array([x.extrinsic for x in fs])


def labels(run,fs,cfg):
    # The Week 18 offline label builder already implements overlap, events and direction.
    previous=groundtruth.truth_poses
    groundtruth.truth_poses=truth
    try:
        return groundtruth.Labels(run,fs,cfg)
    finally:
        groundtruth.truth_poses=previous


def load(path):
    return json.loads(path.read_text())


def dump(path,obj):
    path.parent.mkdir(parents=True,exist_ok=True)
    tmp=path.with_suffix(path.suffix+'.tmp')
    tmp.write_text(json.dumps(obj,ensure_ascii=False,allow_nan=False,separators=(',',':'))+'\n')
    tmp.replace(path)


def digest(path):
    h=sha256()
    with open(path,'rb') as f:
        for b in iter(lambda:f.read(1<<20),b''):
            h.update(b)
    return h.hexdigest()


def edge_file(run):
    group='calibrated' if run in DEV else 'test' if run in FORMAL else 'history'
    return W18/'results'/group/f'{run}_constraints.jsonl'


def edges(path):
    return [json.loads(l) for l in path.read_text().splitlines()]


def write_edges(path,values):
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('w') as f:
        for v in values:
            f.write(json.dumps(v,allow_nan=False,separators=(',',':'))+'\n')
