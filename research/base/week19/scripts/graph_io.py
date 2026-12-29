"""Translate odometry and loop constraints into the backend's SE(3) convention."""
from collections import defaultdict,deque
from dataclasses import dataclass
import numpy as np
from scipy.spatial.transform import Rotation
from common import inv,pose

PERM=np.eye(6)[[3,4,5,0,1,2]]


def skew(p):
    x,y,z=p
    return np.array([[0,-z,y],[z,0,-x],[-y,x,0]])


def adjoint(T):
    r,t=T[:3,:3],T[:3,3]
    A=np.zeros((6,6))
    A[:3,:3]=A[3:,3:]=r
    A[3:,:3]=skew(t)@r
    return A


def gtsam_information(z,H):
    A=PERM@adjoint(z)
    return A.T@H@A


def lie_log(T):
    phi=Rotation.from_matrix(T[:3,:3]).as_rotvec()
    theta=np.linalg.norm(phi)
    P=skew(phi)
    C=1/12 if theta<1.e-4 else (1.-.5*theta/np.tan(.5*theta))/theta**2
    return np.r_[phi,(np.eye(3)-.5*P+C*(P@P))@T[:3,3]]


def iso_information(m,deg):
    return np.diag(1./np.r_[np.full(3,np.deg2rad(deg)),np.full(3,m)]**2)


def odometry_info(config,a,b,z):
    dist=np.linalg.norm(z[:3,3]);dt=(b.ns-a.ns)*1e-9
    return iso_information(config['odom_translation_floor_m']+config['odom_translation_per_m']*dist,
        config['odom_rotation_floor_deg']+config['odom_rotation_deg_per_s']*dt)


def native_pose(T):
    return ' '.join(format(x,'.17g') for x in np.r_[T[:3,3],Rotation.from_matrix(T[:3,:3]).as_quat()])


@dataclass
class Factor:
    token: int
    kind: str
    i: int
    j: int
    measurement: np.ndarray
    information: np.ndarray
    huber: float=0.
    source: dict=None

    def serialize(self):
        return (f'E {self.token} {self.kind} {self.i} {self.j} {self.huber:.17g} '
            +native_pose(self.measurement)+' '
            +' '.join(format(x,'.17g') for x in self.information.ravel())+'\n')


def node(frame):
    return f'N {frame.id} {frame.epoch} {frame.ns} {native_pose(frame.lidar)}\n'


class Thinning:
    def __init__(self,cfg):
        self.state=deque()
        self.cfg=cfg
        self.epoch=None

    def offer(self,e):
        if self.epoch!=e['map_epoch']:
            self.state.clear()
            self.epoch=e['map_epoch']
        sj=e['source_timestamp']
        si=e['target_timestamp']
        a=self.cfg['thinning_s']*1e9
        b=self.cfg['history_thinning_s']*1e9
        while self.state and sj-self.state[0][0]>=a:
            self.state.popleft()
        if any(abs(si-stamp)<b for _,stamp in self.state):
            return False
        self.state.append((sj,si))
        return True


def edge_factor(token,e,cfg,weight,robust):
    z=pose(e['relative_translation'],e['relative_quaternion'])
    raw=np.asarray(e['information_matrix_6x6'])
    iso=iso_information(cfg['loop_sigma_m'],cfg['loop_sigma_deg'])
    d=np.diag(1./np.sqrt(iso.diagonal()))
    root=np.diag(np.sqrt(iso.diagonal()))
    weak=e['constraint_level']=='LC-B'
    converted=gtsam_information(z,raw)
    if weak:
        W=np.asarray(e['weak_direction_basis'],dtype=float).T
        directions=np.linalg.solve(PERM@adjoint(z),W)
        basis=np.linalg.svd(root@directions,full_matrices=False)[0]
        projection=np.eye(6)-basis@basis.T
        info=.45*root@projection@root
        kind='W'
    elif weight=='geometry':
        val,U=np.linalg.eigh(d@converted@d)
        middle=max(1e-12,float(np.median(val)))
        shape=np.clip(val/middle,1./cfg['geometry_shape_limit'],cfg['geometry_shape_limit'])
        info=root@(U*shape)@U.T@root
        kind='L'
    else:
        info=iso
        kind='L'
    return Factor(token,kind,e['target_keyframe_id'],e['source_keyframe_id'],z,(info+info.T)/2,
                  cfg['huber'] if robust else 0.,e)


def valid_edges(e,fs):
    n={f.id:f for f in fs}
    seen=set()
    for row in e:
        i,j=row['target_keyframe_id'],row['source_keyframe_id']
        k=(i,j)
        assert k not in seen and i<j and n[i].epoch==n[j].epoch==row['map_epoch']
        assert row['source_timestamp']==n[j].ns and row['target_timestamp']==n[i].ns
        assert n[j].ns-n[i].ns>=30_000_000_000
        q=np.asarray(row['relative_quaternion'])
        info=np.asarray(row['information_matrix_6x6'])
        assert q.shape==(4,) and np.isfinite(q).all() and abs(np.linalg.norm(q)-1)<1e-7
        assert info.shape==(6,6) and np.isfinite(info).all() and np.allclose(info,info.T)
        assert np.linalg.eigvalsh(info).min()>=-1e-6
        seen.add(k)
    return sorted(e,key=lambda r:(r['source_timestamp'],r['target_timestamp']))


def build(fs,loops,cfg,weight='fixed',robust=True,thin=True,weak=False,injected=None):
    by_source=defaultdict(list)
    selector=Thinning(cfg)
    for e in valid_edges(loops,fs):
        if e['accepted'] or (weak and e['constraint_level']=='LC-B'):
            if not thin or selector.offer(e):
                by_source[e['source_keyframe_id']].append(e)
    by_injection=defaultdict(list)
    for f in injected or []:
        by_injection[f.j].append(f)
    lines=[]
    factors=[]
    previous=None
    for f in fs:
        lines.append(node(f))
        if previous is not None and previous.epoch==f.epoch:
            z=inv(previous.lidar)@f.lidar
            e=Factor(len(factors), 'O',previous.id,f.id,z,odometry_info(cfg,previous,f,z))
            factors.append(e);lines.append(e.serialize())
        for row in by_source[f.id]:
            e=edge_factor(len(factors),row,cfg,weight,robust)
            factors.append(e);lines.append(e.serialize())
        for e in by_injection[f.id]:
            e.token=len(factors)
            factors.append(e);lines.append(e.serialize())
        previous=f
    return ''.join(lines),factors
