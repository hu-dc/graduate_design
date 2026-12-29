"""Typed adapter and submap geometry. Source is the query j, target is history i."""
from dataclasses import dataclass
from pathlib import Path
from functools import lru_cache
import ctypes as C
import numpy as np
from scipy.spatial.transform import Rotation

from keyframes import ROOT, inv, transform, downsample, rz

P32 = np.ctypeslib.ndpointer(dtype=np.float32,flags='C_CONTIGUOUS')
P64 = np.ctypeslib.ndpointer(dtype=np.float64,flags='C_CONTIGUOUS')


@lru_cache
def library():
    lib = C.CDLL(str(ROOT/'release/libweek18_registration.so'))
    lib.make_cloud.argtypes = [P32,C.c_int]
    lib.make_cloud.restype = C.c_void_p
    lib.close_cloud.argtypes = [C.c_void_p]
    lib.close_cloud.restype = None
    lib.align_clouds.argtypes = [C.c_void_p,C.c_void_p,C.c_int,C.c_double,C.c_int,P64,P64,P64]
    lib.align_clouds.restype = C.c_int
    return lib


class Cloud:
    def __init__(self, points):
        self.handle = None
        self.points = np.ascontiguousarray(points,dtype=np.float32)
        if self.points.ndim != 2 or self.points.shape[1] != 3 or not np.isfinite(self.points).all():
            raise ValueError('invalid input points')
        self.handle = library().make_cloud(self.points,len(self.points))

    def __del__(self):
        if self.handle:
            library().close_cloud(self.handle)


@dataclass
class Alignment:
    matrix: np.ndarray
    count: int
    overlap: float
    rmse: float
    plane_rmse: float
    iterations: int
    converged: bool
    info: np.ndarray

    def observability(self,length=3.):
        scale = np.diag([1.,1.,1.,1./length,1./length,1./length])
        h = scale @ self.info @ scale/max(self.count,1)
        eigen, basis = np.linalg.eigh(h)
        # Translation after marginalizing rotation, in historical LiDAR axes.
        ht = h[:3,:3]-h[:3,3:]@np.linalg.pinv(h[3:,3:])@h[3:,:3]
        t_eigen,t_basis = np.linalg.eigh(ht)
        return eigen, basis, t_eigen, t_basis

    @property
    def rank_score(self):
        return float(self.rmse + .22*(1-self.overlap))


def valid_transform(m):
    return (m.shape==(4,4) and np.isfinite(m).all() and np.allclose(m[3],[0,0,0,1],atol=1e-9)
            and np.linalg.norm(m[:3,:3].T@m[:3,:3]-np.eye(3))<1e-5
            and np.linalg.det(m[:3,:3])>.9999)


def align(query, reference, initial, method='gicp', gate=1.0, iterations=30):
    if not valid_transform(initial):
        return None
    output = np.array(initial,dtype=np.float64,order='C',copy=True)
    info, stats = np.zeros((6,6)),np.zeros(6)
    mode = ('icp','plane','gicp').index(method)
    if library().align_clouds(query.handle,reference.handle,mode,gate,iterations,output,stats,info) != 1:
        return None
    if not valid_transform(output) or not np.isfinite(info).all() or not np.isfinite(stats).all():
        return None
    n,overlap,rmse,plane,it,converged=stats
    return Alignment(output,int(n),overlap,rmse,plane,int(it),bool(converged),info)


def initialize(older, query, heading, mode='combined'):
    relative = inv(older.lidar) @ query.lidar
    tilt = np.eye(4)
    tilt[:3,:3] = older.level.T @ rz(heading) @ query.level
    if mode == 'odometry':
        return relative
    if mode == 'combined':
        tilt[:3,3] = relative[:3,3]
    return tilt


class Submaps:
    def __init__(self, frames, settings):
        self.frames = frames
        self.voxel = settings['voxel']
        self.limit = settings['max_points']
        self.cloud = lru_cache(maxsize=48)(self.build)

    def build(self, center, count, latest):
        frame = self.frames[center]
        target = inv(frame.lidar)
        data = []
        for i in range(max(0,center-count//2),min(latest+1,center+count//2+1)):
            neighbor = self.frames[i]
            if neighbor is not None and neighbor.epoch == frame.epoch:
                data.append(transform(neighbor.filtered(),target@neighbor.lidar))
        return Cloud(downsample(np.concatenate(data),self.voxel,self.limit))
