"""Read immutable exports; keep the online-facing frames separate from Gazebo truth."""
from dataclasses import dataclass
from pathlib import Path
import csv
import math

import numpy as np
from scipy.spatial.transform import Rotation

ROOT = Path(__file__).resolve().parents[1]
W17 = ROOT.parent/'week17'


def inv(m):
    out = np.eye(4)
    out[:3,:3] = m[:3,:3].T
    out[:3,3] = -out[:3,:3] @ m[:3,3]
    return out


def pose(xyz, xyzw):
    result = np.eye(4)
    result[:3,:3] = Rotation.from_quat(xyzw).as_matrix()
    result[:3,3] = xyz
    return result


def transform(points, matrix):
    return points @ matrix[:3,:3].T + matrix[:3,3]


def yaw(matrix):
    return math.atan2(matrix[1,0],matrix[0,0])


def rz(angle):
    return Rotation.from_rotvec([0.,0.,angle]).as_matrix()


def errors(a, b):
    e = inv(a) @ b
    return float(np.linalg.norm(e[:3,3])), float(np.rad2deg(Rotation.from_matrix(e[:3,:3]).magnitude()))


def pcd(path):
    with path.open('rb') as file:
        header = {}
        for raw in file:
            words = raw.decode('ascii').split()
            if words and not words[0].startswith('#'):
                header[words[0]] = words[1:]
            if words and words[0] == 'DATA':
                break
        if (header.get('DATA') != ['binary'] or header['FIELDS'][:3] != ['x','y','z']
                or set(header['SIZE']) != {'4'} or set(header['TYPE']) != {'F'} or set(header['COUNT']) != {'1'}):
            raise ValueError(f'{path}: invalid local PCD format')
        points = np.frombuffer(file.read(), '<f4').reshape(-1,len(header['FIELDS']))[:, :3].copy()
    if len(points) != int(header['POINTS'][0]) or len(points) < 12 or not np.isfinite(points).all():
        raise ValueError(f'{path}: invalid or incomplete points')
    return points


def downsample(points, size, limit=None):
    ids = np.floor(points/size).astype(np.int32)
    _, mapping, n = np.unique(ids,axis=0,return_inverse=True,return_counts=True)
    centers = (np.stack([np.bincount(mapping,weights=points[:,j]) for j in range(3)],axis=1)
               /n[:,None]).astype(np.float32)
    if limit and len(centers) > limit:
        indexes = np.random.default_rng(123).choice(len(centers),limit,replace=False)
        centers = centers[np.sort(indexes)]
    return centers


@dataclass
class Frame:
    id: int
    ns: int
    epoch: int
    lidar: np.ndarray
    extrinsic: np.ndarray
    imu: np.ndarray
    local_points: object
    fields: dict

    @property
    def cloud(self):
        return pcd(self.local_points) if isinstance(self.local_points, Path) else self.local_points

    @property
    def level(self):
        return rz(-yaw(self.lidar)) @ self.lidar[:3,:3]

    def filtered(self, radius=22.):
        points=self.cloud
        return points[np.sum(points**2,axis=1)<radius**2]


def values(row, prefix, names):
    return np.array([float(row[prefix+axis]) for axis in names])


def folder(run, variant='c2'):
    return (ROOT if run.startswith('w18') or variant!='c2' else W17)/'outputs'/variant/run


def parse_frame(path,row,run,lazy=False):
    if row['frame_id']!='utlidar_lidar' or row['odom_frame']!='odom_fast_lio2':
        raise ValueError(f'{run}: frame mismatch')
    for prefix in ('','lidar_in_imu_','relative_'):
        quaternion = values(row,prefix+'q','xyzw')
        if not np.isfinite(quaternion).all() or abs(np.linalg.norm(quaternion)-1) > 1e-4:
            raise ValueError(f'{run}: quaternion')
    imu = pose(values(row,'p','xyz'),values(row,'q','xyzw'))
    ext = pose(values(row,'lidar_in_imu_p','xyz'),values(row,'lidar_in_imu_q','xyzw'))
    key = int(row['id'])
    if row['cloud_local'] != f'clouds/{key}.pcd':
        raise ValueError(f'{run}: invalid PCD path')
    f = Frame(key,int(row['stamp_ns']),int(row['map_epoch']),imu@ext,ext,imu,
              (path/row['cloud_local']) if lazy else pcd(path/row['cloud_local']),row)
    if key < 0 or f.ns <= 0 or not np.isfinite(f.lidar).all():
        raise ValueError(f'{run}: invalid ID, time or pose')
    return f

def read(run, variant='c2'):
    path = folder(run,variant)/'keyframes'
    with (path/'keyframes.csv').open() as src:
        rows = list(csv.DictReader(src))
    frames = []
    for row in rows:
        f = parse_frame(path,row,run)
        key = f.id
        if frames and (key <= frames[-1].id or f.epoch < frames[-1].epoch
                       or (f.epoch == frames[-1].epoch and f.ns <= frames[-1].ns)):
            raise ValueError(f'{run}: IDs, timestamps or epochs out of order')
        frames.append(f)
    return frames


def reselect(frames, distance, angle, max_gap):
    """Down-selection of existing frames. Native selection changes use binary replay."""
    chosen = []
    for f in frames:
        if not chosen or f.epoch != chosen[-1].epoch:
            chosen.append(f)
            continue
        last = chosen[-1]
        dt = (f.ns-last.ns)*1e-9
        d, a = errors(last.imu,f.imu)
        if dt >= .5 and (d >= distance or a >= angle or dt >= max_gap):
            chosen.append(f)
    return chosen
