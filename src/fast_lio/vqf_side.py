import time,os,numpy as np
from vqf import VQF
from scipy.spatial.transform import Rotation
def side(inp,out):
 start=time.perf_counter()
 imu=np.fromfile(inp/'imu.bin',dtype=[('t','i8'),('v','6f8')]);t=imu['t']*1e-9;a=imu['v']
 assert np.all(np.diff(t)>0)
 obj=VQF(.004);q=obj.updateBatch(a[:,:3].copy(),a[:,3:].copy())['quat6D']
 v=Rotation.from_quat(q[:,[1,2,3,0]]).as_matrix()[:,2,:]
 np.c_[t,v].tofile(out/'vqf.bin')
 return time.perf_counter()-start
