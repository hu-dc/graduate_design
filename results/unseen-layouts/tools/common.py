from pathlib import Path
import json,csv,sys,numpy as np
from scipy.spatial.transform import Rotation as Rot, Slerp
Q=Path.cwd()
D=Q/'data'
base=np.array([[-0.9655122329340933, 0.0, 0.26035769252054225, 0.28945], [0.0, 1.0, 0.0, 0.0], [-0.26035769252054225, 0.0, -0.9655122329340933, -0.046825], [0.0, 0.0, 0.0, 1.0]])
E=np.array([[-0.004590950586711939, -0.9901801048540347, -0.13972216403979346, -0.050233], [0.9985683180969721, 0.002907037320509953, -0.053412201106124574, 0.032472], [0.053293876437113315, -0.13976733912209155, 0.9887491358524849, 0.161842], [0.0, 0.0, 0.0, 1.0]])
bodyE=np.array([[-0.9655122329340933, 0.0, 0.26035769252054225, 0.31501999999999997], [0.0, 1.0, 0.0, 0.0], [-0.26035769252054225, 0.0, -0.9655122329340933, -0.089145], [0.0, 0.0, 0.0, 1.0]])
def read(p):
 with open(p)as f:return list(csv.DictReader(f))
def save(p,a):
 with open(p,'w') as f:
  w=csv.DictWriter(f,a[0]);w.writeheader();w.writerows(a)
def mat(a):
 x=np.tile(np.eye(4),(len(a),1,1));x[:,:3,3]=a[:,:3];x[:,:3,:3]=Rot.from_quat(a[:,3:7]).as_matrix();return x
def at(t,x,q,lim=.5):
 assert np.isfinite(x).all() and np.isfinite(t).all() and min(np.diff(t))>0
 k=np.clip(t.searchsorted(q),1,len(t)-1);mask=(q>=t[0]-2e-8)&(q<=t[-1]+2e-8)&((t[k]-t[k-1]<=lim+1e-8)|(abs(q-t[k])<2e-8)|(abs(q-t[k-1])<2e-8))
 y=np.tile(np.eye(4),(len(q),1,1));y[:,:3,:3]=Slerp(t,Rot.from_matrix(x[:,:3,:3]))(q.clip(t[0],t[-1])).as_matrix()
 y[:,:3,3]=np.array([np.interp(q,t,a)for a in x[:,:3,3].T]).T
 return y,mask
def rms(a):return np.mean(a*a)**.5
def score(n,m,t,T,X):
 y=T[0]@np.linalg.inv(X[0])@X;e=(y-T)[:,:3,3]*1000;z=e[:,2];a=np.linalg.norm(e,axis=1)
 arc=np.r_[0,np.cumsum(np.linalg.norm(np.diff(T[:,:2,3],axis=0),axis=1))]
 i=arc.searchsorted(np.arange(0,arc[-1]-10,.25));j=arc.searchsorted(arc[i]+10).clip(0,len(t)-1)
 revisit=''
 return dict(run=n,mode=m,N=len(t),start=t[0],end=t[-1],ate=rms(a),xy=rms(np.linalg.norm(e[:,:2],axis=1)),z=rms(z),mae=np.mean(abs(z)),peak=max(abs(z)),ten=rms(z[j]-z[i]) if len(i)else "",endpoint=a[-1],revisit=revisit),y
def metrics(n,m,t,T,x):
 r,y=score(n,m,t,T,x)
 i=np.arange(len(t));j=np.minimum(len(t)-1,t.searchsorted(t+.95));valid=np.abs(t[j]-t-1)<=.051
 i=i[valid];j=j[valid]
 rel=np.linalg.inv(T[j])@T[i]@np.linalg.inv(y[i])@y[j]
 r.update(rpe_mm=1000*rms(np.linalg.norm(rel[:,:3,3],axis=1)),rpe_deg=np.rad2deg(rms(Rot.from_matrix(rel[:,:3,:3]).magnitude())),pairs=len(i))
 return r
from scipy.optimize import linear_sum_assignment
from itertools import product
import struct,hashlib
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
scenes=list(json.loads((Q/'protocol/routes.json').read_text()))
def inputs(n):return Q/'inputs'/(n+'_l1')
def stream(n):return Q/'stream'/n
def layout(n):return Q
def trial(n,j,i):return Q/'benchmark'/n/f'{j}{i}'
def ref(n):
 a=np.load(inputs(n)/'reference.npz')['truth'];return a[:,0]*1e-9,mat(a[:,1:8])@base
def scans(n):
 q=[]
 with (inputs(n)/'cloud.bin').open('rb') as f:
  while a:=f.read(20):
   _,e,k=struct.unpack('<qqI',a);q.append(e*1e-9);f.seek(k*24,1)
 return np.array(q)
