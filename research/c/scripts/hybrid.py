import numpy as np
def guided(z,av,origin,dx,ids,trust,ok):
 x=z['X'][:,:3,3];N=len(x);pl=z['plane'];t=z['ns'];w=z['w'];foot=z['foot'];u=z['u']
 # Refuse to establish elevation when there is no reliable initial reference
 biasfree=np.linalg.norm(pl[0,:3]-u)<.015 and pl[0,5]<.009 and pl[0,4]>=30
 gravity_step=np.einsum('ij,ij->i',av-origin,dx)
 gravity_step[(np.linalg.norm(dx,axis=1)>.18)|(np.diff(t,prepend=t[0])>300000000)]=0
 model=np.cumsum(gravity_step);blend=model.copy();joint=model.copy();anchor=model.copy()
 prev=None;ag=0.;aj=0.;aa=0.;last=False
 for ip,j in enumerate(ids):
  norm=pl[j,:3];gap=np.linalg.norm(norm-av[j]);flat=(gap<.012 and pl[j,5]<.009 and pl[j,4]>=30)
  lo=max(0,j-9);r=((foot[j]@norm+pl[j,3])*w[j]).sum()
  contact=trust[lo:j+1].mean()>=.4 and ok[j] and -.02<r<.065
  stop=ids[ip+1] if ip+1<len(ids) else N
  if prev is not None and flat and np.linalg.norm(x[j]-x[prev])<.95:
   raw=pl[j,3]-pl[prev,3]-(x[j]-x[prev])@origin
   innovation=raw-(model[j]-model[prev])
   if abs(innovation)<.022:
    ag+=innovation
    aj+=innovation*(1.0 if contact and last else .65)
    aa+=innovation*(1.0 if contact and last else 0.)
  prev=j if flat else None;last=contact
  blend[j:stop]+=ag;joint[j:stop]+=aj;anchor[j:stop]+=aa
 return {k:(v if biasfree else np.zeros(N)) for k,v in dict(hybrid=blend,support=joint,strict=anchor).items()}
