from measure import *
def run(n):
 out=[];seg=[]
 for m in ('AB' if n in diag else 'B'):
  p=front(n,m);(r,),(q,t,paths)=compare(n,{m:(p,)})
  x=paths[m];d=x[:,2,3]-t[:,2,3];xx=t[:,0,3];y=t[:,1,3];rel=(q-q[0])*1e-9
  rot=x[:,:3,:3]@t[:,:3,:3].transpose(0,2,1);angles=Rotation.from_matrix(rot).as_rotvec()*180/np.pi
  step=np.diff(t[:,:3,3],axis=0);dz=np.einsum('ij,ij->i',rot[:-1,2,:]-[0,0,1],step)
  proj=np.r_[0,dz.cumsum()]
  slopes=np.polyfit(xx,d,1);a=np.corrcoef(xx,d)[0,1];b=np.corrcoef(rel,d)[0,1]
  tr=np.loadtxt(p/'scans.csv',skiprows=1,delimiter=',',usecols=[0,*range(31,37)]);tr=tr[np.rint(tr[:,0]*1e9).astype('i8').searchsorted(q)]
  u=up(p);gv=x[0,:3,:3]@frames(p,n)[0].lidar[:3,:3].T@u
  st=when(n,q,t);delta=[]
  if n not in runs:
   peak=q[np.argmax(xx)];st.update(out=(q<peak)&(rel>6),back=(q>=peak)&(rel<rel[-1]-3))
  if n in single or 'straight' in n:st['back'][:]=False
  for k in range(1,int(max(xx))):
   f=(xx>=k)&(xx<k+1);i=f&st['out'];j=f&st['back']
   if i.any() and j.any():delta.append(np.median(d[j])-np.median(d[i]))
  for tag,ix in st.items():
   if ix.sum()<2:continue
   seg.append(dict(run=n,mode=m,phase=tag,N=int(ix.sum()),rmse=np.mean(d[ix]**2)**.5,bias=d[ix].mean(),pitch_deg=np.median(angles[ix,1]),dzproj=proj[ix].mean(),mean_x=xx[ix].mean()))
  stat0=st['early'];stat1=st['end']
  rms0=np.mean(d*d)**.5;remain=np.mean((d-proj)**2)**.5
  out.append(dict(run=n,mode=m,slope=slopes[0]*1000,r_x=a,r_t=b,matched_return=np.median(delta) if delta else None,mean_abs_return=np.mean(np.abs(delta)) if delta else None,between_stops=np.median(d[stat1])-np.median(d[stat0]),z=rms0,projection_rmse=remain,pitch=np.median(angles[:,1]),projection_at_turn=proj[xx.argmax()],observed_at_turn=d[xx.argmax()],peak_step=max(abs(np.diff(d))),type='distance' if abs(a)>.9 and abs(a)>abs(b) else 'time_or_distance' if abs(b)>.85 else 'unresolved'))
  np.savetxt(D/(n+'_'+m+'_trajectory.csv'),np.column_stack([q,rel,xx,y,t[:,2,3],x[:,2,3],d,proj,np.gradient(t[:,2,3],rel),np.gradient(x[:,2,3],rel),angles,tr[:,1:],np.tile(gv,(len(q),1))]),fmt='%.15g',delimiter=',',comments='',header='ns,s,x,y,true_z,z,error,projection,true_vz,vz,roll_error,pitch_error,yaw_error,bgx,bgy,bgz,bax,bay,baz,start_up_x,start_up_y,start_up_z')
 return out,seg
if __name__=='__main__':
 with ProcessPoolExecutor(3) as pool:
  a,b=zip(*pool.map(run,diag+hold));save('mechanism.csv',sum(a,[]));save('signed_segments.csv',sum(b,[]))
