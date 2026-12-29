from base import *
def features(n):
 a=np.loadtxt(obs(n)/'contact_features.csv',skiprows=1,delimiter=',',usecols=[0,2,4,7,8,*[27+i*7 for i in range(4)],*[28+i*7 for i in range(4)],*[29+i*7 for i in range(4)]])
 age=np.min(np.where(a[:,13:]>0,a[:,9:13],100),axis=1)
 return a[:,0].astype('i8'),(a[:,1]==1)&(a[:,2]>=2)&(age>=.05)&np.isfinite(a[:,3]),np.c_[a[:,3],abs(a[:,5:9]).max(1)]
def apply(n):
 p=js(C/'adaptive.json');t,ok,x=features(n);k=np.where(~ok|(x>p['p99']).any(1),4,np.where((x>p['p90']).any(1),2,1))
 last=np.maximum.accumulate(np.where(k>1,t,0))
 k[(k==1)&(t-last<50000000)]=2
 np.savetxt(D/(n+'_scale.txt'),np.c_[t,k],fmt='%d')
if __name__=='__main__':
 a=np.vstack([x[o] for _,o,x in map(features,cal)])
 dump(C/'adaptive.json',dict(cal=cal,columns=['dv','max_abs_force_rate'],stable_age_s=.05,release_s=.05,count=len(a),p90=np.percentile(a,90,axis=0).tolist(),p99=np.percentile(a,99,axis=0).tolist()))
 for n in diag:apply(n)
