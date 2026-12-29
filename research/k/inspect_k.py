import metrics_f as f
from base import *
J=R/'week21j/projection'
K=R/'week21k'
jm='ciFsplitwalkhighplanefasteveryspectguardheightonly-audit'
ns=[x['run'] for x in read(R/'week21g/data/inputs.csv')]
if __name__=='__main__':
 n=ns[14];p=J/'outputs'/jm/n
 e=f.frames(p,n)[0].extrinsic;t,x=f.scans(p,e)
 print(n,e,x[0],len(t))
 for file in ['fusion','guard','scans']:
  a=np.genfromtxt(p/(file+'.csv'),names=True,delimiter=',')
  print(file,len(a),a['t'][:3])
  for i in range(0,len(a)-390,400):
   print(i,np.round([a[k][i:i+400].mean()for k in {'fusion':['applied','zx','zy','hx','hy'],'guard':['weight','lambda'],'scans':['post_vx','post_vy']}[file]],4))
 print(f.template(n)['weak'])
