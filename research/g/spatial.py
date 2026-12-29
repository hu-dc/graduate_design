from score import *
def correct(q,b,e):
 X=b[:,:2,3]-b[0,:2,3];delta=e[:,2,3]-b[:,2,3]
 def fit(A,count):
  w=np.ones(len(A))
  for _ in range(count):
   y=A@np.linalg.solve((A.T*w)@A+np.eye(A.shape[1]),(A.T*w)@delta)
   w=1/(1+((delta-y)/.03)**2)
  return y
 s=fit(X,3);out={}
 for k,v in [('space',s),('onlyZ',s),('mix',0),('time',fit((q-q[0])[:,None]*1e-9,3)),('ls',fit(X,1))]:
  y=b.copy();y[:,2,3]+=v
  if k!='onlyZ':y[:,:2,3]=(b[:,:2,3]+e[:,:2,3])/2
  out[k]=y
 return out
a=[];h=[];j=[]
for n in ns:
 if n.startswith('gentle'):
  paths={}
  for k,p in [('B',R/'week21d/outputs/B'/n),('E',prevE/'outputs/cisplitwalkhighplane'/n)]:
   ex=f.frames(p,n)[0].extrinsic;t,x=f.scans(p,ex)
   if k=='B':q=t;T=f.gt(n,q,ex)
   assert np.array_equal(q,t)
   paths[k]=T[0]@np.linalg.inv(x[0])@x
 else:
  y=np.load(D/'formal'/n/'paths.npz');q=y['t'];T=y['truth'];paths={'B':y['B'],'E':y['E']}
 more=correct(q,paths['B'],paths['E'])
 rows=score(n,q,T,more);a+=rows
 if n.startswith('gentle'):
  print(n,rows[0],score(n,q,T,paths)[0]);assert rows[0]['pairs']==97
 else:
  h+=f.terrain(n,q,T,more)[0]
  for gate,es in edges(n,'B').items():
   for robust in (0,1):
    j.append(dict(score(n,q,T,{'space':solve(q,more['space'],es,robust)})[0],gate=gate,robust=robust))
 np.savez_compressed(Z/'data'/(n+'.npz'),t=q,xyz=more['space'][:,:3,3])
for name,rows in [('extra',a),('extra_height',h),('extra_joint',j)]:save(Z/('data/'+name+'.csv'),rows)
