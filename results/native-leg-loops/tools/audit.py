from stats import *
from pathlib import Path
import hashlib,re,json,subprocess
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
for w,k in [('week22','frozen'),('week21r','locked'),('week21r','auxiliary')]:subprocess.run(['sha256sum','--quiet','-c','data/'+k+'.sha'],cwd=Q.parent/w,check=True)
subprocess.run(['sha256sum','--quiet','-c','data/freeze.sha'],check=True)
assert not subprocess.check_output(['git','-C','upstream','diff','HEAD'])
runs=read('runs');src=[];checks=[]
for n,(d,k,z) in json.load(open('paths.json')).items():
 r=one(read('inputs'),run=n)
 for key,p in [('cloud',Path(d)/'cloud.bin'),('body',Path(k)),('ours',Path(z)),('truth',Path(d)/'reference.npz')]:assert sha(p)==r[key]
 for m in ['off','on','open','closed']:
  f=Q/'aligned'/f'{n}_{m}.npz'
  if not f.exists():assert n.startswith(('hold_13','hold_14'));continue
  with np.load(f)as a:
   e=a['error'];v=one(read('scores'),group='four',run=n,mode=m)
   err=abs(sum((x*x+y*y+z*z)for x,y,z in e)**.5/len(e)**.5-float(v['ate']))
   assert err<=1e-4;checks.append(dict(run=n,mode=m,delta=err))
for r in runs:
 d=Q/'out'/('_'.join([r[k]for k in ['run','mode','rep']]))
 l=(d/'log').read_text(errors='replace');assert l.count('Adding loop closure edge between')==int(r['edges'])
 assert l.count('LoopClosure verify [')==int(r['attempts'])
 assert 'FactorGraph optimization done' in l
 src.append(dict(run=r['run'],mode=r['mode'],rep=r['rep'],optimizations=l.count('FactorGraph optimization done'),verified=l.count('LoopClosure verify ['),added=l.count('Adding loop closure edge between'),lag=l.count('falling behind'),log=sha(d/'log')))
save('graph',src);save('crosscheck',checks)
fallback=re.findall('Key not found: (.*?), returning default: (.*)',(Q/'out/F01_on_0/log').read_text())
save('defaults',[dict(key=k,value=v)for k,v in fallback])
print(len(checks),len(src),sum(x['lag']for x in src))
