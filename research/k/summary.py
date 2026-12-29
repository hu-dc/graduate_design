from inspect_k import *
from collections import defaultdict
def data(k):return read(K/('data/'+k+'.csv'))
s=data('scores');h=data('height');b=data('bend');sp=data('spans')
modes=list(dict.fromkeys(a['mode']for a in s if a['run']==ns[2]))
def sel(r,m,**kw):return [a for a in r if a['mode']==m and all(a[k]==v for k,v in kw.items())]
def avg(r,k):return np.median([float(a[k])for a in r if a[k]])
def met(m,k):
 r=sel(s,m);return np.median([avg([a for a in r if a['layout']==l],k)for l in sorted(set(a['layout']for a in r if a[k]and a['run'] in ns[2:]))])
def vals(m):
 a=sel(h,m,required='True');assert len(a)==60
 return [round(x,2)for x in [*[met(m,k)for k in ['z','xy','ate','loop','weak']],avg(sel(s,m,layout='hold_07'),'weak'),sum(z['ok']=='True'for z in a),sum(z['ok']=='True'and abs(float(z['truth']))<.1 for z in a),1000*max(abs(float(z['error']))for z in a if z['layout']=='hold_04'),1000*avg([z for z in sel(sp,m,span='10')if z['run'].startswith('hold_04')],'rise')]]
v={m:vals(m)for m in modes}
if __name__=='__main__':
 for m in modes:print(m,v[m])
refs=['A','B','dr'];mrefs=refs+['Aloop','Bloop','C','E','front','adapt','yaw']
def compare(m,r):
 idx={(a['mode'],a['run']):float(a['ate'])for a in s}
 delta=[idx[r,n]-idx[m,n]for n in ns[2:]]
 d=np.array(delta).reshape(-1,2).mean(axis=1)
 return dict(mode=m,ref=r,improve=round(np.median(d),3),wins=sum(d>0),worst=round(-min(d),3),layout=ns[2+2*np.argmin(d)][:7])
def bend(m,k='horizontal'):
 return [round(avg(sel(b,m,segment=str(j),side=side),k),2)for side,j in [('out',0),('out',1),('out',2),('back',2),('back',1),('back',0)]]
if __name__=='__main__':
 save(K/'data/pairs.csv',[compare(m,r)for m in ['full','yawplus','frontplus']for r in mrefs])
