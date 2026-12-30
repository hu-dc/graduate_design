from pathlib import Path
import csv,numpy as np
Q=Path.cwd();D=Q/'data'
def read(k):
 with (D/(k+'.csv')).open()as f:return list(csv.DictReader(f))
def save(k,a):
 with (D/(k+'.csv')).open('w')as f:
  w=csv.DictWriter(f,a[0],lineterminator='\n');w.writeheader();w.writerows(a)
def sel(a,**kw):return [r for r in a if all(r[k]==str(v)for k,v in kw.items())]
def val(a,k):return np.array([float(r[k])for r in a])
layouts=['dock','flume','vault']
groups=dict(all=layouts,rough=['dock','vault'],weak=['flume','vault'],both=['vault'])
modes='fast point leg10 fixed open fixed_loop closed local carto kisslocal kiss'.split()
keys='ate xy z endpoint rpe_mm rpe_deg'.split()
def med(a,k='ate'):return float(np.median(val(a,k)))
def one(a,**kw):
 b=sel(a,**kw);assert len(b)==1,kw
 return b[0]
def aggregate(a,ms):
 rows=[]
 for l in layouts:
  for m in ms:
   sub=[r for r in a if r['mode']==m and r['run'][:-1]==l]
   if len(sub)!=2:continue
   assert len(set(r['run']for r in sub))==2
   rows.append(dict(layout=l,mode=m,seeds=2,**{k:med(sub,k)for k in keys},minimum=min(val(sub,'ate')),maximum=max(val(sub,'ate'))))
 return rows
def compare(a,contrasts):
 rows=[]
 for m,bs in contrasts.items():
  for b in bs:
   for g,ls in groups.items():
    v=[]
    for l in ls:
     if sel(a,layout=l,mode=b)and sel(a,layout=l,mode=m):
      v.append(float(one(a,layout=l,mode=b)['ate'])-float(one(a,layout=l,mode=m)['ate']))
    rows.append(dict(method=m,reference=b,group=g,n=len(v),excluded=len(ls)-len(v),win=sum(x>1 for x in v),tie=sum(abs(x)<=1 for x in v),loss=sum(x< -1 for x in v),gain_mm=np.median(v)if v else ''))
 return rows
def main():
 a=read('scores');assert len(a)==66 and min(val(a,'coverage'))>=.95 and min(val(a,'valid'))==1
 for r in read('inputs'):
  b=sel(a,run=r['run']);assert {x['mode']for x in b}==set(modes)and len({(x['N'],x['start'],x['end'])for x in b})==1
 t=aggregate(a,modes);assert len(t)==33;save('layouts',t)
 save('effects',compare(t,dict(open=['fixed','fast','point','leg10'],closed=['open','fixed_loop','carto','kiss'],carto=['local'],kiss=['kisslocal'],fixed_loop=['fixed'])))
 save('summary',[dict(group=g,mode=m,n=len(ls),**{k:med([r for r in t if r['layout'] in ls and r['mode']==m],k)for k in keys})for g,ls in groups.items()for m in modes])
def visual():
 a=read('matched');tests=read('trials');assert len(tests)==36
 ms=['open','closed','off','on'];rows=[];rates=[]
 for r in read('inputs'):
  n=r['run'];trial=sel(tests,run=n);u=sel(a,run=n,group='main')
  for i,m in enumerate(ms[2:]):
   s=sel(trial,leg=i);assert len(s)==3
   rates.append(dict(run=n,mode=m,exits=sum(val(s,'exit')!=0),valid=int(sum(val(s,'valid'))),admitted=sum(x['mode'].startswith('geo')and int(x['mode'][-1])==i for x in u),min_coverage=min(val(s,'coverage')),max_coverage=max(val(s,'coverage')),known=sum(x['updates']!=''for x in s),updates=sum(int(x['updates'])for x in s if x['updates']!='')if any(x['updates']!=''for x in s)else ''))
  if not u:continue
  assert len({(x['N'],x['start'],x['end'])for x in u})==1 and min(val(u,'coverage'))>=.95
  for m in ms:
   v=[x for x in u if (ms[2+int(x['mode'][-1])]if x['mode'].startswith('geo')else x['mode'])==m]
   if v:rows.append(dict(run=n,mode=m,n=len(v),coverage=v[0]['coverage'],**{k:med(v,k) for k in keys},span=np.ptp(val(v,'ate'))))
 save('rates',rates)
 if rows:
  save('systems',rows);t=aggregate(rows,ms)
  if t:save('visual_layouts',t)
  save('visual_effects',compare(t,dict(closed=['on','off'],on=['off'])))
if __name__=='__main__':
 main()
 if len(read('trials'))==36:visual()
