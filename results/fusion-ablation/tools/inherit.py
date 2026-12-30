from fixed import *
leg=[];hist=[];levels=[];records=[]
def keep(p):records.append(dict(file=str(p.relative_to(H0)),sha256=sha(p)))
for w in ['week21j','week21l','week21r']:
 for f in ['build/recursive_mapping','branches/estimator/src/terrain.cpp']:keep(H0/w/f)
for f in ['week22/tools/backend.py','week24/data/counts.csv','week23/data/front.csv','week21r/data/loops.csv','week21r/data/front.csv','week21r/data/joint.csv','plan/week25/README.md','week25/design.md']:keep(H0/f)
for n in primary:
 a=pick(read(H0/'week23/data/audit.csv'),run=n)
 for pre in ['','body']:
  p=[(Z if pre else M)/'outputs'/(pre+m)/n for m in 'AB']
  def cfg(d):
   if not pre:return json.loads((d/'complete.json').read_text())['args']
   return dict(x.split(':=',1)for x in json.loads((d/'command.json').read_text())if ':='in x)
  u,v=map(cfg,p)
  assert {k for k in set(u)|set(v) if u.get(k)!=v.get(k)}<={'leg_fusion.mode','research.output','research.observations','leg_fusion.csv_path'}
  assert u['leg_fusion.mode']=='disabled' and v['leg_fusion.mode']=='active' and not (p[0]/'fusion.csv').exists()
  imu=sha(Path(u['research.input'])/'imu.bin');assert imu==a['body_imu'if pre else 'imu']
  f=read(p[1]/'fusion.csv');k=sum(int(r['applied'])for r in f);assert k==int(a[pre+'B'])and k>0
  for i,m in enumerate('AB'):
   b=pick(read(H0/'week23/data/front.csv'),run=n,mode=pre+m)
   leg.append(dict(run=n,imu='body' if pre else 'lidar',imu_sha=imu,enabled=i,updates=i*k,**{w:b[w]for w in ['N','start','end','ate','xy','z','endpoint','rpe_mm','rpe_deg','pose_sha']}))
for module,w,f,stem,suffix,cnt,key in [('gravity','week21j','front','ciFsplitwalkhighplanefasteveryspectguard','novel','online','velocity'),('height','week21l','scores','ciFsplitwalkhighplanefasteveryspectguardheightonlycausal','noheight-audit','causal','dz')]:
 d=H0/w/'data';a,b,c=[read(d/(m+'.csv')) for m in [f,'height',cnt]]
 for m in [f,'height',cnt]:keep(d/(m+'.csv'))
 for r in subset(a,mode=stem+suffix):
  n=r['run']
  for enabled,mode in enumerate([stem+suffix,stem+'-audit']):
   t=pick(a,run=n,mode=mode);num=int(pick(c,run=n,mode=mode)[key]);assert (num>0)==bool(enabled)
   hist.append(dict(module=module,run=n,enabled=enabled,updates=num,**{k:t[k]for k in ['z','xy','ate','loop','pairs']}))
   for v in subset(b,run=n,mode=mode,required='True'):
    err=1000*(float(v['est'])-float(v['truth']));assert abs(err-1000*float(v['error']))<1e-5
    levels.append(dict(module=module,run=n,enabled=enabled,section=v['direction'],truth=1000*float(v['truth']),estimate=1000*float(v['est']),error=err,absolute=abs(err),limit=1000*float(v['lim']),passed=int(v['ok']=='True')))
for a in levels:
 b=next(r for r in levels if all(r[k]==a[k]for k in ['module','run','section']) and r['enabled']!=a['enabled']);assert abs(b['truth']-a['truth'])<1e-5
for f,r in [('leg',leg),('historical',hist),('levels',levels),('sources',records),('loops',read(R0/'data/loops.csv')),('stress',read(R0/'data/neg.csv')),('events',read(H0/'week24/data/ring_events.csv')),('inputs', [r for r in read(H0/'week24/data/inputs.csv')if r['run'] in test+hard])]:save(D/(f+'.csv'),r)
print(len(leg),len(hist),len(levels))
