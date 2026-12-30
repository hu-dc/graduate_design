from pack import *
for n in js('configs/routes.json'):
 dst=D/(n+'.check')
 if dst.exists():continue
 while not (L/(n+'.packed')).exists():time.sleep(3)
 d=H/'runs'/n;a=js(d/'audit.json')
 db=sqlite3.connect(next((d/'raw').glob('*.db3')).as_uri()+'?mode=ro',uri=True)
 ids={i:k for i,k in db.execute("select id,name from topics where name like '%cloud%'")}
 raw={};masked=0;count=0;points=0
 for k,b in db.execute('select topic_id,data from messages where topic_id in (?,?)',tuple(ids)):
  s,v=struct.unpack_from('<iI',b,4);t=s*10**9+v
  if a['start_ns']<=t<a['end_ns']:raw.setdefault(t,{})[ids[k]]=b
 with open(inp(n)/'cloud.bin','rb')as f:
  while head:=f.read(20):
   t,e,N=struct.unpack('<qqI',head);p=np.frombuffer(f.read(24*N),dt)
   b=raw.pop(t);u=cloud(b['/utlidar/cloud']);v=cloud(b['/go2_fastlio2/cloud_self_filtered'])
   assert p.tobytes()==v.tobytes() and e==t+round(float(p['time'].max())*1e9)
   mask=~np.isfinite(p['x'])
   for x in 'xyz':u[x][mask]=p[x][mask];assert np.isnan(p[x][mask]).all()
   assert u.tobytes()==p.tobytes()
   count+=1;masked+=int(sum(mask));points+=N
 assert not raw and count==a['paired']
 db.close();dump(dst,dict(run=n,matched=count,total_points=points,masked=masked));print(n,count,masked,flush=True)
