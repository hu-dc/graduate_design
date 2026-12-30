from pathlib import Path
import csv,json,math,hashlib
base=Path.home()/'go2_gazebo/src/go2_gazebo/worlds/week03'
routes=json.load(open('configs/routes.json'))
rows=[]
for n,c in routes.items():
 if n[-1]!='0':continue
 p=base/c['world'];geo=json.load(open(p/'geometry.json'))
 a=c['targets'][-1][0];b=115 if n.startswith('industrial')else a+50
 alt=[a,b,a-20 if a==80 else a];length=sum(abs(l-r)for l,r in zip(alt,alt[1:]))
 gap=min(math.hypot(max(0,abs(i/4-x)-dx/2),max(0,abs(y)-dy/2))for i in range(4*min(alt),4*max(alt)+1) for x,y,z,dx,dy,dz,ry,rx,g in geo['boxes']if not g and z-dz/2<1.2)
 assert gap>1.2 and 80<=length<=120
 r=dict(scene=n[:-1],recorded=False,added_m=length,clearance=gap,targets=[[v,0]for v in alt],note='采集完成后补档的备用折返，仅为几何检查。未用于录制、筛选或替换正式路线。')
 dest=p/'fallback.json';s=json.dumps(r,ensure_ascii=False,indent=2)+'\n'
 if dest.exists():assert s==dest.read_text()
 else:dest.write_text(s)
 rows.append([n[:-1],length,gap,hashlib.sha256(s.encode()).hexdigest(),'not_used'])
with open('data/fallback.csv','w')as f:
 w=csv.writer(f);w.writerow(['scene','m','clearance','sha','status']);w.writerows(rows)
