from pathlib import Path
import json,subprocess,math,csv,sys,xml.etree.ElementTree as ET
from math import sin,cos,atan
G=Path.home()/'go2_gazebo/src/go2_gazebo/worlds/week03'
C=Path('configs')
def dump(p,z):p.write_text(json.dumps(z,ensure_ascii=False,indent=2)+'\n')
def save(k,a):
 with open('data/'+k+'.csv','w')as f:
  w=csv.DictWriter(f,a[0]);w.writeheader();w.writerows(a)
spec={};events=[];design=[]
cases=[
 ('industrial','工业园区',[[120,0],[120,90],[0,90],[0,0],[80,0]],[(12,432),(50,470)],500),
 ('parking','地下停车场',[[70,0],[70,80],[160,80],[160,0],[70,0],[0,0]],[(51,429),(20,460)],480),
 ('undulating','起伏道路',[[265,0],[0,0]],[(75,455),(35,495)],530),
 ('tunnel','隧道往返',[[305,0],[0,0]],[(85,525),(32,578)],610),
 ('logistics','仓储物流园',[[100,0],[100,110],[-25,110],[-25,0],[0,0],[70,0],[-20,0]],[(15,485),(48,518),(42,568),(12,598)],630)]
for idx,(key,title,route,ev,L) in enumerate(cases):
 name='w26c_'+key;path=G/name/'scene.world';path.parent.mkdir(exist_ok=True);assert not path.exists() and not Path('runs/industrial0').exists()
 et=ET.parse(Path(__file__).with_name('template.xml'));et.find('world').set('name',name);link=et.find('.//link');link.clear();link.set('name','fixed')
 boxes=[];prof=[]
 def box(x,y,z,dx,dy,dz,ry=0,rx=0,ground=False):
  ident=('ground' if ground else 'object')+str(len(boxes));boxes.append([x,y,z,dx,dy,dz,ry,rx,ground])
  for typ in ('collision','visual'):
   e=ET.SubElement(link,typ,name=ident)
   ET.SubElement(e,'pose').text=f'{x} {y} {z} {rx} {ry} 0'
   ET.SubElement(ET.SubElement(ET.SubElement(e,'geometry'),'box'),'size').text=f'{dx} {dy} {dz}'
   if typ=='collision':
    u=ET.SubElement(ET.SubElement(ET.SubElement(e,'surface'),'friction'),'ode')
    for label in ['mu','mu2']:ET.SubElement(u,label).text='1'
   else:ET.SubElement(ET.SubElement(e,'material'),'diffuse').text='0.52 0.55 0.58 1' if ground else '0.82 0.54 0.28 1'
 def strip(x1,x2,y,z1,z2,w=4,roll=0):
  a=atan((z2-z1)/(x2-x1));m=(x1+x2)/2;v=(z1+z2)/2
  prof.append([x1,x2,y,z1,z2,w,roll])
  box(m+.05*sin(a)*cos(roll),y+.05*sin(roll),v-.05*cos(a)*cos(roll),abs(x2-x1)/cos(a),w,.1,-a,roll,True)
 pts=[[0,0]]+route
 def point(t):
  for (x,y),(u,v)in zip(pts,pts[1:]):
   d=math.hypot(u-x,v-y)
   if t<=d:return x+(u-x)*t/d,y+(v-y)*t/d,(u-x)/d,(v-y)/d
   t-=d
  raise ValueError(t)
 assert sum(math.dist(x,y)for x,y in zip(pts,pts[1:]))==L
 for h,t in ev:
  x,y,a,b=point(h);u,v,c,d=point(t);assert math.hypot(u-x,v-y)<.01 and t-h>=330
  events.append(dict(scene=key,history_m=h,query_m=t,x=x,y=y,direction='same'if a*c+b*d>0 else 'reverse',half_width_m=6))
 if key=='undulating':
  heights=[0,0,.48,.52,.18,.14,.92,.92,.25,.30,.74,.53,.12,.42,0,0]
  for j in range(15):
   for i in range(4):
    def level(k):return heights[j]+(heights[j+1]-heights[j])*k/4+([0,.055,-.035,.044,0][k]if j not in (0,14)else 0)
    x=j*18+i*4.5;strip(x,x+4.5,0,level(i),level(i+1),15)
  strip(-25,0,0,0,0,15);strip(270,310,0,0,0,15)
  for i in range(43):
   x=i*6.5;box(x,(-1)**i*(3.2+sin(i)),1.1,1.2+i%3,.8,3.5+i%4*.45)
  for y in [-6,6]:box(132,y,1,310,.4,2.8)
 elif key=='tunnel':
  strip(-25,336,0,0,0,14)
  for s in (-1,1):
   box(153,s*3,1.8,360,.25,3.6);box(153,s*2.72,1.54,360,.26,.35)
  box(153,0,3.55,360,6.5,.2)
  for i in range(36):
   x=9*i
   if 106<x<148 or 210<x<243:continue
   box(x,(-1)**i*2.26,1.2,.95+.25*(i%3),.8,2.4)
   if not i%3:box(x,0,3,1.25,5.6,.6)
 else:
  strip(-55,216,50,0,0,178)
  for j,((x,y),(u,v))in enumerate(zip(pts,pts[1:])):
   if j>3:continue
   length=int(math.dist((x,y),(u,v)));dx=(u-x)/length;dy=(v-y)/length
   for k in range(7,length-6,[10,8,8,8,9][idx]):
    for s in [-1,1]:
     w=3.6 if key=='parking' else 4.2+.7*sin(k+s)
     a=x+dx*k-dy*w*s;b=y+dy*k+dx*w*s
     if key=='industrial':
      h=2+(k+j)%5;box(a,b,h/2,6 if dx else 2,2 if dx else 6,h)
      if s>0:box(a+dy,b-dx,1,.6,.6,2)
     if key=='parking':
      box(a,b,1.65,.6,.6,3.3)
      if (k+j+s)%3:box(a+dx*2.8,b+dy*2.8,.74,2 if dx else 4,4 if dx else 2,1.48)
     if key=='logistics':
      box(a,b,1.9,6 if dx else 2,2 if dx else 6,3.8)
      box(a+dy*s,b-dx*s,.65,1.4,1.4,1.3+.35*(k%3))
  if key=='parking':
   box(80,40,3.4,200,110,.2);box(31,5,1.5,52,.3,3)
   for x in range(5,60,8):box(x,8.6,1.65,.6,.6,3.3)
  if key=='industrial':
   for x in [12,50,105]:box(x,0,3.15,.6,9,.55)
  if key=='logistics':
   for y in range(12,100,10):box(40,y,2,90,1.7,4)
 # swept centerline clearance test at 0.25 m intervals
 margin=min(math.hypot(max(0,abs(x-a)-w/2),max(0,abs(y-b)-l/2)) for i in range(L*4+1) for x,y,_,_ in [point(i/4)] for a,b,z,w,l,h,_,_,ground in boxes if not ground and z-h/2<1.8)
 assert margin>1.2,(key,margin)
 et.write(path);subprocess.run(['gz','sdf','-k',str(path)],check=True)
 dump(path.parent/'geometry.json',dict(boxes=boxes,profile=prof))
 design.append(dict(scene=key,distance=L,clearance=margin,normal=int(L/5.6),sparse=int(L/29.2),first_return=ev[0][1],regions=len(ev)))
 for i in range(2):
  seed=261101+idx*100+i
  spec[key+str(i)]=dict(world=name,title=title,seed=seed,scene='scene.world',speed=.60,turn=1 if idx in [2,3]else 99,targets=route,start=[0,0],yaw=0,spawn_z=.323,stops=[1]if idx in [2,3]else [6]if idx==4 else [],duration=1800,turnsign=1,profile=prof,length=L,degenerate=idx==3,rough=idx==2)
dump(C/'routes.json',spec);save('events_plan',events);save('worlds',design)
