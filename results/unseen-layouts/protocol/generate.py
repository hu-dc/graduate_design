from pathlib import Path
import json,sys,hashlib,csv
root=Path(__file__).resolve().parent
G=Path(sys.argv[1]).resolve() if len(sys.argv)==2 else None
if G:assert G.name=='week03' and G.is_dir()
C=root
def dump(path,obj):
 if path.name=='routes.json':assert json.loads((root/'routes.json').read_text())==obj
 elif G:path.write_text(json.dumps(obj,ensure_ascii=False,indent=2)+'\n')

import math,subprocess,xml.etree.ElementTree as ET
from math import sin,cos,tan,atan,pi

spec={}
for key,title,seed in [('dock','曲线装卸平台',26111),('flume','连续阶壁泄水槽',26221),('vault','起伏管线涵洞',26331)]:
 name='w26_'+key;path=(G or root)/name/'scene.world'

 et=ET.parse(root/'template.xml');et.find('world').set('name',name);link=et.find('.//link');link.clear();link.set('name','fixed')
 boxes=[];prof=[];points=[];h=0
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
 if key=='dock':
  route=[[2.4,.74],[5.1,-.62],[7.7,.35],[5.1,-.62],[2.4,.74],[0,0]]
  heights=[0,.018,-.006,.026,0,.009,-.009,.023,0,.019,0,.012,-.005,.018,0]
  for i in range(13):
   s=(-1)**i;y=s*(2.3+.4*sin(i));h=.65+.32*(i%4)
   box(-1+i*.84,y,h/2,.43+.13*(i%3),.48,h)
   box(-1+i*.84,y,h+.09,.84,.61,.18)
   for j in range(3):
    box(-1+i*.84,y-s*.25,.2+j*.2,.32,.03,.14)
    link.findall('visual')[-1].find('material/diffuse').text=['.1 .5 .9 1','.95 .9 .2 1','.2 .76 .4 1'][(i+j)%3]
  for x in [-2,10]:box(x,0,1,.25,6,2)
  box(4,-3.2,1.3,14,.16,2.6)
 elif key=='flume':
  route=[[4,.46],[8.7,-.49],[12,.2]]
  heights=[0,0]
  for s in [-1,1]:
   for i in range(3):box(6,s*(1.54+i*.43),.29+.58*i,80,.36,.58)
 else:
  route=[[3.7,-.32],[8.8,.33],[3.7,-.32],[0,0]]
  heights=[0,.011,.023,.003,-.008,.008,.022,0,.01,.028,.01,-.006,.009,.02,.008,0]
  for s in [-1,1]:
   box(4,s*1.74,1.3,80,.18,2.6)
   for j in range(3):box(4,s*(1.46+.06*j),.47+.48*j,80,.19,.16)
  box(4,0,2.55,80,3.6,.18)
 strip(-36,1,0,0,0,9)
 for i,(a,b)in enumerate(zip(heights,heights[1:])):strip(1+.46*i,1+.46*(i+1),0,a,b,9)
 strip(1+.46*(len(heights)-1),46,0,0,0,9)
 with (root.parent/'data/inputs.csv').open()as f:
  assert hashlib.sha256(ET.tostring(et.getroot())).hexdigest()==next(r['world']for r in csv.DictReader(f)if r['run']==key+'0')
 print(name,'verified')
 if G:
  path.parent.mkdir(exist_ok=False)
  et.write(path);subprocess.run(['gz','sdf','-k',str(path)],check=True)
 dump(path.parent/'geometry.json',dict(boxes=boxes,profile=prof))
 turn=len(route)//2 if key!='flume' else 99
 for i in range(2):
  spec[key+str(i)]=dict(world=name,title=title,seed=seed+i,scene='scene.world',speed=.31,turn=turn,targets=route,start=[0,0],yaw=0,spawn_z=.323,stops=[turn]if turn!=99 else [],duration=125,turnsign=1,profile=prof,segments=[],weak=[],role='独立泛化',rough=key!='flume',degenerate=key!='dock')
dump(C/'routes.json',spec)
