from pathlib import Path
import json, numpy as np
G=Path(__file__).resolve().parents[3]/'worlds/week03'
C=Path(__file__).resolve().parents[1]/'configs'
def dump(path,obj):
 path.write_text(json.dumps(obj,indent=2,ensure_ascii=False)+'\n')

import math,subprocess,xml.etree.ElementTree as ET
from math import sin,cos,tan,atan,pi
from scipy.spatial.transform import Rotation
spec={}
for key,title,seed in [('levee','交替遮挡检修缓坡',21681),('elbow','不对称折角库道',21682)]:
 name='w21l_'+key;path=G/name/'scene.world';path.parent.mkdir(exist_ok=True)
 
 et=ET.parse(G/'w21c_gentle/scene.world');et.find('world').set('name',name);link=et.find('.//link');link.clear();link.set('name','fixed')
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
 x=-2;y=0;z=0;direction=1;start=[0,0];spawn=.323;length=0
 if key=='levee':
  strip(-3,4,0,0,0);strip(4,20,0,0,.24);strip(20,27,0,.24,.24)
  route=[[23,0],[0,0]];turn=1;segs=[[4,20,0,0,.24]]
  for i,a in enumerate([.1,3.2,7.8,13.1,19.4,22.7]):
   box(a,(-1)**i*1.83,1.25,2.1+i*.17,.17,2.6)
   box(a+.75,(-1)**(i+1)*1.82,.63,.24,.25,1.45)
  box(11,1.94,1.72,6,.13,.44);box(-2,0,1,.25,4,2);box(26,0,1,.25,4,2)
 else:
  strip(-5,29,6,0,0,26)
  route=[[21,0]]+[[21+2*cos(a),2+2*sin(a)]for a in np.linspace(-pi/2,0,6)[1:]]+[[23,15]]
  turn=len(route);route+=route[:-1][::-1]+[[0,0]];segs=[[0,23,0,0,0],[23,23,7,0,0]]
  box(9,-2.15,1.6,27,.14,3.2);box(9,1.65,1.25,23,.18,2.5)
  box(21.25,9,1.34,.16,14,2.68);box(25,8,1.75,.17,20,3.5)
  for a in [1,3,18.8,20.2]:box(a,-1.78,.8,.22,.35,1.6)
  for a in [4.7,10.8,13.7]:box(24.65,a,1,.3,.38,2)
  box(23,17,1.1,4,.18,2.2)
 data=ET.tostring(et.getroot());assert not path.exists() or path.read_bytes()==data
 path.write_bytes(data);subprocess.run(['gz','sdf','-k',str(path)],check=True)
 dump(path.parent/'geometry.json',dict(boxes=boxes,profile=prof,segments=segs))
 spec[key]=dict(world=name,title=title,seed=seed,scene='scene.world',speed=.26,turn=turn,targets=route,start=[0,0],yaw=0,spawn_z=.323,stops=[turn],duration=420,turnsign=1,profile=prof,segments=segs,weak=[],role='陌生验证')
dump(C/'routes.json',spec)
