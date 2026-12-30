"""Rerender the original statistical sources in a separate directory."""
import sys,os
from pathlib import Path
import matplotlib as mpl
mpl.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.axes import Axes
from matplotlib.figure import Figure
import numpy as np
w=Path.cwd().name
file=Path(sys.argv[1]).resolve()
sys.path.insert(0,str(file.parent))
sys.argv=[str(file)]
root=Path(__file__).resolve().parents[1]/'charts'/w
original=Figure.savefig
line=Axes.plot
patterns=['///','\\\\','xxx','...','+++','ooo','---','|||','**','OO','//..','xx..','//++','--oo','||..','++xx','//oo','**..','//--','\\\\++']
def bar(ax,x,y,c,index,height=.58,label=None):
 ax.changed=True
 return ax.barh(y,x,height=height,color=mpl.colors.to_rgba(c,.84),edgecolor='white',hatch=patterns[index%len(patterns)],linewidth=.4,label=label,zorder=2)
def plot(self,x,*args,**kw):
 if args and np.size(x)==np.size(args[0])==1 and 'marker' in kw or (len(args)>1 and np.size(x)==1 and isinstance(args[1],str)):
  return bar(self,float(x),float(args[0]),kw.get('color','#076d84'),int(args[0]))
 return line(self,x,*args,**kw)
def scatter(self,x,y,*a,**kw):
 c=kw.get('color',kw.get('c','#365678'));mk=kw.get('marker','o');lab=kw.get('label');j=getattr(self,'number',0);self.number=j+1
 if np.size(x)==1:
  offset=abs(float(y)-round(float(y)))>.01
  return bar(self,x,y,c,int(y>round(y))if offset else int(y),.235 if offset else .57,lab)
 self.changed=True
 x=np.asarray(x);y=np.asarray(y)
 if w=='week22':
  if len(x)==4:return bar(self,x,y,c,j,.17,lab)
  return bar(self,x,np.mean(y)+np.linspace(-.089,.089,len(y)),c,j%2,.077,lab)
 if w=='week21d' and np.ptp(y)<.31 and lab is None:
  return bar(self,np.sort(x),np.mean(y)+np.linspace(-.29,.29,len(x)),c,j,.52/len(x),lab)
 if w=='week21e' or (w=='week21d' and lab) or (w=='week21m' and len(x)==3):
  ix=np.argsort(x)
  return line(self,x[ix],y[ix],marker=mk,color=c,label=lab,linewidth=1.6,ms=5,ls=['-','--','-.',':'][j%4])
 width=.067 if w=='week21n' else .13
 return self.bar(x,y,width,color=c,label=lab,hatch=patterns[j],edgecolor='white',linewidth=.45)
def output(fig,p,*a,**kw):
 p=Path(p)
 if not any(getattr(ax,'changed',False) for ax in fig.axes):return
 for ax in fig.axes:
  ax.set_axisbelow(True)
  if ax.get_xscale()=='linear' and ax.patches and ax.get_xlim()[0]>0:ax.set_xlim(left=0)
  if ax.get_xscale()=='log' and ax.patches:
   # Explicit log axis retained from the comparison to make outliers readable.
   ax.set_xlim(left=min(ax.get_xlim()[0],min([v.get_width() for v in ax.patches if v.get_width()>0]or[1])*.65))
 if w=='week22' and p.name=='5.png':
  ax=fig.axes[0];ax.set_xscale("linear");ax.set_xlim(0,1100)
  ax.set_xlabel(ax.get_xlabel().replace("，对数坐标","").replace(", log scale",""))
  fig.set_figheight(7)
  for r in ax.patches:
   ax.annotate(f"{r.get_width():.1f}",(r.get_width(),r.get_y()+r.get_height()/2),xytext=(5,0),textcoords="offset points",va="center",fontsize=8)
 out=root/p.parent.name/p.name;out.parent.mkdir(parents=True,exist_ok=True)
 kw.update(bbox_inches='tight',pad_inches=.25)
 original(fig,out,*a,**kw)
 print(out.relative_to(root),flush=True)
Axes.scatter=scatter;Axes.plot=plot;Figure.savefig=output
src=file.read_text().split(' grid=Image.new')[0]
if w=='week21e':
 src=src[:src.index(' destpath=')]+src[src.index('def getrun'):]
 src=src.replace(" save('figure_index.csv',index)","").replace(" ax.scatter(l,y,s=36"," #ax.scatter(l,y,s=36")
if w=='week21d':
 src=src.replace('h.append(Line2D(', 'h.append(mpl.patches.Patch(facecolor=c,edgecolor="white",hatch=patterns[len(h)],label=labels[m])) if name in ("seam","scenes","cost","ablation") else h.append(Line2D(')
 src=src.replace('a.scatter(u,np.zeros','a.scatter(u,np.zeros').replace('a.set_yticks([])','a.set_yticks([0,1],[labels["B"],labels["hybrid"]])')
if w=='week21m':src=src.replace('np.array([5,10,20])+.32*(i-2.5)','np.array([5,10,20])')
src=src.replace('ax.hlines(i,0,z,','ax.hlines(i,0,0,')
exec(compile(src,str(file),'exec'),dict(patterns=patterns,__name__='__main__',__file__=str(file)))
