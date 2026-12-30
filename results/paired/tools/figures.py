from aggregate import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.ticker import FuncFormatter
names={'fast':('快速激光惯性里程计（FAST-LIO2）','FAST-LIO2'),'point':('逐点激光惯性里程计（Point-LIO）','Point-LIO'),'A':('本文基础激光惯导','Base lidar–inertial'),'B':('本文基础激光惯导加腿速','Base with leg velocity'),'bodyA':('本文机身惯导基线','Body IMU baseline'),'bodyB':('本文机身惯导加腿速','Body IMU with leg velocity'),'leg00':('腿式紧耦合关闭运动学','Leg-KILO without kinematics'),'leg10':('腿式紧耦合开启运动学','Leg-KILO with kinematics'),'open':('本文冻结前端（无回环）','Frozen front end, no loops'),'local':('Cartographer 局部轨迹','Cartographer local trajectory'),'aloam':('纯激光里程计（A-LOAM）','A-LOAM'),'closed':('本文完整回环系统','Proposed full system'),'off':('几何光流融合关闭腿速','GeoFlow-SLAM without leg velocity'),'on':('几何光流融合开启腿速','GeoFlow-SLAM with leg velocity')}
titles=[('同雷达与内置惯导的无回环前端','Loop-free front ends with the same lidar and lidar IMU'),('同机身惯导下的腿运动学消融','Leg kinematics with a shared body IMU'),('相同传感器来源下的融合方案','Fusion variants using the same sensor sources'),('跨传感器前端的短时相对误差','Short-term relative error across sensor configurations'),('重复仿真按布局聚合的前端误差','Front-end error by layout across repeated simulations'),('不同传感器组合的完整系统对照','Full systems with different sensor suites')]
def draw(lang):
 j=int(lang=='en')
 def tr(x,y):return (x,y)[j]
 plt.rcParams.update({'font.family':tr('Noto Sans CJK JP','DejaVu Sans'),'font.size':12,'axes.spines.top':False,'axes.spines.right':False,'axes.unicode_minus':False})
 path=Q/'figures'/lang;path.mkdir(exist_ok=True,parents=True)
 for i,ms in enumerate([['fast','point','A'],['bodyA','bodyB','leg00','leg10'],['A','B','open'],['fast','point','leg10','open'],['fast','open'],['closed','off','on']]):
  fig,axes=plt.subplots(1,2 if i<4 else 1,figsize=(13,6.4),squeeze=False)
  for side,ax in enumerate(axes[0]):
   log=(i<4 and side==1)or i==4
   if i<4:
    labels=tr(['平地 / 丰富纹理','平地 / 稀少纹理','起伏 / 丰富纹理','起伏 / 稀少纹理'],['Flat\nRich texture','Flat\nSparse texture','Rough\nRich texture','Rough\nSparse texture'])
    ax.set_title([tr('丰富几何','Rich geometry'),tr('弱几何','Weak geometry')][side],pad=12)
    values=[vector(m,'rpe_mm' if i==3 else 'ate')[side*4:side*4+4]for m in ms]
   elif i==4:
    labels=tr(['错位柱列库道','封闭双排管廊','镜像厂房侧门','断续遮挡栈道','雨水渠平行挡板'],['Staggered pillars','Double pipe gallery','Mirrored entrances','Occluded walkway','Parallel walls'])
    values=[[float(r[k]) for r in read('layouts')if r['candidate']=='open' and r['reference']=='fast']for k in ['baseline','ate']]
   else:
    labels=tr(['高纹理设备区','弱几何通廊'],['Textured equipment area','Weak-geometry corridor'])
    values=[[float(a['ate'])for a in read('system')if a['group']=='main'and a['mode']==m]for m in ms]
   if log:ax.set_yscale('log')
   width=.82/len(ms);x=np.arange(len(labels))
   for k,(m,v)in enumerate(zip(ms,values)):
    b=ax.bar(x+(k-(len(ms)-1)/2)*width,v,width*.92,color=['#619bd3','#f3b962','#69c2ac','#cc93bb'][k],hatch=['///','xx','..','\\\\'][k],edgecolor='#26394a',linewidth=.8,label=names[m][j])
    if i>=4:ax.bar_label(b,fmt='%.1f',padding=4,fontsize=11)
   ax.set_xticks(x,labels,fontsize=10)
   ax.yaxis.set_major_formatter(FuncFormatter(lambda v,_:f'{v:,.0f}'))
   ax.set_ylim((min(np.ravel(values))*.45,max(np.ravel(values))*2.6)if log else (0,max(np.ravel(values))*1.18))
   ax.set_ylabel((tr('一秒相对平移误差','1 s relative translation error')if i==3 else tr('三维绝对轨迹误差','3D trajectory RMSE'))+tr('（毫米）',' (mm)')+(tr(' · 对数刻度',' · log scale')if log else ''))
   ax.grid(axis='y',alpha=.22);ax.set_axisbelow(True)
  fig.suptitle(titles[i][j],y=.975,fontsize=19)
  fig.legend(*ax.get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.91),ncol=2 if len(ms)==4 else len(ms),frameon=False)
  fig.subplots_adjust(top=.74,bottom=.15,left=.09,right=.975,wspace=.29)
  fig.savefig(path/f'{i+1}.png',dpi=165);plt.close(fig)
if __name__=='__main__':
 for lang in ('zh','en'):draw(lang)
