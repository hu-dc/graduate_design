from stats import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
zh=['丰富平地多纹理','丰富平地少纹理','丰富起伏多纹理','丰富起伏少纹理','退化平地多纹理','退化平地少纹理','退化起伏多纹理','退化起伏少纹理','雨水渠挡板','断续栈道','错位柱列','环形园区','双庭院','曲线平台','阶壁泄水槽','起伏涵洞']
en=['Rich flat / high texture','Rich flat / low texture','Rich rough / high texture','Rich rough / low texture','Weak flat / high texture','Weak flat / low texture','Weak rough / high texture','Weak rough / low texture','Canal barriers','Boardwalk','Offset pillars','Ring road','Courtyards','Curved dock','Stepped flume','Culvert']
names=dict(front=('原作者腿式融合前端','Leg-KILO front end'),on=('原作者开启回环','Leg-KILO with loops'),off=('原作者关闭回环','Leg-KILO without loops'),closed=('本文开启回环','Ours with loops'),open=('本文关闭回环','Ours without loops'),short=('原作者缩短子图间隔','Leg-KILO reduced gap'))
titles=[('前端三维定位误差','Front-end position error'),('完整系统三维定位误差','Full-system position error'),('完整系统共同终点误差','Position error at the common endpoint'),('回环开关对三维定位误差的影响','Effect of loop closure on position error'),('子图规模与原作者回环检索条件','Submap counts and original retrieval requirement'),('反向回访标签与检出数量','Reverse revisit labels and detections'),('环形园区的子图间隔诊断','Submap separation on the ring road'),('同包重复运行的误差与极差','Repeatability on identical input'),('涵洞往返的瞬时位置误差','Position error on the culvert return route')]
def plot(j):
 tr=lambda a,b:[a,b][j]
 plt.rcParams.update({'font.family':tr('Noto Sans CJK JP','DejaVu Sans'),'axes.unicode_minus':False,'font.size':11,'axes.spines.top':False,'axes.spines.right':False,'text.color':'#193652'})
 p=Q/'figures'/['zh','en'][j];p.mkdir(exist_ok=True,parents=True)
 pal=['#84b6dc','#edb56e','#6bc4ad','#c69ec9']
 def finish(f,axs,i,cols=2):
  for ax in axs:ax.set_axisbelow(True);ax.grid(axis='x'if i not in [7,9]else 'y',alpha=.25)
  f.suptitle(titles[i-1][j],fontsize=18,y=.97)
  f.legend(*axs[0].get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.91),ncol=cols,frameon=False)
  f.tight_layout(rect=[.01,.015,.99,.81],w_pad=2)
  f.savefig(p/f'{i}.png',dpi=165);plt.close(f)
 def bars(ax,lst,series,unit,fmt='%.1f'):
  y=np.arange(len(lst));w=.83/len(series)
  for i,(m,v)in enumerate(series):
   b=ax.barh(y+w*(i-(len(series)-1)/2),v,.95*w,label=m,color=pal[i],edgecolor='#264258',lw=.7,hatch=['///','xx','++','..'][i])
   ax.bar_label(b,fmt=fmt,padding=4,fontsize=9)
  ax.set_yticks(y,[[zh,en][j][ls.index(l)]for l in lst]);ax.invert_yaxis();ax.set_xlabel(unit);ax.set_xlim(0,max(1,ax.get_xlim()[1]*1.24))
 a=read('layouts');unit=tr('三维轨迹均方根误差（毫米）','3D trajectory RMSE (mm)')
 panels=[ls[:4]+ls[10:14],ls[4:10]+ls[14:]]
 for i,g,ms,key in [(1,'local',['front','open'],'ate'),(2,'global_pair',['on','closed'],'ate'),(3,'global_pair',['on','closed'],'endpoint'),(4,'four',['off','on','open','closed'],'ate')]:
  f,axs=plt.subplots(1,2,figsize=(14,11 if i==4 else 8))
  for ax,ll in zip(axs,panels):
   bars(ax,ll,[(names[m][j],[float(one(a,layout=l,mode=m,group=g)[key])for l in ll])for m in ms],unit if i!=3 else tr('共同终点位置误差（毫米）','Common endpoint error (mm)'))
  finish(f,axs,i)
 f,axs=plt.subplots(1,2,figsize=(13,7))
 for ax,ll in zip(axs,panels):
  bars(ax,ll,[(tr('单包最大子图数量','Maximum submaps per bag'),[max(int(x['nodes'])for x in sel(read('runs'),mode='on',rep=0)if layout(x['run'])==l)for l in ll]),(tr('编号差达到五十所需子图数','Minimum count for a gap of 50'),[51]*len(ll))],tr('子图数量（个）','Submap count'),'%.0f')
 finish(f,axs,5)
 f,ax=plt.subplots(figsize=(11,6));events=read('recall')
 bars(ax,['F01','F03','wall','pier','bay','dock','vault'],[(t,[sum(int(x[k])for x in events if layout(x['run'])==l)for l in ['F01','F03','wall','pier','bay','dock','vault']])for t,k in [(tr('真值标签','Ground truth'),'labels'),(names['on'][j],'author'),(names['closed'][j],'ours')]],tr('选定场景反向回访数量（个）','Reverse revisits in selected scenes (count)'),'%.0f');finish(f,[ax],6,3)
 for i,n,g,ms in [(7,'hold_11_21530','diagnostic',['off','short']),(9,'vault0','four',['on','open','closed'])]:
  f,axs=plt.subplots(2,1,figsize=(12,7),sharex=True)
  for ax in axs:
   for m,c,s,mk in zip(ms,['#235b96','#c85815','#007961'],['-','--','-.'],['o','s','^']):
    v=sel(read('timeline'),run=n,group=g,mode=m);t=val(v,'time');y=val(v,'error')
    if ax==axs[1] and i==9 and m=='on':continue
    if ax==axs[1] and i==7:
     if m=='off':base=y;continue
     y=y-base
    ax.plot(t,y,s,label=names[m][j],color=c,marker=mk,ms=4,markevery=max(1,len(t)//22),lw=1.6)
   ax.set_ylabel(tr('位置误差（毫米）','Position error (mm)'))
  axs[1].set_xlabel(tr('距共同起点的时间（秒）','Elapsed time (s)'))
  if i==7:axs[1].set_ylabel(tr('缩短间隔减关闭回环（毫米）','Reduced gap minus off (mm)'))
  else:axs[1].set_title(tr('本文两种配置局部放大','Detail for the two proposed configurations'))
  finish(f,axs,i,3)
 f,axs=plt.subplots(1,2,figsize=(13,6))
 for ax,ll in zip(axs,[['dock','hold_11'],['F07','vault']]):
  bars(ax,ll,[(names[m][j],[float(next(x['median']for x in sel(read('repeats'),mode=m)if layout(x['run'])==l))for l in ll])for m in ['off','on']],tr('三次运行误差中位数（毫米）','Median RMSE over three executions (mm)'))
  ax.set_title(tr('两种配置的极差均为零','Zero range for both modes'))
 finish(f,axs,8)
if __name__=='__main__':
 for j in [0,1]:plot(j)
