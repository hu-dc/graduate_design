from stats import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
titles=[('不同传感器组合下的前端精度','Front-end accuracy across sensor suites'),('水平权重与回环的四组配对对照','Paired comparison of weighting and loop closure'),('全局轨迹的系统级对比','System comparison of global trajectories'),('涵洞往返过程的瞬时位置误差','Position error on the culvert return route'),('反向回访的检出与漏检','Detected and missed reverse revisits'),('同步彩色与深度输入的可用性','Availability of paired RGB and depth inputs'),('跨模态系统的轨迹可用率','Trajectory availability across sensor suites')]
titles.append(('曲线装卸平台的图像同窗对比','Curved dock on common image timestamps'))
labels=dict(zip(layouts,[('曲线装卸平台','Curved dock'),('连续阶壁泄水槽','Stepped flume'),('起伏管线涵洞','Undulating culvert')]))
names=dict(zip(modes+['off','on'],[('快速激光惯性里程计','FAST-LIO2'),('逐点激光惯性里程计','Point-LIO'),('腿式运动学激光惯性里程计','Leg-KILO'),('本文固定权重前端','Fixed weighting'),('本文自适应前端','Adaptive weighting'),('本文固定权重加回环','Fixed + loops'),('本文自适应加回环','Adaptive + loops'),('三维子图局部里程计','Cartographer local'),('三维子图全局优化','Cartographer 3D'),('纯激光局部里程计','KISS odometry'),('纯激光子图回环','KISS-SLAM'),('几何光流关闭腿速','GeoFlow-SLAM without leg velocity'),('几何光流开启腿速','GeoFlow-SLAM with leg velocity')]))
def plot(j):
 plt.rcParams.update({'font.family':['Noto Sans CJK JP','DejaVu Sans'][j],'axes.unicode_minus':False,'font.size':11,'axes.spines.top':False,'axes.spines.right':False,'text.color':'#193652','axes.titlepad':10})
 def tr(a,b):return (a,b)[j]
 p=Q/'figures'/['zh','en'][j];p.mkdir(exist_ok=True,parents=True)
 a=read('layouts');pal=['#8ab6dd','#efb66f','#c998b7','#68c3ad'];patterns=['///','xx','++','..']
 def bars(ax,ls,series,unit,fmt='%.1f'):
  x=np.arange(len(ls));w=.82/len(series)
  for i,(name,v)in enumerate(series):
   b=ax.bar(x+w*(i-(len(series)-1)/2),v,.94*w,color=pal[i],edgecolor='#213d59',hatch=patterns[i],label=name,lw=.85)
   ax.bar_label(b,fmt=fmt,fontsize=9,padding=4)
  ax.set_xticks(x,[labels[l][j] for l in ls]);ax.set_ylabel(unit);ax.set_ylim(0,max(1,ax.get_ylim()[1]*1.15))
 def finish(f,axs,i,cols=2):
  for ax in axs:ax.set_axisbelow(True);ax.grid(axis='y',color='#d9e1ec',lw=.7)
  f.suptitle(titles[i-1][j],fontsize=17,y=.974)
  f.legend(*axs[0].get_legend_handles_labels(),loc='upper center',bbox_to_anchor=(.5,.91),ncol=cols,frameon=False)
  f.tight_layout(rect=[.015,.015,.985,.79],w_pad=2,h_pad=1)
  f.savefig(p/f'{i}.png',dpi=180);plt.close(f)
 unit=tr('三维轨迹均方根误差（毫米）','3D trajectory RMSE (mm)')
 for i,ms in enumerate([['fast','point','leg10','open'],['fixed','open','fixed_loop','closed'],['kiss','carto','closed']],1):
  f,axs=plt.subplots(1,2,figsize=(12,6),gridspec_kw={'width_ratios':[1,1.92]})
  for ax,ls in zip(axs,[layouts[:1],layouts[1:]]):
   bars(ax,ls,[(names[m][j],[float(one(a,layout=l,mode=m)['ate'])for l in ls])for m in ms],unit,'%.0f'if i!=2 and len(ls)>1 else '%.1f')
  finish(f,axs,i,3 if i==3 else 2)
 t=read('timeline');f,axs=plt.subplots(2,1,figsize=(12,8),sharex=True)
 for ax,n in zip(axs,['vault0','vault1']):
  for m,c,s,mark in zip(['fixed','open','closed'],['#825099','#bd5215','#017b79'],['--',':','-'],['^','s','o']):
   b=sel(t,run=n,mode=m);ax.plot(val(b,'t'),val(b,'error'),s,color=c,label=names[m][j],marker=mark,markevery=45,ms=5,lw=1.7)
  ax.set_title(tr('物理种子 ','Physics seed ')+one(read('inputs'),run=n)['seed']);ax.set_ylabel(tr('位置误差（毫米）','Position error (mm)'));ax.set_ylim(bottom=0)
 axs[-1].set_xlabel(tr('距共同起始时刻的时间（秒）','Elapsed time from common start (s)'));finish(f,axs,4,3)
 def sums(k,col,l,**kw):return sum(val([x for x in sel(read(k),**kw)if x['run'][:-1]==l],col))
 f,ax=plt.subplots(figsize=(10,5.5));ls=['dock','vault']
 hits=[sums('counts','hits',l,mode='closed')for l in ls]
 bars(ax,ls,[(tr('本文回环命中','Detected'),hits),(tr('本文回环漏检','Missed'),[sums('counts','labels',l,mode='closed')-h for l,h in zip(ls,hits)])],tr('反向回访标签数（个）','Reverse revisit labels (count)'),'%.0f');finish(f,[ax],5)
 f,ax=plt.subplots(figsize=(10,5.5))
 bars(ax,layouts,[(tr('同步图像对','Synchronized frames'),[sums('texture','frames',l)for l in layouts]),(tr('独立检测超过五百个角点的图像','Frames with over 500 proxy keypoints'),[sums('texture','above500',l)for l in layouts])],tr('图像帧数（帧）','Frame count'),'%.0f');finish(f,[ax],6)
 if (D/'rates.csv').exists():
  f,ax=plt.subplots(figsize=(11,6))
  bars(ax,layouts,[(names[m][j],[100*sums('rates','admitted',l,mode=m)/6 for l in layouts])for m in ['off','on']],tr('通过共同时间窗检查的比例（%）','Common-window acceptance (%)'),'%.0f');finish(f,[ax],7)
  f,ax=plt.subplots(figsize=(11,6))
  a=read('visual_layouts');ls=[l for l in layouts if len(sel(a,layout=l))==4]
  bars(ax,ls,[(names[m][j],[float(one(a,layout=l,mode=m)['ate'])for l in ls])for m in ['off','on','open','closed']],unit,'%.2f');finish(f,[ax],8)
if __name__=='__main__':
 for j in [0,1]:plot(j)
