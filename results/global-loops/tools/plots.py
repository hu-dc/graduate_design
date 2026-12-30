from stats import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
names={'open':('本文无回环前端','Proposed front end'),'closed':('本文反向核验回环','Proposed reverse loop closure'),'kisslocal':('纯激光局部里程计','KISS-SLAM local'),'kiss':('纯激光原生回环','KISS-SLAM global'),'local':('三维制图局部估计','Cartographer local'),'off':('三维制图关闭跨子图约束','Cartographer constraints off'),'carto':('三维制图默认门限','Cartographer default'),'high':('三维制图提高门限','Cartographer higher threshold')}
titles=[('反向回环对整段轨迹的影响','Effect of reverse loop closure on trajectory error'),('不同传感器系统的全局轨迹','Global trajectories with different sensor inputs'),('三维制图的跨子图约束消融','Cartographer inter-submap constraints'),('弱几何下的轨迹与终点误差','Trajectory and endpoint errors in weak geometry'),('等查询频率下的回访命中率','Revisit recall at equal query frequency'),('困难负样本中的误接受','False acceptances under negative-pair tests'),('纯激光原生回环的实际触发情况','Native loop edges in KISS-SLAM')]
titles.append(('回环修正前后的位置误差随时间变化','Position errors before and after loop closure'))
route=['丰富平地多纹理','丰富平地少纹理','丰富起伏多纹理','丰富起伏少纹理','弱几何平地多纹理','弱几何平地少纹理','弱几何起伏多纹理','弱几何起伏少纹理','雨水渠平行挡板','断续遮挡栈道','错位柱列库道','环形仓储园区','双庭院回访']
def plot(lang):
 j=int(lang=='en')
 def tr(a,b):return (a,b)[j]
 plt.rcParams.update({'font.family':tr('Noto Sans CJK JP','DejaVu Sans'),'axes.unicode_minus':False,'font.size':11,'axes.spines.top':False,'axes.spines.right':False})
 p=Q/'figures'/lang;p.mkdir(exist_ok=True,parents=True)
 def bars(ax,labels,series,title,ylabel,fmt='%.1f'):
  w=.82/len(series);x=np.arange(len(labels));mx=0
  for i,(m,v)in enumerate(series):
   b=ax.bar(x+(i-(len(series)-1)/2)*w,v,w*.94,label=names[m][j]if m in names else m,edgecolor='#243650',color=['#89b7dc','#efad66','#74c6b2','#cd99ba'][i],hatch=['///','xx','++','\\\\'][i],linewidth=.7)
   mx=max(mx,max(v));ax.bar_label(b,fmt=fmt,fontsize=9,padding=3)
  ax.set_xticks(x,labels,fontsize=10);ax.set_ylim(0,max(mx*1.21,1));ax.set_ylabel(ylabel);ax.set_title(title,pad=10);ax.set_axisbelow(True);ax.grid(axis='y',alpha=.2)
 def series(ms,ls,k='ate',scale=1):return [(m,[float(sel(read('layouts'),layout=l,mode=m)[0][k])/scale for l in ls])for m in ms]
 mm=tr('三维绝对轨迹误差（毫米）','3D trajectory RMSE (mm)')
 labels=tr(['平地\n多纹理','平地\n少纹理','起伏\n多纹理','起伏\n少纹理'],['Flat\nRich texture','Flat\nSparse texture','Rough\nRich texture','Rough\nSparse texture'])
 for i,title in enumerate(titles):
  fig,axs=plt.subplots(1,2 if i in [0,3,7]else 1,figsize=(13,6.1),squeeze=False);ax=axs[0,0]
  if i==0:
   for b,a in enumerate(axs[0]):bars(a,labels,series(['open','closed'],layouts[4*b:4*b+4]),[tr('丰富几何','Rich geometry'),tr('弱几何','Weak geometry')][b],mm)
  if i==1:
   ms=['closed','kiss','carto'];gs=['rich','weak','extended','ring']
   bars(ax,tr(['丰富几何','弱几何','扩展往返','同向环线'],['Rich geometry','Weak geometry','Additional returns','Same-direction loops']),[(m,[float(sel(read('summary'),mode=m,group=g)[0]['ate'])/1000 for g in gs])for m in ms],'',tr('三维绝对轨迹误差（米）','3D trajectory RMSE (m)'),'%.3f')
  if i==2:bars(ax,tr(route[-2:],['Warehouse circuit','Twin courtyards']),series(['local','off','carto','high'],layouts[-2:]),'',mm)
  if i==3:
   for a,k,t in zip(axs[0],['xy','endpoint'],[tr('水平轨迹','Horizontal trajectory'),tr('终点位置','Endpoint position')]):bars(a,labels,series(['open','closed'],layouts[4:8],k),t,tr('误差（毫米）','Error (mm)'))
  if i==4:
   gs=['rich','weak','extended','all'];bars(ax,tr(['丰富几何','弱几何','扩展往返','全部往返'],['Rich geometry','Weak geometry','Additional returns','All returns']),[(tr('起始关键帧查询','First keyframe phase')if u==0 else tr('错开一个关键帧','One-keyframe offset'),[100*float(sel(read('recall'),phase=u,group=g)[0]['rate'])for g in gs])for u in [0,1]],'',tr('正标签命中率（%）','Positive label recall (%)'),'%.2f')
  if i==5:
   bars(ax,tr(['自然候选（727 对）','位置混淆（727 对）','横漂注入（153 对）'],['Natural (727 pairs)','Aliasing (727 pairs)','Injected drift (153 pairs)']),[(t,[int(sel(read('stress'),sub='both',mode=m,family=f)[0]['fp'])for f in ['natural','alias','drift']])for t,m in zip(tr(['仅配准','运动学门控','延迟确认','冻结版位移核验'],['Registration only','Kinematic gate','Delayed confirmation','Frozen displacement check']),['single','gate','delayed','guard'])],'',tr('误接受负对数（对）','False accepts (pairs)'),'%.0f')
  if i==6:
   bars(ax,tr(['往返路线（14 包）','环形仓储园区（2 包）','双庭院回访（2 包）'],['Returns (14 bags)','Warehouse (2 bags)','Courtyards (2 bags)']),[(t,[sum(int(r[k])for r in sel(read('native'),mode='kiss')if layout(r['run'])in ll)for ll in [layouts[:11],layouts[11:12],layouts[12:]]])for t,k in zip(tr(['原生回环边','相对变换残差超限'],['Native loop edges','Large relative residuals']),['native','bad'])],'',tr('回环边数量（条）','Loop edges (count)'),'%.0f')
  if i==7:
   for a,n,t in zip(axs[0],['F01','F07'],tr(['丰富几何平地 · 多纹理','弱几何起伏 · 多纹理'],['Rich geometry, flat, rich texture','Weak geometry, rough, rich texture'])):
    r=sel(read('timeline'),run=n)
    for m,fmt,c in [('open','-o','#216498'),('closed','--^','#b74d17')]:
     a.plot(val(r,'seconds'),val(r,m),fmt,color=c,label=names[m][j],markevery=135,lw=1.35,ms=5)
    a.set_title(t);a.set_xlabel(tr('距共同起点的时间（秒）','Elapsed time (s)'));a.set_ylabel(tr('三维位置误差（毫米）','3D position error (mm)'));a.grid(alpha=.18);a.set_ylim(bottom=0)
  fig.suptitle(title[j],fontsize=18,y=.96);h,l=ax.get_legend_handles_labels();fig.legend(h,l,loc='upper center',bbox_to_anchor=(.5,.89),ncol=2 if len(l)==4 else len(l),frameon=False)
  fig.subplots_adjust(left=.08,right=.98,top=.73,bottom=.16,wspace=.25);fig.savefig(p/f'{i+1}.png',dpi=165);plt.close(fig)
if __name__=='__main__':
 for lang in ['zh','en']:plot(lang)
