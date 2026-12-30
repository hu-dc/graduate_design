from stats import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
titles=[('腿速开关对三维轨迹误差的影响','Effect of leg velocity on trajectory error'),('水平位移权重与场景几何','Horizontal weighting across geometry conditions'),('历史版本中的高度与重力消融','Vertical and gravity ablations in earlier versions'),('回访命中与位置混淆误收','Revisit recall and false accepts under aliasing'),('前端与回环的配对交互作用','Interaction between front end and loop closure'),('弱几何下的四格对照','Factorial comparison in weak geometry')]
route=['丰富平地多纹理','丰富平地少纹理','丰富起伏多纹理','丰富起伏少纹理','弱几何平地多纹理','弱几何平地少纹理','弱几何起伏多纹理','弱几何起伏少纹理','雨水渠平行挡板','断续遮挡栈道','错位柱列库道']
def plot(lang):
 j=int(lang=='en')
 def tr(a,b):return (a,b)[j]
 plt.rcParams.update({'font.family':tr('Noto Sans CJK JP','DejaVu Sans'),'axes.unicode_minus':False,'font.size':11,'axes.spines.top':False,'axes.spines.right':False})
 p=Q/'figures'/lang;p.mkdir(exist_ok=True,parents=True)
 def bars(ax,labels,series,title,ylabel,fmt='%.1f'):
  w=.82/len(series);x=np.arange(len(labels));mx=0
  for i,(m,v)in enumerate(series):
   b=ax.bar(x+(i-(len(series)-1)/2)*w,v,w*.94,label=m,edgecolor='#243650',color=['#89b7dc','#efad66','#74c6b2','#cd99ba'][i],hatch=['///','xx','++','\\\\'][i],linewidth=.7)
   mx=max(mx,max(v));ax.bar_label(b,fmt=fmt,fontsize=9,padding=3)
  ax.set_xticks(x,labels,fontsize=10);ax.set_ylim(0,max(mx*1.21,1));ax.set_ylabel(ylabel);ax.set_title(title,pad=10);ax.set_axisbelow(True);ax.grid(axis='y',alpha=.2)
 mm=tr('三维轨迹误差（毫米）','3D trajectory RMSE (mm)')
 ms=tr(['固定连续融合','几何自适应融合','残差权重融合','固定融合加回环','自适应融合加回环'],['Fixed continuous','Geometry adaptive','Residual weighting','Fixed with loops','Adaptive with loops'])
 for i,title in enumerate(titles):
  fig,axs=plt.subplots(1,1 if i==5 else 2,figsize=(13,6.1),squeeze=False);ax=axs[0,0]
  for b,a in enumerate(axs[0]):
   if i==0:
    g=['rich','weak'][b];bars(a,tr(['雷达惯导','机身惯导'],['Lidar IMU','Body IMU']),[(m,val(sel(read('velocity'),group=g),k)/(1000 if b else 1))for m,k in zip(tr(['关闭腿速','开启腿速'],['Without leg velocity','With leg velocity']),['off','on'])],tr(['丰富几何','弱几何'][b],['Rich geometry','Weak geometry'][b]),tr('三维轨迹误差（米）','3D trajectory RMSE (m)')if b else mm,'%.2f')
   if i==1:
    gs=['rich','transfer','pillar']if not b else ['weak']
    bars(a,tr(['丰富几何','扩展弱几何','错位柱列'],['Rich geometry','Additional weak','Pillars'])if not b else [tr('弱几何四包','Four weak conditions')],[(ms[k],[float(sel(read('summary'),group=g,mode=m)[0]['ate'])for g in gs])for k,m in enumerate(modes[:3])],'',mm)
   if i==2:
    bars(a,tr(['速度补偿重力','多尺度高度更新'],['Velocity compensation','Multiscale height']),[(m,val(sel(read('height'),scope='within',enabled=k),['z','loop'][b]))for k,m in enumerate(tr(['关闭模块','开启模块'],['Module off','Module on']))],tr(['高度均方根误差','往返高度不一致量'][b],['Height RMSE','Revisit height inconsistency'][b]),tr('误差（毫米）','Error (mm)'),'%.2f')
   if i==3:
    labs=tr(['仅配准','运动学\n门控','严格时序','延迟确认','位移核验'],['Registration','Kinematic\ngate','Strict\ntiming','Delayed','Displacement\ncheck'])
    if not b:bars(a,labs,[(m,100*val(sel(read('recall'),phase=k,group='all'),'rate'))for k,m in enumerate(tr(['主相位','错开一个关键帧'],['Primary phase','One-keyframe offset']))],tr('往返路线','Return routes'),tr('命中率（%）','Recall (%)'),'%.1f')
    else:
     y=val(sel(read('stress'),sub='both',family='alias'),'fp');bars(a,labs,[(tr('位置混淆','Aliasing'),y)],tr('位置混淆 · 727 对','Aliasing · 727 pairs'),tr('误接受数量（对）','False accepts (pairs)'),'%.0f')
   if i==4:
    for k,c,f in [(0,'#145994','-o'),(1,'#c64618','--^')]:
     v=[float(sel(read('summary'),group=['rich','weak'][b],mode=modes[x])[0]['ate'])for x in [k,k+3]]
     a.plot([0,1],v,f,color=c,lw=2,ms=8,label=ms[k]);a.set_xticks([0,1],tr(['关闭回环','开启回环'],['Loops off','Loops on']));a.set_xlim(-.2,1.2);a.grid(alpha=.2);a.set_ylabel(mm);a.set_title(tr(['丰富几何','弱几何'][b],['Rich geometry','Weak geometry'][b]))
   if i==5:
    bars(a,tr(['平地多纹理','平地少纹理','起伏多纹理','起伏少纹理'],['Flat, rich texture','Flat, sparse texture','Rough, rich texture','Rough, sparse texture']),[(ms[k],[float(sel(read('cells'),layout=l,mode=modes[k])[0]['ate'])for l in base[4:]])for k in [0,1,3,4]],'',mm)
  fig.suptitle(title[j],fontsize=18,y=.96);h,l=ax.get_legend_handles_labels();fig.legend(h,l,loc='upper center',bbox_to_anchor=(.5,.89),ncol=2 if len(l)==4 else len(l),frameon=False)
  fig.subplots_adjust(left=.08,right=.98,top=.73,bottom=.16,wspace=.25);fig.savefig(p/f'{i+1}.png',dpi=165);plt.close(fig)
if __name__=='__main__':
 for lang in ['zh','en']:plot(lang)
