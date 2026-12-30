from stats import *
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
labels=[['工业园区','地下停车场','起伏道路','长距离隧道','仓储物流园'],['Industrial park','Parking garage','Rolling road','Long tunnel','Logistics park']]
names=dict(front=('原作者腿式融合前端','Leg-KILO front end'),on=('原作者腿式融合开启回环','Leg-KILO with loops'),off=('原作者腿式融合关闭回环','Leg-KILO without loops'),closed=('本文方法开启回环','Ours with loops'),open=('本文方法关闭回环','Ours without loops'))
titles=[('首个种子的子图增长','Submap growth for the first seed'),('真实回访与原作者回环入图','Revisit opportunities and Leg-KILO factors'),('回环开关对三维定位误差的影响','Effect of loop closure on position error'),('完整系统三维定位误差','Full-system position error'),('完整系统共同终点误差','Position error at the common endpoint'),('工业园区首包的瞬时位置误差','Position error on the first industrial route'),('分方向回访命中与困难负对','Revisit hits by direction and hard negatives'),('原作者同包重复运行的误差极差','Leg-KILO error range across repeated replays'),('局部前端的三维定位误差','Local front-end position error')]
titles.append(("回访区与路线位置","Revisit regions along the planned routes"))
def plot(j):
 tr=lambda a,b:[a,b][j]
 plt.rcParams.update({'font.family':tr('Noto Sans CJK JP','DejaVu Sans'),'axes.unicode_minus':False,'font.size':11,'axes.spines.top':False,'axes.spines.right':False,'text.color':'#193652'})
 p=Q/'figures'/['zh','en'][j];p.mkdir(exist_ok=True,parents=True)
 colors=['#286997','#d27328','#18846c','#945ba0','#9f4554'];marks='os^DX';patterns=['//','...','xx','--','++']
 def finish(f,ax,i,cols=2):
  ax.set_axisbelow(True);ax.grid(axis='y',alpha=.2);ax.set_ylim(bottom=0)
  f.suptitle(titles[i-1][j],fontsize=16,y=.97,weight='bold')
  ax.legend(ncol=cols,loc='upper center',bbox_to_anchor=(.5,1.23),frameon=False,fontsize=10)
  f.subplots_adjust(left=.11,right=.975,top=.74,bottom=.16)
  f.savefig(p/f'{i}.png',dpi=155,facecolor='white');plt.close(f)
 def bars(i,sets,yl,labs=labels[j],xl=tr('仿真环境','Simulated environment')):
  f,ax=plt.subplots(figsize=(11,5.9));x=np.arange(len(labs));w=.78/len(sets)
  for h,(lab,vals)in enumerate(sets):
   z=ax.bar(x+w*(h-(len(sets)-1)/2),vals,w*.93,label=lab,color=colors[h],edgecolor='#183448',hatch=patterns[h],linewidth=.65,alpha=.82)
   ax.bar_label(z,labels=[f'{v:.3g}'if isinstance(v,float)else str(v)for v in vals],padding=3,fontsize=8.5,rotation=90 if len(sets)>2 else 0)
  ax.set_xticks(x,labs);ax.set_xlabel(xl);ax.set_ylabel(yl)
  ax.set_ylim(0,max(.000001,max(max(a)for _,a in sets))*1.32)
  finish(f,ax,i)
 def curve(ax,i,x,y,lab):
  ax.plot(x,y,color=colors[i],lw=1.8,marker=marks[i],ms=5,mfc='white',markevery=(i*3,max(1,len(x)//11)),ls=['-','--','-.',':',(0,(5,3,1,3))][i],label=lab)
 f,ax=plt.subplots(figsize=(11,5.9))
 for h,s in enumerate(scenes):
  a=sel(read('growth'),run=s+'0')
  curve(ax,h,[0]+[float(r['progress']) for r in a],[0]+[1+int(r['id'])for r in a],labels[j][h])
 ax.axhline(51,color='#46515c',ls='--',label=tr('最低数量（51 个）','Minimum (51 submaps)'))
 ax.set_xlabel(tr('沿规划路线行进距离（米）','Distance along route (m)'));ax.set_ylabel(tr('已完成子图数量（个）','Completed submaps (count)'));finish(f,ax,1,3)
 bars(2,[(tr(a,b),[total([r for r in graphs if r['run'][:-1]==s],k)for s in scenes])for k,a,b in [('eligible','编号合格回访','Eligible revisits'),('candidates','配准候选','Candidates'),('edges','入图约束','Loop factors')]],tr('两个种子合计数量（个）','Total across both seeds (count)'))
 for i,g,key in [(3,'four','ate'),(4,'global_pair','ate'),(5,'global_pair','endpoint'),(9,'local','ate')]:
  bars(i,[(names[m][j],[float(sel(read('layouts'),group=g,mode=m,scene=s)[0][key])/1000 for s in scenes])for m in pairs[g]],tr('共同终点误差（米）','Endpoint error (m)')if i==5 else tr('三维均方根误差（米）','Position RMSE (m)'))
 f,ax=plt.subplots(figsize=(11,5.9))
 for h,m in enumerate(pairs['four']):
  a=sel(read('timeline'),run='industrial0',mode=m);curve(ax,h,[float(r['time'])for r in a],[float(r['error'])/1000 for r in a],names[m][j])
 ax.set_xlabel(tr('共同起点后的时间（秒）','Time from common start (s)'));ax.set_ylabel(tr('三维位置误差（米）','Position error (m)'));finish(f,ax,6)
 nr=read('negatives');dr=read('recall')[1:3]
 bars(7,[(tr('登记样本','Registered samples'),[int(r['events'])for r in dr]+[len(nr)]),(tr('原作者命中或负对入图','Leg-KILO hits or negative factors'),[int(r['native'])for r in dr]+[total(nr,'entered')]),(tr('本文回访命中','Our revisit hits'),[int(r['ours'])for r in dr]+[np.nan])],tr('样本数量（个）','Count'),tr(['同向回访','反向回访','原作者困难负对'],['Same direction','Reverse direction','Leg-KILO negatives']),tr('匹配类型','Match type'))
 bars(8,[(names[m][j],[float(sel(read('repeats'),mode=m,run=s+'0')[0]['span'])for s in scenes])for m in ['off','on']],tr('三维均方根误差极差（毫米）','Position RMSE range (mm)'))
 import json
 routes=json.load(open('configs/routes.json'))
 f,axs=plt.subplots(5,1,figsize=(11,10.4),sharex=True)
 for h,(ax,s)in enumerate(zip(axs,scenes)):
  c=routes[s+'0'];xy=np.array([c['start']]+c['targets']);arc=np.r_[0,np.linalg.norm(np.diff(xy,axis=0),axis=1).cumsum()]
  z=np.arange(arc[-1]+1)
  for b in [0,1]:
   ax.plot(z,np.interp(z,arc,xy[:,b]),color=colors[b],marker=marks[b],ms=4,markevery=32,ls=['-','--'][b],label=[tr('东西位置','East position'),tr('南北位置','North position')][b])
  for a,r in enumerate(sel(read('events_plan'),scene=s)):
   for b,k in enumerate(['history_m','query_m']):
    v=float(r[k]);ax.axvspan(v-6,v+6,color=colors[b+2],alpha=.23,label=[tr('历史区','History'),tr('回访区','Revisit')][b]if not a else None)
  ax.set_xlim(-2,640);ax.grid(alpha=.2);ax.set_ylabel(labels[j][h]+'\n'+tr('位置（米）','Position (m)'))
 axs[0].legend(loc='lower center',bbox_to_anchor=(.5,1.04),ncol=4,frameon=False)
 axs[-1].set_xlabel(tr('沿路线行进距离（米）','Distance along route (m)'))
 f.suptitle(titles[9][j],y=.985,weight='bold',fontsize=16);f.subplots_adjust(left=.14,top=.91,bottom=.07,right=.97,hspace=.26)
 f.savefig(p/'10.png',dpi=150);plt.close(f)
if __name__=='__main__':plot(0);plot(1)
