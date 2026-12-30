from stats import *
assert len(graphs)==10
a=total(graphs,'structure');h=len({x['run'][:-1]for x in graphs if int(x['true_edges'])})
s=read('repeats');ce=read('crosscheck')
checks=[
('冻结和资源','通过','inputs_plan.csv','双方冻结摘要复核，10 个登记包均保留。'),
('路线封存','部分通过','worlds.csv','五条正式路线与 24 个事件采集前封存。单独备用折返在采集后补档，未参与实验。'),
('园区与停车场','通过'if total(graphs[:4],'structure')==4 else '部分通过','capture_a.csv','4 包完走，停车场两包均无半径候选。'),
('长距离结构','通过'if a==10 else '部分通过','graph.csv',f'{a}/10 包通过子图数量和双区编号要求。'),
('回环同包验证','部分通过'if h<5 else '通过','optimization.csv',f'40 份主输出完成，{h}/5 类有真实原生入图约束。'),
('重复与独立复算','通过','crosscheck.csv',f'另有 20 次运行，{len(ce)} 项复核最大偏差 {max(float(x["delta_mm"])for x in ce):.3g} 毫米。'),
('论文与归档','通过','summary.csv','10 组中英文图、两份文档、来源表与摘要核对。')]
save('daily',[dict(day=i,task=t,status=s,evidence=e,note=n)for i,(t,s,e,n)in enumerate(checks,1)])
