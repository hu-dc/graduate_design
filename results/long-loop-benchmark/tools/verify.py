from stats import *
import hashlib,json,yaml
def main():
 cfg=[]
 for mode in ['off','on']:
  x=yaml.safe_load((Q/'configs'/(mode+'.yaml')).read_text());assert x.pop('loop_closure_enable')==(mode=='on')
  assert x['loop_min_id_separation']==50 and x['loop_search_radius']==10
  cfg.append(x)
 assert cfg[0]==cfg[1]
 assert len(read("integrity"))==10
 for v in read("integrity"):assert v["integrity"]=="ok"and v["sha"]==sel(read("inputs"),run=v["run"])[0]["raw_sha"]
 assert len(names)==10 and len(scores)==140 and len(runs)==40
 assert len(read('crosscheck'))==210 and max(float(r['delta_mm'])for r in read('crosscheck'))<=1e-4
 assert len(read('repeats'))==10
 assert len(ev)==len(read('events_plan'))*2==24
 for r in read('inputs'):
  n=r['run']
  assert r['reason']=='complete'and r['streams']=='13'and r['reverse']==r['clock_back']=='0'
  assert len(sel(read('topics'),run=n))==13
  assert int(r['paired'])==int(sel(read('points'),run=n)[0]['matched'])
  assert len(sel(scores,group='four',run=n))==4
  assert len(sel(runs,run=n))==(2 if n.endswith('1')else 6)
  for x in sel(scores,run=n):
   assert int(x['valid'])==(float(x['coverage'])>=.95)
  for e in sel(ev,run=n):
   a=sel(read('event_pairs'),run=n,query=e['query_m'])
   assert int(e['eligible'])==any(int(v['gap'])>=50 for v in a)
   assert total(a,'returned')==int(e['returned'])
   assert total(a,'entered')==int(e['accepted'])
  for m in ['off','on','open','closed']:
   assert len(sel(read('timeline'),run=n,mode=m))>100
 for r in runs:
  a=sel(read('optimization'),run=r['run'],mode=r['mode'],rep=r['rep'])[0]
  assert a['logged']==r['edges']and a['optimized']=='1'
  assert r['exit']==r['pending']==r['trigger']=='0'and int(r['support'])>0 and r['consumed']=='1'
  if r['mode']=='off':assert int(r['edges'])==int(r['candidates'])==0
  else:
   z=sel(read('candidates'),run=r['run'],rep=r['rep'])
   assert len(z)==int(r['candidates']) and total(z,'valid')==total(z,'fetched')==int(r['edges'])
   assert all(float(i['initial_m'])<10 and int(i['j'])-int(i['i'])>=50 for i in z)
 print('Inputs, graph, common windows, counts and independent checks verified')
if __name__=='__main__':main()
