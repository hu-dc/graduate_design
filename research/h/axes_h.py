from graph_h import *
def audit(n):
 p=dest(n,G);d=Z/'graph'/n
 fs=frames(p,n);u=f.up(p)
 rows=[]
 for e in common.edges(d/'raw/candidates.jsonl'):
  if not e['accepted']:continue
  i,j=e['history_index'],e['query_index']
  v=(fs[i].lidar@matrix(e))[:3,3]-fs[j].lidar[:3,3]
  a=np.linalg.norm(v[:2])<=.25 and abs(v[2])<=.35
  b=np.linalg.norm(v-u*v.dot(u))<=.25 and abs(v.dot(u))<=.35
  rows.append(dict(run=n,i=i,j=j,local=int(a),gravity=int(b),changed=int(a!=b)))
 return rows
rows=sum([audit(n)for n in ns[2:]],[])
save(Z/'data/axes.csv',rows)
print(len(rows),sum(a['changed']for a in rows))
