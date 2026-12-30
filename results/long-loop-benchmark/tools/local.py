from stats import *
import json,hashlib
save('points',[json.load(open(D/(n+'.check')))for n in names])
rows=[]
for n in names:
 z=Q/'release'/n
 def digest(p):return hashlib.sha256(p.read_bytes()).hexdigest()
 a=json.load(open(Q/'data/features'/n/'ready.json'))
 assert a['forbidden']==0
 rows.append(dict(run=n,frontend=digest(z/'est/scans.csv'),poses=digest(z/'poses.npz'),queries=digest(z/'queries.csv'),edges=digest(z/'edges.csv'),obs=digest(D/'features'/n/'observations_l1.bin'),phase=0))
save('ours',rows)
