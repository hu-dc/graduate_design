from pathlib import Path
import csv,json,hashlib
def table(f):return {r['run']:r for r in csv.DictReader(open(f))}
hist=table('../week21r/data/inputs.csv');old=table('../week21m/data/inputs.csv')
with open('data/raw.csv','w')as f:
 w=csv.writer(f);w.writerow(['run','present','bytes','sha','check'])
 for n,(d,k,z) in json.load(open('paths.json')).items():
  p=Path(hist[n]['raw']) if n in hist else Path('../week26/runs')/n/'raw/raw_0.db3'
  if not p.is_file():w.writerow([n,0,0,'','processed']);continue
  a=hashlib.sha256()
  with p.open('rb')as b:
   for s in iter(lambda:b.read(4194304),b''):a.update(s)
  h=a.hexdigest();v=old.get(n,{}).get('sha')
  if not v and (p.parent.parent/'audit.json').exists():v=json.load((p.parent.parent/'audit.json').open()).get('raw_sha')
  w.writerow([n,1,p.stat().st_size,h,'same' if v==h else 'new' if not v else 'different']);f.flush()
