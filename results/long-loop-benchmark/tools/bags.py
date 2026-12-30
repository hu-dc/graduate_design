from pathlib import Path
import json,csv,yaml,sqlite3,hashlib
rows=[]
for n,c in json.load(open('configs/routes.json')).items():
 p=Path('runs')/n
 assert json.load(open(p/'completion.json'))['reason']=='complete'
 m=yaml.safe_load((p/'raw/metadata.yaml').read_text())['rosbag2_bagfile_information']
 db=p/'raw/raw_0.db3'
 with sqlite3.connect(db.resolve().as_uri()+'?mode=ro',uri=True)as con:
  assert con.execute('pragma integrity_check').fetchall()==[('ok',)]
  counts=dict(con.execute('select name,count(*) from topics join messages on topics.id=messages.topic_id group by name'))
  assert counts=={x['topic_metadata']['name']:x['message_count']for x in m['topics_with_message_count']}and len(counts)==13
  assert sum(counts.values())==m['message_count']
 a=json.load(open(p/'audit.json'))
 with db.open('rb')as f:
  h=hashlib.sha256()
  while b:=f.read(1<<20):h.update(b)
 assert h.hexdigest()==a['raw_sha'] and a['raw_bytes']==db.stat().st_size
 rows.append([n,m['message_count'],len(counts),'ok',h.hexdigest()]);print(n,'ok',flush=True)
with open('data/integrity.csv','w')as f:
 w=csv.writer(f);w.writerow(['run','messages','topics','integrity','sha']);w.writerows(rows)
