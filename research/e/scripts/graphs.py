from base import *
import subprocess,time
from detector import Detector
from graph_io import build
from common import write_edges
def solve(out,g):
    out.mkdir(parents=True,exist_ok=True)
    cfg=js(W/'configs/graph_final.json')
    (out/'graph_input.txt').write_text(g)
    cmd=[str(W/'release/pose_graph'),'incremental',str(out/'graph_input.txt'),str(out/'trajectory.csv'),str(out/'updates.csv'),str(out/'cost.csv'),str(cfg['guard_jump_m']),str(cfg['guard_jump_deg'])]
    dump(out/'command.json',cmd)
    with (out/'solve.log').open('w') as log:subprocess.run(cmd,check=True,stderr=log,timeout=120)
def one(arg):
    n,m,recheck=arg
    p=front(n,'A' if m=='C' else 'B'+m[1:]) if m not in ('D2','D3') else U/'outputs'/('B'+m[1:])/n
    if m in ['reg','greg']:p=front(n,'B')
    out=front(n,'verify_'+m if recheck else m)
    if (out/'summary.json').is_file():return js(out/'summary.json')
    for _ in range(900):
        if (p/'done.json').exists() or (p/'keyframes/keyframes.csv').exists():break
        time.sleep(1)
    assert (p/'keyframes/keyframes.csv').exists()
    out.mkdir(parents=True,exist_ok=True)
    fs=[];edges=[];records=[];det=Detector(fs,js(W/'configs/loop_w18.json'))
    for f in frames(p,n,False):
        fs.append(f)
        diag,es=det.step(len(fs)-1);edges.extend(es)
        for d in diag['candidates']:d.pop('ms',None)
        records.append(dict(q=diag['q'],ranked=diag['ranked'],candidates=diag['candidates']))
    (out/'detector.json').write_text(json.dumps(records,default=lambda x:x.item()))
    write_edges(out/'candidates.jsonl',edges)
    cfg=js(W/'configs/graph_final.json')
    g,factors=build(fs,edges,cfg,weight=cfg['main_weight'],robust=True)
    solve(out,g)
    u=read(out/'updates.csv')
    loops=[x for x in u if x['kind']=='L']
    summary=dict(run=n,mode=m,kf=len(fs),ranked=sum(len(x['ranked']) for x in records),registered=sum(len(x['candidates']) for x in records),
                 **{'level_'+k:sum(c['level']==('LC-'+k) for x in records for c in x['candidates']) for k in 'ABCD'},
                 emitted_A=sum(e['accepted'] for e in edges),after_thin=len(loops),rejected=sum(x['status']!='committed' for x in loops),
                 committed=sum(x['status']=='committed' for x in loops),keyframes_sha=sha(p/'keyframes/keyframes.csv'),graph_sha=sha(out/'graph_input.txt'))
    dump(out/'summary.json',summary)
    print(n,m,recheck,summary['committed'],flush=True)
    return summary
if False:
    v='--verify' in sys.argv
    ns=check if v else six+[n for n in runs if n not in six]
    with ProcessPoolExecutor(4) as pool:
        results=list(pool.map(one,[(n,m,v) for n in ns for m in 'CD']))
    save('verify_funnel.csv' if v else 'loop_funnel.csv',results)
