"""Recompute all published medians using only the anonymous results."""
from pathlib import Path
import csv
from statistics import median
root=Path(__file__).resolve().parents[1]/'results/benchmark'
def read(name):
    with (root/(name+'.csv')).open() as f:
        return list(csv.DictReader(f))
trials=read('trials')
assert len(trials)==24 and sum(int(r['valid'])for r in trials)==12
for r in read('system'):
    rows=[b for b in read('matched') if b['group']==r['group']and b['run']==r['scene']]
    m=r['mode']
    a=[b for b in rows if (b['mode']==m if m in ['open','closed'] else b['mode'].startswith('geo')and b['mode'][-1]==str(int(m=='on')))]
    assert len(a)==int(r['count'])
    for key in ('ate','xy','z','endpoint','rpe_mm','rpe_deg'):
        assert abs(median(float(b[key])for b in a)-float(r[key]))<1e-7
    print(r['scene'],m,r['group'],round(float(r['ate']),2))
assert len(read('verification'))==56 and max(float(r['delta_mm'])for r in read('verification'))<1e-6
