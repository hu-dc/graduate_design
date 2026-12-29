"""Recalculate layout-balanced height and 3D medians using the standard library."""
from pathlib import Path
from statistics import median
import csv

def read(name):
    with (Path(__file__).resolve().parents[1]/'results/l'/name).open(encoding='utf8') as f:
        return list(csv.DictReader(f))

scores = read('scores.csv')
for row in read('overview.csv'):
    data = [r for r in scores if r['mode']==row['mode']]
    layouts = sorted({r['layout'] for r in data})
    assert len(layouts)==14
    values = []
    for field in ('z','xy','ate'):
        pairs = [[float(r[field]) for r in data if r['layout']==layout] for layout in layouts]
        assert all(len(pair)==2 for pair in pairs)
        result = round(median(map(median, pairs)), 2)
        assert result == float(row[field]), (field, row['name'], result)
        values.append(result)
    print(row['name'], *values)
