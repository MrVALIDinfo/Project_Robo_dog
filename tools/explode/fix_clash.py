"""Раздвигает крепёж в разобранном виде, чтобы болты и гайки не сидели внутри деталей и друг в друге.

1) python tools/explode/record.py <папка>            (приёмник, порт 8771)
2) открыть http://127.0.0.1:8765/index.html?fixfast   (вьювер считает пересечения в разобранном виде)
3) python tools/explode/fix_clash.py <папка>/f00000.png  -> поля xb/xn (мм) в 3d-viewer/parts/explode.json
Отчёт: before — что пересекалось, bad — что не удалось развести, partClash/pushes — детали друг в друге.
"""
import json, sys, os
res = json.load(open(sys.argv[1]))
P = os.path.join(os.path.dirname(__file__), '../../3d-viewer/parts/explode.json')
d = json.load(open(P))
for r in res['fix']:
    f = d['fasteners'][r['g']][r['i']]
    for k in ('xb', 'xn'):
        if r.get(k): f[k] = r[k]
json.dump(d, open(P, 'w'), ensure_ascii=False, indent=1)
print('крепёж:', len(res['fix']), '| пересекалось:', len(res['before']), '| не разведено:', len(res['bad']), '| детали друг в друге:', len(res['partClash']))
