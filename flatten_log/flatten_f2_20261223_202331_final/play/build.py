"""runs.json 에 쓸기별 넘침을 더하고 page.html 과 sim.js 를 index.html 하나로 합친다."""
import json, sys
import numpy as np
from paving_flatten import sand_sim as sim
from wall_check2 import TOP, settle
runs = json.load(open('runs.json')); old = json.load(open('wall_check2.json'))
for r in runs:
    r['spill'] = [round(x['spill_mL'], 2) for x in old if x['seed'] == r['seed']] if r['mode'] == 'full' else []
    if not r['spill']:
        z = np.array(r['z']).reshape(sim.SHAPE) / 100 + 14
        for a in np.array(r['acts']):
            f = np.arange(1, 13) / 12; b = np.repeat(a[None], 12, 0)
            b[:, 2:4] = a[:2] + f[:, None] * (a[2:4] - a[:2]); b[:, 6] = a[5] + f * (a[6] - a[5])
            r['spill'].append(round(float(max(settle(o, x, TOP)[1] for o, x in zip(sim.sweep(z, b)[0], b))), 2)); z = sim.step(z, a)[0]
    assert len(r['spill']) == len(r['acts']); print(r['name'], r['spill'])
    r.pop('mode', None)
page = open('page.html').read()
for k, v in (('/*RUNS*/', json.dumps(runs, ensure_ascii=False, separators=(',', ':'))), ('/*SIM*/', '\n' + open('sim.js').read())):
    assert page.count(k) == 1; page = page.replace(k, v)
open('index.html', 'w').write(page); print('index.html', len(page.encode()), 'bytes')
