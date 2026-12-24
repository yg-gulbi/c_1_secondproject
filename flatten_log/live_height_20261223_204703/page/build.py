"""real_plan.json 에서 두 계획을 골라 page.html, sim.js, 사진과 함께 index.html 하나로 합친다."""
import base64, json, os
import cv2, numpy as np
D = os.environ['D']; P = json.load(open(D + '/real_plan.json')); Z = np.load(D + '/bed_map.npz')['z']; T = P['target']
pick = lambda m: sorted((r for r in P['runs'] if r['mode'] == m), key=lambda r: (-(r['ok'][-1] >= .95), round(sum(r['spill']), 1), len(r['acts'])))[0]
runs = []
for name, m in (('모든 방향', 'full'), ('길이 방향으로만', 'straight')):
    r = pick(m); print(name, 'seed', r['seed'], len(r['acts']), '번', round(r['ok'][-1], 4), '넘침', round(sum(r['spill']), 2), 'mL')
    runs.append(dict(name=name, target=T, z=np.round((Z - T) * 100).astype(int).ravel().tolist(), acts=r['acts'], ok=[round(x, 4) for x in r['ok']], push=[round(x, 2) for x in r['push']], spill=[round(x, 2) for x in r['spill']]))
    np.save(f'final_{m}.npy', np.array(r['last'])); json.dump((np.array(r['last']) - T).ravel().tolist(), open(f'final_{m}.json', 'w'))
json.dump(runs, open('runs.json', 'w'), ensure_ascii=False, separators=(',', ':'))
import zlib
for k, r in enumerate(runs):
    f = [np.fromfile(f'frames_{k}_{i}.bin', np.uint8).reshape(-1, 6080) for i in range(len(r['acts']) + 1)]; r['load'] = [json.load(open(f'frames_{k}_{i}.json')) for i in range(len(r['acts']))]
    x = np.concatenate(f); assert len(x) == 1 + sum(len(l) + 1 for l in r['load']); z = zlib.compress(np.diff(x, axis=0, prepend=np.zeros((1, 6080), np.uint8)).tobytes(), 9); r['frames'] = base64.b64encode(z).decode(); print(r['name'], len(x), '장면', len(z), 'bytes')
json.dump(runs, open('page_runs.json', 'w'), ensure_ascii=False, separators=(',', ':'))
im = cv2.imread(D + '/color.jpg')[200:500, 270:1080]; jpg = cv2.imencode('.jpg', im, [cv2.IMWRITE_JPEG_QUALITY, 78])[1].tobytes(); page = open('page.html').read()
for k, v in (('/*RUNS*/', open('page_runs.json').read()), ('/*PHOTO*/', 'data:image/jpeg;base64,' + base64.b64encode(jpg).decode())):
    assert page.count(k) == 1, k; page = page.replace(k, v)
open('index.html', 'w').write(page); print('사진', len(jpg), 'index.html', len(page.encode()), 'bytes')
