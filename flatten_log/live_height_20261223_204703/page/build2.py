"""build2.py pick : 계획 두 개를 골라 runs.json 을 만든다.  build2.py page : 장면과 사진을 page.html 에 넣어 index.html 로 합친다."""
import base64, json, os, sys, zlib
import numpy as np
D = os.environ['D']; H = os.path.dirname(os.path.abspath(__file__))
if sys.argv[1] == 'pick':
    runs = []
    for name, m in (('모든 방향', 'full'), ('길이 방향으로만', 'straight')):
        P = json.load(open(f'{D}/real_plan_wall_{m}.json')); r = min(P['runs'], key=lambda r: (not r['flat'], r['lost'][-1] > .05, r['rmse'][-1]))
        runs.append(dict(name=name, flat=r['flat'], seed=r['seed'], target=P['target'], wall=P['wall'], acts=r['acts'], ok=[round(x, 4) for x in r['ok']], push=[round(x, 2) for x in r['push']], rim=[round(x, 3) for x in r['rim']], lost=[round(x, 3) for x in r['lost']]))
        print(name, 'seed', r['seed'], len(r['acts']), '번', round(r['ok'][-1], 4), '합격' if r['flat'] else '불합격', '블록 폭 오차', round(r['worst'][-1], 2), '벽 위', round(r['rim'][-1], 2), '밖', round(r['lost'][-1], 2))
    json.dump(runs, open(H + '/runs.json', 'w'), ensure_ascii=False); print('\n'.join(f'{k} {i}' for k, r in enumerate(runs) for i in range(len(r['acts']))), file=open(H + '/jobs.txt', 'w'))
else:
    runs = json.load(open(H + '/runs.json')); Z = np.load(D + '/bed_map.npz')['z']
    for k, r in enumerate(runs):
        f = [np.fromfile(f'{H}/f_{k}_{i}.bin', np.uint8).reshape(-1, 168 * 56) for i in range(len(r['acts']))]; e = [json.load(open(f'{H}/f_{k}_{i}.json')) for i in range(len(r['acts']))]; x = np.concatenate([f[0][:1]] + f); r['shots'] = [q['n'] for q in e]
        assert len(x) == 1 + sum(r['shots']) + len(e) and all(abs(q['ok'] - r['ok'][i + 1]) < 1e-3 and abs(q['amount'][0] - r['rim'][i + 1]) < 1e-2 for i, q in enumerate(e)), 'plan'      # 장면이 계획 계산과 같다
        z = zlib.compress(np.diff(x, axis=0, prepend=np.zeros((1, x.shape[1]), np.uint8)).tobytes(), 9); r['frames'] = base64.b64encode(z).decode(); print(r['name'], len(x), '장면', len(z), 'bytes, 가장 높은 값', x.max())
    runs[0]['z'] = np.round((Z - runs[0]['target']) * 100).astype(int).ravel().tolist(); page = open(H + '/page.html').read(); old = open(H + '/old_20261223_2058/index.html').read(); i = old.index('data:image/jpeg;base64,'); photo = old[i:old.index('"', i)]
    for k, v in (('/*RUNS*/', json.dumps(runs, ensure_ascii=False, separators=(',', ':'))), ('/*PHOTO*/', photo), ('/*WALLTEXT*/', open(H + '/walltext.html').read())):
        assert page.count(k) == 1, k; page = page.replace(k, v)
    open(H + '/index.html', 'w').write(page); print('index.html', len(page.encode()), 'bytes')
