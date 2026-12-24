"""1차 실기 7번 (30점 전후 실측 + 실행한 쓸기). git 기록에서 읽기만 한다. 높이는 같은 날끝 기준 Z(mm)."""
import csv, gzip, io, json, re, subprocess, itertools
import numpy as np
R = '/home/yg-gulbi/ws_cobot_pjt/C_1_project/ws_cobot_pjt'; LOG = R + '/logs/flatten/'
def raw(run, f, rev):
    return subprocess.check_output(['git', '-C', R, 'show', f'{rev}:logs/flatten/{run}/{f}']) if rev else open(LOG + run + '/' + f, 'rb').read()
RUNS = {'12-14 21시': ('20261214_205011_s04_surf', '20261214_205925_s04_drag', '20261214_210255_s04_surf', ''),
        '12-16 11시': ('20261216_115334_s04_surf', '20261216_120136_s04_drag', '20261216_120537_s04_surf', '4aaf831'),
        '12-16 18시': ('20261216_184257_s04_surf', '20261216_185119_s04_drag', '20261216_185719_s04_surf', '4aaf831'),
        '12-16 rl': ('20261216_190333_s04_surf', '20261216_191109_s04_drag', '20261216_191730_s04_surf', '4aaf831'),
        '12-16 anneal': ('20261216_192553_s04_surf', '20261216_193306_s04_drag', '20261216_193828_s04_surf', '4aaf831'),
        '12-16 local': ('20261216_194637_s04_surf', '20261216_195320_s04_drag', '20261216_195914_s04_surf', '4aaf831')}
def scan(run, rev):
    p = json.loads(raw(run, 'summary.json', rev))['points']; return {round(q['x']): q['z_contact'] if q['stop_reason'] != 'floor' else (q['z_contact'] or 7.2) for q in p if q['z_contact'] is not None or q['stop_reason'] == 'floor'}
def strokes(run, rev):
    out = []
    try: rows = list(csv.DictReader(io.TextIOWrapper(gzip.GzipFile(fileobj=io.BytesIO(raw(run, 'samples.csv.gz', rev))))))
    except Exception: rows = []
    for k, q in itertools.groupby(rows, key=lambda r: r['stroke']):
        s = [r for r in q if r['phase'] == 'drag']
        if s: out.append((float(s[0]['tcp_x']), float(s[-1]['tcp_x']), float(np.median([float(r['tcp_z']) for r in s]))))
    if not out:
        for l in json.loads(raw(run, 'run.json', rev))['config']['labels']:
            m = re.match(r'.*?_(\d+)to(\d+)_z([\d.]+)', l); out.append(tuple(map(float, m.groups())))
    return out
def load():
    D = []
    for n, (a, b, c, rev) in RUNS.items():
        A, C = scan(a, rev), scan(c, rev); xs = sorted(set(A) & set(C)); D.append(dict(name=n, x=np.array(xs, float), before=np.array([A[x] for x in xs]), after=np.array([C[x] for x in xs]), strokes=strokes(b, rev), floor=6.2))
    s = open('/home/yg-gulbi/ws_cobot_pjt/C_1_project/doc/flatten-algorithm/C1-sweep-121.html').read(); g = lambda k: json.loads(re.search(r'"%s":(\[[^\]]*\])' % k, s)[1]); i = np.argsort(g('xs'))
    st = json.loads(re.search(r'"steps":(\[.*?\])', s)[1]); o = 4.7                               # 121번은 TCP Z 라 날끝(TCP + 4.70)으로 바꾼다
    D.append(dict(name='121번', x=np.array(g('xs'), float)[i], before=np.array(g('before'))[i] + o, after=np.array(g('after'))[i] + o, strokes=[(q['x0'], q['x1'], q['z'] + o) for q in st], floor=6.2)); return D
if __name__ == '__main__':
    import os
    D = load(); P = []
    for d in D:
        lo, hi = d['x'].min(), d['x'].max(); print(f"{d['name']:12s} 점 {len(d['x'])} 쓸기 {len(d['strokes'])}  전 {d['before'].mean():.2f} ± {d['before'].std():.2f}  후 {d['after'].mean():.2f} ± {d['after'].std():.2f}  날 {min(s[2] for s in d['strokes']):.1f}~{max(s[2] for s in d['strokes']):.1f}  마지막 {tuple(np.round(d['strokes'][-1], 1))}")
        for x, b, a in zip(d['x'], d['before'], d['after']):
            z = [s[2] for s in d['strokes'] if min(s[0], s[1]) + 3 <= x <= max(s[0], s[1]) - 3]
            if z and 375 < x < 640: P.append((d['name'], x, b, a, min(z), z[-1], len(z)))
    n = np.array([p[0] for p in P]); P = np.array([p[1:] for p in P]); ex, r = P[:, 1] - P[:, 3], P[:, 2] - P[:, 3]; np.savez(os.path.dirname(os.path.abspath(__file__)) + '/points.npz', run=n, P=P)
    print('\n끝벽 근처를 뺀 점', len(P), ' (쓸고 난 높이 - 가장 낮게 지나간 날 높이)')
    for lo, hi in ((-20, -3), (-3, 0), (0, 2), (2, 4), (4, 7), (7, 12)):
        m = (ex > lo) & (ex <= hi); print(f'  처음에 날보다 {lo:4d}~{hi:3d} mm: {m.sum():3d}점  남은 높이 중앙 {np.median(r[m]):+.2f}  평균 {r[m].mean():+.2f}  표준편차 {r[m].std():.2f}  10~90% {np.percentile(r[m], 10):+.1f}~{np.percentile(r[m], 90):+.1f}') if m.any() else None
