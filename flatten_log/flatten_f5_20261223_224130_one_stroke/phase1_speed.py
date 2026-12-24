"""1차 실기에서 실제로 쓴 속도(mm/s)를 기록의 위치와 시간으로 계산한다. 읽기만 한다."""
import csv, gzip, io, subprocess, time
import numpy as np
R = '/home/yg-gulbi/ws_cobot_pjt/C_1_project/ws_cobot_pjt'; print(time.strftime('%F %T'))
names = subprocess.run(['git', '-C', R, 'ls-tree', '-r', '--name-only', '4aaf831', 'logs/flatten'], capture_output=True, text=True).stdout.split()
for f in sorted(n for n in names if n.endswith('_drag/samples.csv.gz')):
    rows = list(csv.DictReader(io.StringIO(gzip.decompress(subprocess.run(['git', '-C', R, 'show', f'4aaf831:{f}'], capture_output=True).stdout).decode())))
    tk = next(k for k in rows[0] if k in ('t', 'time', 'stamp', 'ts', 'elapsed', 't_s')); v = []
    for s in sorted({x['stroke'] for x in rows}):
        g = np.array([[float(x[tk]), float(x['tcp_x'])] for x in rows if x['stroke'] == s and x['phase'] == 'drag' and x['tcp_x']])
        if len(g) > 20: m = slice(len(g) // 4, 3 * len(g) // 4); v.append(abs(np.polyfit(g[m, 0], g[m, 1], 1)[0]))
    print(f.split('/')[2], f'쓸기 {len(v)}번, 속도 중앙 {np.median(v):.1f} (최소 {min(v):.1f}, 최대 {max(v):.1f}) mm/s' if v else '자료 없음', flush=True)
