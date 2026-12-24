"""저장된 F5-7 전후 지도로, 깊이를 맞춘 뒤 남는 오차를 계산하고 a 의 그림을 새 형식으로 다시 그린다. 로봇 없음."""
import glob, json, os, sys, types, time, numpy as np
from dataclasses import replace
P = '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten'; sys.path[:0] = [P]
from paving_flatten import sand_sim as sim, stroke_node as sn
print(time.strftime('%F %T'))
for k in 'abc':
    f = sorted(glob.glob(f'{k}/node/*/result.json'))[-1]; r = json.load(open(f)); m = dict(np.load(f.replace('.json', '.npz'))); a = np.array(r['act']); p = sim.Params(clear=sn.CLEAR)
    m['fitted'] = sim.Bed(m['before'], sn.WALLS, replace(p, dig=r['dig'])).push(a).z; c = np.abs(m['expect'] - m['before']) > 0.5; rms = lambda e: float(np.sqrt((e[c] ** 2).mean()))
    print(f"{k}: 깊이 {r['dig']:.1f} 바뀐 칸 {c.sum()}개, 그대로 {rms(m['after'] - m['before']):.2f}, 예상 {rms(m['after'] - m['expect']):.2f}, 깊이를 맞춘 뒤 {rms(m['after'] - m['fitted']):.2f} mm", flush=True)
    if k == 'a': o = types.SimpleNamespace(out='a_redraw'); os.makedirs('a_redraw', exist_ok=True); sn.OneStroke.save(o, 'result', {**r, 'error_fitted': rms(m['after'] - m['fitted'])}, None, a, **m)
