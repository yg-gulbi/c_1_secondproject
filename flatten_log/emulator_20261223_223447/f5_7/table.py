"""F5-7 세 번의 요약. 날끝이 지나간 길은 노드가 남긴 robot.csv(가상 로봇이 알려 준 자세)로 계산한다. b 는 가상 자갈 프로그램이 끌 때 오류로 world.json 을 못 남겨 숨긴 값을 b.log 의 명령에서 읽는다."""
import csv, glob, json, re, sys, numpy as np
P = '/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten'; sys.path[:0] = [P, P + '/test']
from paving_flatten.height_map import posx_to_matrix
from world import AREA
for k in 'abc':
    n = list(map(float, re.findall(r'평균 ([\d.]+) 파고듦 ([\d.]+) 안식각 ([\d.]+) 카메라 높이차 ([\d.]+)', open(f'{k}/world.log').read())[0])); f = sorted(glob.glob(f'{k}/node/*/result.json'))[-1]; r = json.load(open(f)); a = np.array(r['act'])
    rows = list(csv.DictReader(open(f.replace('result.json', 'robot.csv')))); q = np.array([[float(x[f'pose{i}']) for i in range(1, 7)] for x in rows]); s = np.array([x['stage'] for x in rows]); j6 = np.array([float(x['joint6']) for x in rows])
    T = [posx_to_matrix(x) for x in q]; tip = np.array([t[:3, 3] + 47.3 * t[:3, 2] + [0, 0, 9.7] for t in T]); loc = AREA.to_local(tip)
    side = np.linalg.norm(np.diff(q[:, :2], axis=0), axis=1) > 0.02; low = np.flatnonzero(side & (q[1:, 2] < 181.5)); g = [x for x in np.split(low, np.flatnonzero(np.diff(low) > 20) + 1) if len(x)]
    b0, b1 = loc[g[0][0]], loc[g[0][-1] + 1]; line = a[2:4] - a[:2]; d = loc[g[0]][:, :2] - a[:2]; off = np.abs(d[:, 0] * line[1] - d[:, 1] * line[0]) / np.hypot(*line)
    print(f"{k}: 자갈 평균 {n[0]} 파고듦 {n[1]} 안식각 {n[2]} 카메라 높이차 {n[3]} | 숨긴 값 {n[1] + 9.7 - n[3]:.1f} 구한 값 {r['dig']:.1f} | 각도 {a[4]:.0f} 길이 {np.hypot(*line):.0f} mm 미는 양 {json.load(open(f.replace('result', 'plan')))['push_mL']:.1f} mL | "
          f"시작 차이 {np.abs(b0 - a[[0, 1, 5]]).max():.2f} 끝 차이 {np.abs(b1 - a[[2, 3, 6]]).max():.2f} 옆으로 벗어남 {off.max():.3f} mm | 낮은 옆 이동 {len(g)}번 ({s[g[0][0]]}) | 처음과 끝 자세 차이 {np.abs(q[-1, :3] - q[0, :3]).max():.3f} mm | 6번 축 {j6.min():.0f}~{j6.max():.0f} | 예상 오차 {r['error_expected']:.2f}, 그대로 {r['error_unchanged']:.2f} mm")
