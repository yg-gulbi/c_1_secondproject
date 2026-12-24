"""지금까지 모은 기록에서 지금 방식이 고른 쓸기의 모양. PPO 출력에 넣을 값을 정하기 위함. 로봇 명령 없음."""
import glob, time
import numpy as np
print('시작', time.strftime('%F %T'))
a, up = [], []
fs = sorted(glob.glob('/home/yg-gulbi/cobot2_ws/log/rl_first_20261224_1410/play0/*.npz'))
for f in fs:
    d = np.load(f); a.append(d['acts']); up.append(d['acts'][:, 5] - d['mean'][:len(d['acts'])])
a, up = np.concatenate(a), np.concatenate(up)
move = a[:, 2:4] - a[:, :2]; L = np.hypot(*move.T); way = np.degrees(np.arctan2(np.abs(move[:, 1]), np.abs(move[:, 0])))
y = np.radians(a[:, 4]); skew = np.degrees(np.arccos(np.clip(np.abs((np.column_stack([np.cos(y), -np.sin(y)]) * move).sum(1)) / np.maximum(L, 1e-9), 0, 1)))
print('기록 %d개, 쓸기 %d번' % (len(fs), len(a)))
print('좌우 기울기: 0.3도 넘는 것 %.0f%%, 크기 중앙 %.2f도 (0이 아닌 것만)' % (100 * (np.abs(a[:, 7]) > .3).mean(), np.median(np.abs(a[:, 7])[a[:, 7] != 0])))
print('시작과 끝 높이 차이: 0.3 mm 넘는 것 %.0f%%, 크기 중앙 %.2f mm (0이 아닌 것만)' % (100 * (np.abs(a[:, 6] - a[:, 5]) > .3).mean(), np.median(np.abs(a[:, 6] - a[:, 5])[a[:, 6] != a[:, 5]])))
print('이동 방향: 길이 쪽(0~20도) %.0f%%, 대각선 %.0f%%, 폭 쪽(70~90도) %.0f%%' % tuple(100 * m.mean() for m in (way < 20, (way >= 20) & (way < 70), way >= 70)))
print('길이 mm 10/50/90%%: %s, 날이 비스듬한 정도 도 50/90%%: %s, 날 높이 - 평균 mm 10/50/90%%: %s' % (np.percentile(L, [10, 50, 90]).round(), np.percentile(skew, [50, 90]).round(), np.percentile(up, [10, 50, 90]).round(1)))
print('끝', time.strftime('%F %T'))
