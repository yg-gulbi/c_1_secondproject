"""06-1 깊이 단차를 블록 노드(paving_task block_place_stock)가 직접 잴 때 쓰는 계산. ROS·로봇 없음.

HMI [④ 단차 검사] → 블록 노드가 촬영 자세로 가서 깊이를 받음 → measure() → HMI 칸 값.
설정은 depth_step 과 같은 depth_step.yaml·inspect.yaml 을 쓴다. 허용값만 HMI 계획의 값(tol)으로 바꾼다.
허용값은 작업자가 고른다. 그래서 depth_step 과 달리 허용값 근처라고 판정을 미루지 않고, 잰 값이 허용값을 넘는지로 합격·불합격을 정한 뒤
오차 안에 있는 칸은 near(경계)로 알린다 (12-28: 허용 1.0 이면 재측정이 3~4칸씩 나왔고, 50장을 합쳐도 줄눈 6곳은 정해지지 않았음).
"""
import json
import os
import time

import cv2
import numpy as np
import yaml

from .depth_judge import DEFECT_KO, judge_depth
from .depth_step import OK, camera_pose, measure_aligned, moved, result_lines
from .depth_step_node import area_level, plan_view, scene
from .depth_step_view import render
from .hmi_state import J_FAIL, J_MEAS_FAIL, J_NOT_INST, J_PASS
from .repair_judge import MISSING, REPAIR
from .step_eval import PASS


JUDGE_KO = {J_PASS: '합격', J_FAIL: '불합격', J_MEAS_FAIL: '측정 실패', J_NOT_INST: '미설치'}


def cell_values(res, verdict, limit, placed=()):
    """칸 번호 → {'dz', 'judge', 'reason', 'near'}. near: 잰 값이 허용값에서 오차 안이라 다시 재면 판정이 바뀔 수 있음. dz 는 이웃 칸과의 단차 중 가장 큰 것 (+ 면 이 칸이 높음), 문제 칸이면 판정 근거가 된 단차."""
    steps = {c['cell_id']: [] for c in res['cells']}
    for j in res['joints']:
        if j['status'] == OK and j['worst_mm'] is not None:
            steps[j['cell_a']].append(j['worst_mm'])
            steps[j['cell_b']].append(-j['worst_mm'])
    out = {}
    for c in verdict['cells']:
        n, v = c['cell_id'], c['verdict']
        ev = [e['value'] for e in c['evidence'] if 'neighbor' in e and e['value'] is not None]
        vals = ev if v != PASS and ev else steps[n] if v == PASS else []
        dz = max(vals, key=abs) if vals else None
        why = ' '.join(DEFECT_KO[d] for d in c['defects']) or None
        near = v not in (PASS, REPAIR) and bool(ev) and all(e['rule'] == 'joint' for e in c['evidence'])
        if v == PASS:
            judge = J_PASS
        elif near:
            judge = J_FAIL if abs(dz) > limit else J_PASS
            why = None if judge == J_PASS else DEFECT_KO['STEP_HIGH' if dz > 0 else 'STEP_LOW']
        elif v == REPAIR:
            judge = J_NOT_INST if MISSING in c['defects'] and n not in placed else J_FAIL
        else:
            judge, why = J_MEAS_FAIL, '못 잼'
        out[n] = {'dz': None if dz is None else round(float(dz), 2), 'judge': judge, 'reason': why, 'near': near}
    return out


def value_lines(cells):
    """터미널에 보일 칸별 판정. 여유 있게 합격한 칸은 안 적는다."""
    return [f"  {n}번 → {JUDGE_KO[c['judge']]}" + (f" ({c['reason']})" if c['reason'] else '') + (f" {c['dz']:+.2f} mm" if c['dz'] is not None else '')
            + (', 경계' if c['near'] else '') for n, c in sorted(cells.items()) if c['judge'] != J_PASS or c['near']]


def summary(cells, limit):
    n = {k: sum(c['judge'] == k for c in cells.values()) for k in JUDGE_KO}
    near = [str(k) for k, c in sorted(cells.items()) if c['near']]
    return f'허용 {limit:.1f} mm, ' + ', '.join(f'{JUDGE_KO[k]} {q}칸' for k, q in n.items() if q) + (f" (경계 {', '.join(near)}번)" if near else '')


class DepthInspect:
    """설정은 만들 때마다 새로 읽는다."""

    def __init__(self, hand_eye, config_dir=None):
        if config_dir is None:
            from ament_index_python.packages import get_package_share_directory
            config_dir = os.path.join(get_package_share_directory('paving_inspect'), 'config')
        self.hand_eye = hand_eye
        self.cfg, self.insp = (yaml.safe_load(open(os.path.join(config_dir, f), encoding='utf-8')) for f in ('depth_step.yaml', 'inspect.yaml'))

    @property
    def frames(self):
        return self.cfg['camera']['frames'], self.cfg['camera']['frame_gap_s']

    def view(self, area, code):
        """촬영 자세 (TCP posx), 속도, 가속도, 멈춘 뒤 기다릴 시간. 작업 범위 밖이면 ValueError."""
        frame = scene(self.insp, area, [], code, self.cfg['layout'])[1]
        v = self.cfg['view']
        return plan_view(self.insp, frame, self.cfg, self.hand_eye), v['vel'], v['acc'], v['settle_s']

    def measure(self, area, code, tol, depths, K, before, after, placed=(), save=True):
        """before, after: 촬영 앞뒤 TCP posx. 반환 {'cells', 'summary', 'lines', 'file'}."""
        cam = self.cfg['camera']
        mm, deg = moved(before, after)
        if mm > cam['still_mm'] or deg > cam['still_deg']:
            raise RuntimeError(f'촬영 중 로봇이 움직임: {mm:.2f} mm, {deg:.2f}°')
        cells, frame, block = scene(self.insp, area, [], code, self.cfg['layout'])
        T = camera_pose(before, 0.0, self.hand_eye)
        joint = dict(self.cfg['joint'], limit_mm=float(tol))
        res, at = measure_aligned(depths, K, T, cells, frame, block, self.cfg['surface'], joint, area_level(self.cfg['level'], area),
                                  self.cfg['align'], cells)
        verdict = judge_depth(res, joint['limit_mm'], 99)        # 재측정 횟수는 HMI 가 셈
        values = cell_values(res, verdict, joint['limit_mm'], placed)
        out = {'cells': values, 'lines': result_lines(res) + value_lines(values), 'file': None}
        if res['level']['status'] != OK:
            out['summary'] = f"블록 면을 찾지 못함 ({res['level']['reason']}) → 모두 측정 실패"
        else:
            out['summary'] = summary(values, joint['limit_mm'])
        if save:
            try:                                                 # 기록이 실패해도 결과는 보여 준다
                out['file'] = self._save(area, code, depths, K, T, at, frame, block, res, verdict, joint, values)
            except Exception as e:  # noqa: BLE001
                out['lines'].append(f'기록 실패: {e}')
        return out

    def _save(self, area, code, depths, K, T, at, frame, block, res, verdict, joint, values):
        d = os.path.expanduser(self.cfg['log_dir'])
        os.makedirs(d, exist_ok=True)
        base = os.path.join(d, time.strftime('depth_%Y%m%d_%H%M%S'))
        np.savez_compressed(base + '.npz', depths=np.stack(depths), K=K, T=T, pattern=code)
        with open(base + '.json', 'w', encoding='utf-8') as f:
            json.dump({'area': area, 'pattern': code, **res, 'judge': verdict, 'hmi': values, 'surface': self.cfg['surface'], 'joint': joint}, f,
                      ensure_ascii=False, indent=1)
        cv2.imwrite(base + '.png', render(depths, K, T, at, frame, block, res, self.cfg['surface']['edge_mm']))
        return base + '.json'
