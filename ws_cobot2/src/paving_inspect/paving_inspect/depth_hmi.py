"""06-1 깊이 단차를 블록 노드(paving_task block_place_stock)가 직접 잴 때 쓰는 계산. ROS·로봇 없음.

HMI [④ 단차 검사] → 블록 노드가 촬영 자세로 가서 깊이를 받음 → measure() → HMI 칸 값.
설정은 depth_step 과 같은 depth_step.yaml·inspect.yaml 을 쓴다. 허용값만 HMI 계획의 값(tol)으로 바꾼다.
허용값은 작업자가 고른다. 그래서 depth_step 과 달리 허용값 근처라고 판정을 미루지 않고, 잰 값이 허용값을 넘는지로 합격·불합격을 정한 뒤
12-28 사용자: 판정은 기준면(블록 전체에 맞춘 평면)에서 벗어난 칸 평균 높이로 한다 (depth_step.yaml hmi.by_plane). 옆 칸과의 단차는 줄눈 그림과 참고 줄로만 보인다.
오차 안에 있는 칸은 near(경계)로 알린다 (12-28: 허용 1.0 이면 재측정이 3~4칸씩 나왔고, 50장을 합쳐도 줄눈 6곳은 정해지지 않았음).
"""
import json
import os
import threading
import time

import cv2
import numpy as np
import yaml

from .depth_cells import measure_cells, reachable
from .depth_judge import DEFECT_KO
from .depth_step import OK, camera_pose, measure_aligned, moved, result_lines, view_pose
from .depth_step_node import area_level, plan_view, scene
from .depth_step_view import render
from .hmi_state import J_FAIL, J_MEAS_FAIL, J_NOT_INST, J_PASS
from .repair_judge import MISSING, STEP_HIGH, STEP_LOW, TILT


JUDGE_KO = {J_PASS: '합격', J_FAIL: '불합격', J_MEAS_FAIL: '측정 실패', J_NOT_INST: '미설치'}


TIE_MM, TIE_DEV_MM = 0.3, 0.2
SHAKE_MAX_MM = 2.0      # 장마다 잰 값의 흔들림이 이보다 크면 재는 동안 장면이 바뀐 것 (사람 손 등). 이하면 잰 값으로 판정하고 경계로 알림
#                         (12-28 실제: 4-5번 줄눈이 0.86, 0.88 로 기준 0.8 을 조금 넘어 값이 있는데도 측정 실패)


def culprit(j, dev):
    """단차가 난 두 칸 중 문제 칸 (번호, 이웃). 단차가 가장 큰 자리에서 기준면을 더 벗어난 쪽.
    둘이 비슷하면(TIE_MM) 칸 평균 높이가 더 벗어난 쪽, 그것도 비슷하면 번호가 앞선 쪽: 다시 재도 같은 칸이 나오게 (12-28: 1번과 2번이 번갈아 불합격)."""
    a, b = j['cell_a'], j['cell_b']
    da, db = (abs(d) for d in j['worst_dev_mm'])
    if abs(da - db) < TIE_MM:
        da, db = abs(dev[a]), abs(dev[b])
        if abs(da - db) < TIE_DEV_MM:
            return (min(a, b), max(a, b))
    return (a, b) if da >= db else (b, a)


def cell_values(res, limit, placed=()):
    """칸 번호 → {'dz', 'judge', 'reason', 'near', 'with'}. dz 는 이웃 칸(with)과의 단차 중 가장 큰 것 (+ 면 이 칸이 높음).
    near: 잰 값이 허용값에서 오차 안이라 다시 재면 판정이 바뀔 수 있음."""
    dev = {c['cell_id']: c['dev_mm'] for c in res['cells']}
    over, under, edge, lost = ({n: [] for n in dev} for _ in range(4))
    for j in res['joints']:
        a, b, w = j['cell_a'], j['cell_b'], j['worst_mm']
        if j['status'] == MISSING or j['reason'] == 'uncertain_cell':           # 없는 칸, 못 잰 칸은 그 칸에서 판정
            continue
        shaky = j['reason'] == 'spread' and j['spread_mm'] <= SHAKE_MAX_MM
        if w is None or (j['status'] != OK and not shaky and j['reason'] not in (None, 'near_limit')):
            lost[a].append(b)
            lost[b].append(a)
            continue
        c, n = culprit(j, dev)
        near = shaky or abs(abs(w) - limit) < j['err_mm']
        if abs(w) > limit:
            over[c].append((w if c == a else -w, n, near, abs(j['height_mm']) <= limit))
        else:
            under[a].append((w, b))
            under[b].append((-w, a))
            edge[c].append(near)
    out = {}
    for r in res['cells']:
        n, dz, why, other, near = r['cell_id'], None, None, None, False
        if res['level']['status'] != OK or r['status'] not in (OK, MISSING):
            judge, why = J_MEAS_FAIL, '못 잼'
        elif r['status'] == MISSING:
            judge, why = J_FAIL if n in placed else J_NOT_INST, DEFECT_KO[MISSING]
        elif over[n]:
            dz, other, _, tilt = max(over[n], key=lambda q: abs(q[0]))
            judge, near = J_FAIL, all(q[2] for q in over[n])
            why = DEFECT_KO[TILT if tilt else STEP_HIGH if dz > 0 else STEP_LOW]
        elif lost[n]:
            judge, why = J_MEAS_FAIL, '못 잼'
        else:
            judge, near = J_PASS, any(edge[n])
            if under[n]:
                dz, other = max(under[n], key=lambda q: abs(q[0]))
        out[n] = {'dz': None if dz is None else round(float(dz), 2), 'judge': judge, 'reason': why, 'near': near, 'with': other}
    return out


PLANE_ERR_MM = 0.2      # 같은 블록을 다시 잰 기준면 높이의 흔들림 (12-28 실제: 묶음마다 최대 표준편차 0.09~0.11)


def plane_values(res, limit, placed=()):
    """칸 번호 → cell_values 와 같은 꼴. dz 는 기준면에서 벗어난 칸 평균 높이 (+ 높음), 이웃(with)은 없음."""
    out = {}
    for r in res['cells']:
        n, dz, why, near = r['cell_id'], r['dev_mm'], None, False
        if res['level']['status'] == OK and r['status'] == MISSING:
            judge, why, dz = J_FAIL if n in placed else J_NOT_INST, DEFECT_KO[MISSING], None
        elif res['level']['status'] != OK or r['status'] != OK or dz is None:
            judge, why, dz = J_MEAS_FAIL, '못 잼', None
        else:
            judge, near = J_FAIL if abs(dz) > limit else J_PASS, abs(abs(dz) - limit) < PLANE_ERR_MM
            why = DEFECT_KO[STEP_HIGH if dz > 0 else STEP_LOW] if judge == J_FAIL else None
        out[n] = {'dz': None if dz is None else round(float(dz), 2), 'judge': judge, 'reason': why, 'near': near, 'with': None}
    return out


def lips(res, limit):
    """합격·불합격에는 안 넣지만 알려 줄 큰 턱."""
    if res['level']['status'] != OK:
        return []
    return [f"  참고: {j['cell_a']}번과 {j['cell_b']}번 사이 턱 {abs(j['worst_mm']):.1f} mm" for j in res['joints'] if j['worst_mm'] is not None and abs(j['worst_mm']) > limit]


def value_lines(cells):
    """터미널에 보일 칸별 판정. 여유 있게 합격한 칸은 안 적는다."""
    return [f"  {n}번 → {JUDGE_KO[c['judge']]}" + (f" ({c['reason']})" if c['reason'] else '') + ('' if c['dz'] is None else f" 기준면보다 {c['dz']:+.2f} mm" if c['with'] is None else f" {c['with']}번과 {c['dz']:+.2f} mm")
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
        return self.cfg['cells']['frames'] if self.per_cell else self.cfg['camera']['hmi_frames'], self.cfg['camera']['frame_gap_s']

    @property
    def per_cell(self):
        return bool(self.cfg['cells']['per_cell'])

    def _joint(self, tol):
        """tol_mm: 칸 판정의 허용값 (HMI). limit_mm: 줄눈 단차의 기준."""
        h = self.cfg['hmi']
        return dict(self.cfg['joint'], tol_mm=float(tol), limit_mm=max(float(tol), h['lip_mm']) if h['by_plane'] else float(tol))

    def _pose(self, before, after):
        mm, deg = moved(before, after)
        if mm > self.cfg['camera']['still_mm'] or deg > self.cfg['camera']['still_deg']:
            raise RuntimeError(f'촬영 중 로봇이 움직임: {mm:.2f} mm, {deg:.2f}°')
        return camera_pose(before, 0.0, self.hand_eye)

    # ---- 여러 자리로 가서 재기: start → (자리마다 add) → finish
    def start(self, area, code, tol, depths, K, before, after):
        """전체 사진으로 기준면과 자리를 찾고, 갈 자리 [(묶음 가운데 칸, TCP posx)] 를 돌려준다. 블록 면을 못 찾으면 빈 목록."""
        cells, frame, block = scene(self.insp, area, [], code, self.cfg['layout'])
        T, joint = self._pose(before, after), self._joint(tol)
        base, at = measure_aligned(depths, K, T, cells, frame, block, self.cfg['surface'], joint, area_level(self.cfg['level'], area), self.cfg['align'], cells)
        self.job = dict(area=area, code=code, joint=joint, depths=depths, K=K, T=T, base=base, at=at, frame=frame, block=block, views={})
        return self.cell_poses(at, frame) if base['level']['status'] == OK else []

    def cell_poses(self, cells, frame):
        """번호 순서로 group 개씩 묶어, 묶음의 가운데가 화면 가운데 오는 자세."""
        v, g = self.cfg['view'], max(1, int(self.cfg['cells']['group']))
        sets = [cells[i:i + g] for i in range(0, len(cells), g)]
        return [(q[len(q) // 2].cell_id, reachable(view_pose([*np.mean([frame.to_base(*c.center_uv) for c in q], 0), self.cfg['surface']['expected_top_z']], v['distance_mm'], v['tool_orient'],
                                                self.hand_eye), self.cfg['cells']['max_xy'])) for q in sets]

    def add(self, cell, depths, before, after):
        self.job['views'][cell] = (depths, self._pose(before, after))

    def finish(self, placed=(), save=True):
        j = self.job
        res = j['base']
        if j['views']:
            res = measure_cells(j['base'], j['T'], j['at'], j['views'], j['K'], j['frame'], j['block'], self.cfg['surface'], j['joint'])
        self.last = res
        out = self._out(res, j['joint'], placed)
        if j['views']:
            gaps = [q['view_gap_mm'] for q in res['joints'] if q['view_gap_mm'] is not None]
            out['lines'].append(f"{len(j['views'])}자리에서 잼. 같은 줄눈을 여러 자리에서 잰 값의 차이: 평균 {np.mean(gaps):.2f}, 최대 {max(gaps):.2f} mm" if gaps
                                else f"{len(j['views'])}자리에서 잼")
        if save:
            try:
                out['file'] = self._save(j['area'], j['code'], j['depths'], j['K'], j['T'], j['at'], j['frame'], j['block'], res, j['joint'], out['cells'],
                                         j['views'], j['base'])
            except Exception as e:  # noqa: BLE001
                out['lines'].append(f'기록 실패: {e}')
        return out

    def _out(self, res, joint, placed):
        plane = self.cfg['hmi']['by_plane']
        values = (plane_values if plane else cell_values)(res, joint['tol_mm'], placed)
        return {'cells': values, 'lines': result_lines(res) + value_lines(values) + (lips(res, joint['limit_mm']) if plane else []), 'file': None,
                'summary': ('기준면 ' if plane else '') + summary(values, joint['tol_mm']) if res['level']['status'] == OK else
                f"블록 면을 찾지 못함 ({res['level']['reason']}) → 모두 측정 실패"}

    def view(self, area, code):
        """촬영 자세 (TCP posx), 속도, 가속도, 멈춘 뒤 기다릴 시간. 작업 범위 밖이면 ValueError."""
        frame = scene(self.insp, area, [], code, self.cfg['layout'])[1]
        v = self.cfg['view']
        return plan_view(self.insp, frame, self.cfg, self.hand_eye), v['vel'], v['acc'], v['settle_s']

    def measure(self, area, code, tol, depths, K, before, after, placed=(), save=True):
        """before, after: 촬영 앞뒤 TCP posx. 반환 {'cells', 'summary', 'lines', 'file'}."""
        cells, frame, block = scene(self.insp, area, [], code, self.cfg['layout'])
        T = self._pose(before, after)
        joint = self._joint(tol)
        res, at = measure_aligned(depths, K, T, cells, frame, block, self.cfg['surface'], joint, area_level(self.cfg['level'], area),
                                  self.cfg['align'], cells)
        out = self._out(res, joint, placed)
        if save:
            try:                                                 # 기록이 실패해도 결과는 보여 준다
                out['file'] = self._save(area, code, depths, K, T, at, frame, block, res, joint, out['cells'])
            except Exception as e:  # noqa: BLE001
                out['lines'].append(f'기록 실패: {e}')
        return out

    def _save(self, area, code, depths, K, T, at, frame, block, res, joint, values, views=None, base_res=None):
        d = os.path.expanduser(self.cfg['log_dir'])
        os.makedirs(d, exist_ok=True)
        base = os.path.join(d, time.strftime('depth_%Y%m%d_%H%M%S'))
        np.savez_compressed(base + '.npz', depths=np.stack(depths), K=K, T=T, pattern=code)
        extra = {}
        if views:                                                # 칸마다 찍은 원본은 커서 뒤에서 저장
            extra = {'overview': {'cells': base_res['cells'], 'joints': base_res['joints']}, 'views': {n: T_.tolist() for n, (_, T_) in views.items()}}
            threading.Thread(target=np.savez_compressed, args=(base + '_cells.npz',), daemon=False, kwargs=dict(
                ids=list(views), depths=np.stack([np.stack(d_) for d_, _ in views.values()]), T=np.stack([t for _, t in views.values()]), K=K)).start()
        with open(base + '.json', 'w', encoding='utf-8') as f:
            json.dump({'area': area, 'pattern': code, **res, **extra, 'hmi': values, 'surface': self.cfg['surface'], 'joint': joint}, f,
                      ensure_ascii=False, indent=1)
        cv2.imwrite(base + '.png', render(depths, K, T, at, frame, block, res, self.cfg['surface']['edge_mm']))
        return base + '.json'
