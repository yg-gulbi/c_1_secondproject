"""TCP 280 → 228 mm 변환: 설정으로 계산한 플랜지 위치가 1차와 같은지, 길이가 다르면 막는지."""
import os
import re

import pytest
import yaml

from paving_inspect.calibration import apply_calibration, make_record, save_calibration
from paving_inspect.roller_test import tool_axis, wheel_to_tcp
from paving_inspect.tcp_check import check_tcp

HERE = os.path.dirname(__file__)
OLD, NEW = 280.0, 228.0
DOWN = [0, 180, 0]


def load(name):
    with open(os.path.join(HERE, '..', 'config', name), encoding='utf-8') as f:
        return yaml.safe_load(f)


INS, ROL, TMP = load('inspect.yaml'), load('roller_test.yaml'), load('tamp_flat.yaml')


def flange(pose, length):
    ax = tool_axis(pose[3:6])
    return [pose[i] - length * ax[i] for i in range(3)]


@pytest.mark.parametrize('old_z, new_z', [
    (-11.55, INS['judge']['target_z']),
    (20.0, INS['calibrate']['start_z']),
    (-50.0, INS['calibrate']['limit_z']),
    (-50.0, INS['calibrate']['floor_limit_z']),
    (-55, INS['workspace']['z_range'][0]),
    (-55, ROL['workspace']['z_range'][0]),
    (-55, TMP['workspace']['z_range'][0]),
    (-25.5 + 31.2, TMP['bed_z'] + TMP['tamper']['plate_offset_mm']),
    (60.0 + 31.2, TMP['travel_z'] + TMP['tamper']['plate_offset_mm']),
])
def test_same_flange_height(old_z, new_z):
    assert flange([0, 0, new_z, *DOWN], NEW)[2] == pytest.approx(flange([0, 0, old_z, *DOWN], OLD)[2])


def test_same_flange_at_tamper_rack():
    old = [288.17, -214.71, -10.73, 6.92, -179.05, 8.25]
    new = TMP['tamper']['rack_pose']
    assert new[3:] == old[3:]
    assert flange(new, NEW) == pytest.approx(flange(old, OLD), abs=0.01)


def test_same_flange_with_roller():
    r = ROL['roller']
    old = flange(wheel_to_tcp(r['pick'], r['orient'], 35.3), OLD)
    assert flange(wheel_to_tcp(r['pick'], r['orient'], r['wheel_from_tcp']), NEW) == pytest.approx(old)


def test_roller_height_matches_fingertip_target():
    """바퀴 높이를 손끝 기준으로 옮긴 값과 target_z 의 차이가 1차와 같다."""
    top = ROL['top']['expect_z']
    assert top - INS['measure']['to_finger_mm'] - INS['judge']['target_z'] == pytest.approx(top - 38.5 + 11.55)


class Dr:
    DR_BASE = 0

    def __init__(self, pose):
        self.pose = pose

    def get_current_tool_flange_posx(self, ref):
        return self.pose


class Robot:
    """플랜지에서 length 만큼 떨어진 TCP 를 읽어 주는 로봇."""

    def __init__(self, length, orient=(171.8, 179.02, 82.32)):
        fl = [400.0, 100.0, 500.0, *orient]
        ax = tool_axis(orient)
        self.dr, self.names = Dr(fl), []
        self.tcp = [fl[i] + length * ax[i] for i in range(3)] + list(orient)

    def ensure_tcp(self, name):
        self.names.append(name)

    def current_pos(self):
        return list(self.tcp)


@pytest.mark.parametrize('cfg', [INS, ROL, TMP])
def test_check_tcp_accepts_228_only(cfg):
    ok = Robot(NEW)
    check_tcp(ok, cfg['robot'])
    assert ok.names == ['GripperDA_v1']
    for bad in (OLD, 0.0, NEW + 1.0, float('nan')):
        with pytest.raises(RuntimeError, match='움직이지 않음'):
            check_tcp(Robot(bad), cfg['robot'])


def test_check_tcp_needs_flange_pose_and_setting():
    r = Robot(NEW)
    r.dr.pose = -1                                       # 서비스 응답 없음
    with pytest.raises(RuntimeError):
        check_tcp(r, INS['robot'])
    with pytest.raises(KeyError):                        # 설정 누락도 조용히 넘기지 않음
        check_tcp(Robot(NEW), {'tcp_name': 'GripperDA_v1'})


def test_every_node_checks_length_not_only_name():
    src = os.path.join(HERE, '..', 'paving_inspect')
    calls = {}
    for f in ('inspect_node.py', 'tamp_flat.py', 'tamp_serve.py', 'roller_test.py'):
        with open(os.path.join(src, f), encoding='utf-8') as h:
            text = h.read()
        assert '.ensure_tcp(' not in text, f
        calls[f] = len(re.findall(r'\bcheck_tcp\(', text))
    assert calls == {'inspect_node.py': 2, 'tamp_flat.py': 1, 'tamp_serve.py': 1, 'roller_test.py': 1}


def test_old_calibration_file_is_not_used(tmp_path):
    def cfg(p):
        return {'robot': {'tcp_len_mm': 228.0}, 'judge': {'target_z': 40.45, 'calibration_file': p}}
    old = save_calibration(str(tmp_path / 'old.yaml'), make_record(-11.55, -28.52, [[37.5, 12.0]], 'GripperDA_v1'))
    c = cfg(old)
    ok, why = apply_calibration(c)
    assert not ok and 'TCP 길이' in why and c['judge']['target_z'] == 40.45
    new = save_calibration(str(tmp_path / 'new.yaml'), make_record(40.6, None, [[37.5, 12.0]], 'GripperDA_v1', tcp_len_mm=228.0))
    c = cfg(new)
    assert apply_calibration(c)[0] and c['judge']['target_z'] == 40.6
