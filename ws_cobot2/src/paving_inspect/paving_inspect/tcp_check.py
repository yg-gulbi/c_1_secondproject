"""움직이기 전 TCP 확인: 이름(RobotIO.ensure_tcp) + 길이.

1차와 2차의 TCP 이름은 GripperDA_v1 로 같고 길이만 280 → 228 mm 로 바뀌었다. 이름만 보면 52 mm 어긋난 채 움직일 수 있다.
"""
import math

from .roller_test import tool_axis

TOL_MM = 0.5


def tcp_error_mm(flange, tcp, length):
    """플랜지에서 공구 축으로 length 만큼 간 점과 실제 TCP 위치의 거리 (mm)."""
    ax = tool_axis(flange[3:6])
    return math.dist([flange[i] + length * ax[i] for i in range(3)], tcp[:3])


def check_tcp(robot, r):
    """r: 설정의 robot 항목. 이름을 맞추고 길이가 tcp_len_mm 와 다르면 RuntimeError. 로봇이 서 있을 때만 부른다.
    tcp_name 이 비었으면(에뮬레이터) 건너뛴다. dr 이 없는 가짜 로봇은 길이를 보지 않는다."""
    name = r.get('tcp_name', '')
    robot.ensure_tcp(name)
    if not name or not hasattr(robot, 'dr'):
        return
    length = float(r['tcp_len_mm'])
    flange = robot.dr.get_current_tool_flange_posx(robot.dr.DR_BASE)
    if isinstance(flange, (int, float)) or flange is None:
        raise RuntimeError('플랜지 위치를 읽지 못해 TCP 길이를 확인할 수 없음 → 움직이지 않음')
    flange, tcp = list(flange), robot.current_pos()
    err = tcp_error_mm(flange, tcp, length)
    if not err <= TOL_MM:                    # NaN 도 막는다
        raise RuntimeError(f"TCP '{name}' 가 플랜지에서 {length:.0f} mm 가 아님 (실제 거리 {math.dist(flange[:3], tcp[:3]):.1f} mm, "
                           f'어긋남 {err:.1f} mm) → 움직이지 않음. 펜던트 TCP 설정 확인')
