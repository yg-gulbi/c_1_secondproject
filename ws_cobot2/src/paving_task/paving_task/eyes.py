"""block_place_stock.py 의 눈과 손: 카메라로 적재대·인도를 재고, 그리퍼를 움직인다.

두산 함수(DSR_ROBOT2)와 섞이지 않게 별도 노드·별도 스레드에서 돈다. 로봇은 움직이지 않는다 (찍을 때의 TCP 는 부르는 쪽이 줌).
"""
import json
import os
import threading
import time

import numpy as np

from paving_task import cells as CL
from paving_task import level as LV
from paving_task import plan as PL



ROAD_AREA = ((395.0, 685.0), (-58.0, 88.0))      # 도로에서 꺼내 둔 블록을 찾는 범위 (take_three.ROAD 와 같음)


class EyeError(Exception):
    """작업자가 봐야 하는 문제."""


def add_defect(slots, det, bgr, K, T):
    """칸마다 맨 위 블록의 불량 여부를 더함 (det: paving_stock.defect). 블록이 없거나 못 봤으면 None."""
    inspect = det.inspector(bgr, K, T)
    return [dict(r, defect=inspect(r)) for r in slots]


def judge(r):
    """칸 하나를 집어도 되는지 더함. 불량이면 집지 않음."""
    return dict(r, usable=bool(r["ok"] and r["count"] and r.get("pick") and r.get("defect") is not True))


SHOTS = 10      # 한 번 볼 때 찍는 깊이 장수 (12-28 사용자: 10번 정도. 전 8)


class Eyes:
    def __init__(self, logger):
        import rclpy
        from ament_index_python.packages import get_package_share_directory
        from cv_bridge import CvBridge
        from onrobot_rg_msgs.srv import SetCommand
        from paving_stock import defect
        from rclpy.executors import SingleThreadedExecutor
        from sensor_msgs.msg import CameraInfo, Image, JointState
        self.log, self.bridge, self.SetCommand = logger, CvBridge(), SetCommand
        self.g2c = np.load(get_package_share_directory("paving_vision") + "/config/T_gripper2camera.npy")
        self.defect = defect.make("auto")
        if self.defect.yolo.ready():                        # 같은 줄에서 등급이 바뀌면 rclpy 오류 (12-30) → 줄을 나눔
            logger.info(self.defect.status())
        else:
            logger.warn(self.defect.status())
        self.K, self.color, self.j, self.depths = None, None, None, None
        self.relevel = False                                    # True: 빈 자리가 솟아 있어도 멈추지 않음 (놓기 전에 스크래퍼로 고름)
        self.node = rclpy.create_node("paving_place_eyes")
        self.cli = self.node.create_client(SetCommand, "/onrobot/sendCommand")
        self.node.create_subscription(CameraInfo, "/camera/color/camera_info",
                                      lambda m: setattr(self, "K", np.array(m.k).reshape(3, 3)), 5)
        self.node.create_subscription(Image, "/camera/color/image_raw", self._color, 2)
        self.node.create_subscription(Image, "/camera/aligned_depth_to_color/image_raw", self._depth, 5)
        self.node.create_subscription(JointState, "/onrobot_joint_states", self._joint, 5)
        self.j_time = 0.0
        self.exe = SingleThreadedExecutor()
        self.exe.add_node(self.node)
        threading.Thread(target=self._spin, daemon=True).start()

    def _spin(self):
        try:
            self.exe.spin()
        except Exception as e:                  # noqa: BLE001  끝낼 때 나는 예외
            self.log.debug(f"[카메라] spin 끝: {e}")

    def _color(self, m):
        self.color = m

    def _joint(self, m):
        self.j, self.j_time = m.position[0], time.monotonic()

    def _depth(self, m):
        d = self.depths
        if d is not None and len(d) < SHOTS:
            d.append(self.bridge.imgmsg_to_cv2(m, "passthrough").astype(np.float32))

    def ready(self):
        """카메라·그리퍼 신호가 들어오는지. 힘은 20 N 으로 맞춤."""
        t = time.monotonic()
        while self.K is None or self.color is None or self.j is None:
            if time.monotonic() - t > 5:
                miss = "카메라 (bringup 을 camera:=true 로 켰는지 확인)" if self.K is None or self.color is None else "그리퍼"
                raise EyeError(f"신호가 없음: {miss}")
            time.sleep(0.05)
        for c in ["d"] * 17 + ["i"] * 8:
            self._command(c)
            time.sleep(0.05)

    # ---- 그리퍼
    def _command(self, c):
        if not self.cli.wait_for_service(timeout_sec=2.0):
            raise EyeError("그리퍼 서비스가 없음 (bringup 확인)")
        done, f = threading.Event(), self.cli.call_async(self.SetCommand.Request(command=c))
        f.add_done_callback(lambda _: done.set())
        if not done.wait(3.0) or f.result() is None or not f.result().success:
            raise EyeError("그리퍼 명령 실패")

    def width(self):
        """손끝 사이 폭 [mm]."""
        if time.monotonic() - self.j_time > 2.0:
            raise EyeError("그리퍼 상태가 들어오지 않음")
        return float(2 * (np.cos(self.j + 0.76794) * 55 - 14.4 + 108.505 * np.cos(1.41371)) - 7.3)

    def open_start(self, w):
        """벌리기 시작만 하고 바로 돌아옴 (이동하면서 미리 벌림). 다 벌어졌는지는 뒤에 grip(w) 로 확인."""
        self._command(str(int(w * 10)))

    def grip(self, w):
        """w: "close" 또는 벌릴 폭 [mm]. 멈출 때까지 기다린 뒤 폭을 돌려줌."""
        self._command("c" if w == "close" else str(int(w * 10)))
        t, h = time.monotonic(), [self.width()]
        while time.monotonic() - t < 8:
            time.sleep(0.1)
            h.append(self.width())
            there = abs(h[-1] - h[0]) > 3 if w == "close" else abs(h[-1] - w) < 9
            if len(h) > 5 and max(h[-5:]) - min(h[-5:]) < 0.3 and (there or time.monotonic() - t > 1.5):
                break
        return h[-1]

    # ---- 카메라 (로봇이 멈춘 뒤 부를 것)
    def _grab(self):
        time.sleep(0.5)
        self.color, self.depths, t = None, [], time.monotonic()
        while len(self.depths) < SHOTS or self.color is None:
            if time.monotonic() - t > 5:
                raise EyeError("카메라 영상이 들어오지 않음")
            time.sleep(0.02)
        frames, self.depths = [np.array(f) for f in self.depths], None
        few = sum((f > 0).astype(np.uint8) for f in frames) * 2 < len(frames)       # 절반도 안 잡힌 화소는 못 믿음: 없는 것으로
        for f in frames:
            f[few] = 0
        return frames, self.bridge.imgmsg_to_cv2(self.color, "bgr8")

    def depth_shots(self, n, gap):
        """④ 단차용 깊이 n 장 (gap 초 넘게 띄워서) 과 K. 로봇이 멈춘 뒤 부를 것."""
        out, t = [], time.monotonic()
        while len(out) < n:
            self.depths = []
            while not self.depths or self.K is None:
                if time.monotonic() - t > 5 + 2 * n * gap:
                    self.depths = None
                    raise EyeError(f"깊이 영상이 들어오지 않음 ({len(out)}/{n}장)")
                time.sleep(0.01)
            d = self.depths[0]
            out.append(np.where(d > 10000, 0, d).astype(np.uint16))
            time.sleep(gap)
        self.depths = None
        return out, self.K

    def rack(self, tcp):
        """적재대 4칸: 갯수, 윗면 높이, 집을 자리와 각도, 불량."""
        from paving_stock.stock_depth import measure_rack, posx_to_T
        frames, bgr = self._grab()
        self.rack_bgr, K = bgr, self.K
        K = (K[0, 0], K[1, 1], K[0, 2], K[1, 2])
        slots, info = measure_rack(frames, bgr, K, tcp, self.g2c)
        self.last_rack = (frames, bgr, K, posx_to_T(tcp) @ self.g2c)      # 12-24 chan: 불량 버릴 보라 판도 이 사진에서 찾음
        if info.get("handeye_warn"):
            self.log.warn(info["handeye_warn"])
        return [judge(r) for r in add_defect(slots, self.defect, bgr, K, posx_to_T(tcp) @ self.g2c)]

    def piles(self, tcp, road=False):
        """3장씩 나란히 쌓은 적재대 (12-28): 묶음마다 자리·줄별 층수·불량 (piles.describe). 자리는 정해져 있지 않음. road: 도로에 꺼내 둔 것."""
        from paving_stock import triple as TR
        from paving_stock.stock_depth import median_depth, points_in_base, posx_to_T
        from paving_task import piles as PI
        frames, bgr = self._grab()
        K, T, d = self.K, posx_to_T(tcp) @ self.g2c, median_depth(frames)
        K = (K[0, 0], K[1, 1], K[0, 2], K[1, 2])
        self.pile_shot = (bgr, d, K, T)
        if road:
            P = points_in_base(d, K, T)
            (x0, x1), (y0, y1) = ROAD_AREA
            z = P[..., 2][(d > 0) & (P[..., 0] > x0) & (P[..., 0] < x1) & (P[..., 1] > y0) & (P[..., 1] < y1)]
            if len(z) < 1000:
                raise EyeError("도로가 카메라에 안 보임")
            found = TR.find_stacks(bgr, d, K, T, ROAD_AREA, float(np.median(z)))
        else:
            self.last_rack = (frames, bgr, K, T)                # 불량 버릴 보라 판도 이 사진에서
            found = TR.find_stacks(bgr, d, K, T)
        self._keep(bgr, d, K, T, road)
        inspect = self.defect.inspector(bgr, K, T)
        return PI.describe(found, inspect, "road" if road else "rack")

    def _keep(self, bgr, d, K, T, road, n=60):
        """잘못 잡았을 때 되짚어 볼 수 있게 최근 사진 n 장을 남김 (~/c1_logs/piles)."""
        try:
            folder = os.path.expanduser("~/c1_logs/piles")
            os.makedirs(folder, exist_ok=True)
            np.savez_compressed(os.path.join(folder, time.strftime("%Y%m%d_%H%M%S") + ("_road" if road else "_rack") + ".npz"),
                                depth=np.asarray(d, np.float32).round(1), bgr=bgr, K=K, T=T)
            for f in sorted(f for f in os.listdir(folder) if f.endswith(("_road.npz", "_rack.npz")))[:-n]:
                os.remove(os.path.join(folder, f))
        except Exception as e:  # noqa: BLE001                  기록 때문에 멈추지 않음
            self.log.warn(f"적재대 사진 저장 실패: {e}")

    def put_spot(self, kind, near, road=False):
        """방금 piles() 로 찍은 사진에서 꺼낸 묶음을 내려놓을 빈 곳 {x, y, angle, z} 또는 None. near: 가까우면 좋은 곳 (x, y, 각도)."""
        from paving_stock import free_spot as FS
        from paving_task import piles as PI
        kw = FS.ROAD if road else {"center": ((200.0, 330.0), (14.0, 205.0))}       # 다시 찾는 범위 (triple.AREA) 안
        return FS.find_free(*self.pile_shot, PI.SIZE[kind], near, 95.0, (10.2, 12.5), again=kind != "H", **kw)

    def shoot(self, tcp):
        """지금 자세에서 한 장 찍어 plate() 가 쓰게 함 (적재대 자세에서는 판이 일부만 보임)."""
        from paving_stock.stock_depth import posx_to_T
        frames, bgr = self._grab()
        K = self.K
        self.last_rack = (frames, bgr, (K[0, 0], K[1, 1], K[0, 2], K[1, 2]), posx_to_T(tcp) @ self.g2c)

    def plate(self):
        """12-24 chan: 마지막 적재대 사진에서 연보라 테이프 판의 빈 자리 → ({"x","y","z",...} | None, 이유).
        사진에 판이 안 들어오면 None, "연보라 판을 못 찾음"."""
        from paving_stock.discard_plate import find_spot
        from paving_stock.stock_depth import median_depth
        if getattr(self, "last_rack", None) is None:
            return None, "적재대 사진이 아직 없음"
        frames, bgr, K, T = self.last_rack
        return find_spot(bgr, median_depth(frames) if len(frames) > 1 else frames[0], K, T)

    def bed(self, area, code, tcp):
        """인도 하나: (잰 위치, 앞에서부터 이미 놓인 블록 수). 믿을 수 없으면 EyeError."""
        from paving_stock.stock_depth import median_depth, points_in_base, posx_to_T
        frames, bgr = self._grab()
        depth, K, T = median_depth(frames), self.K, posx_to_T(tcp) @ self.g2c
        P = points_in_base(depth, (K[0, 0], K[1, 1], K[0, 2], K[1, 2]), T)
        self.last_ground = (P, depth > 0)
        return read_bed(area, code, bgr, P, depth > 0, K, T, self.relevel, self.log.warn)

    def look(self, job, placed, tcp, near=None):
        """작업면 한 장: (놓을 칸 바로 앞 블록의 뒷면 X, 제대로 누워 있지 않은 블록들, 옆 블록 near 의 다음 칸 쪽 옆면 Y).
        job·near 가 없거나 못 재면 그 값은 None."""
        from paving_stock.stock_depth import median_depth, points_in_base, posx_to_T
        frames, bgr = self._grab()
        depth, K, T = median_depth(frames), self.K, posx_to_T(tcp) @ self.g2c
        self.last_bed = (bgr, K, T)
        P = points_in_base(depth, (K[0, 0], K[1, 1], K[0, 2], K[1, 2]), T)
        self.last_ground = (P, depth > 0)
        placed = [PL.seen(P, depth > 0, b) for b in placed]          # 계산한 자리가 아니라 깊이 속 블록에서 잼 (12-28)
        bad = PL.upset(P, depth > 0, placed, placed[0]["gravel"]) if placed else []
        if bad:                                                 # 잘못 본 것인지 나중에 확인하게 남김 (12-28 위쪽 6번: 사진이 없어 이유를 못 밝힘)
            try:
                d = os.path.expanduser("~/c1_logs/upset")
                os.makedirs(d, exist_ok=True)
                np.savez_compressed(os.path.join(d, time.strftime("%Y%m%d_%H%M%S.npz")), depth=np.asarray(depth, np.float32), bgr=bgr, K=K, T=T,
                                    bad=[f"{placed[i]['tag']} {kind}" for i, kind in bad], placed=json.dumps(placed, default=float))
            except Exception as e:  # noqa: BLE001              기록 때문에 멈추지 않음
                self.log.warn(f"이상 사진 저장 실패: {e}")
        for n, (i, kind) in enumerate(bad):
            if kind.startswith("걸침") and not PL.outside_clear(P, depth > 0, placed[i], kind[2:], CL.wall_at(placed[i], kind[2:]), placed[i]["gravel"]):
                bad[n] = (i, kind + " (바깥이 막힘)")
        side = None
        if near:
            nx, ny = near.get("at") or (near["x"], near["y"])
            s = -near.get("pack", 1)                            # 다음 블록이 놓일 쪽 옆면
            side = PL.measure_side(bgr, K, T, nx, ny + s * 12.25, near["gravel"], side=s)
        if job is None:
            return None, bad, side
        x = job["x"] - CL.HALF[job["dir"]] - CL.GAP_LINE
        return PL.measure_front(bgr, K, T, x, job["y"], job["dir"], job["gravel"]), bad, side

    def ground(self, area):
        """마지막 작업면 사진(look, bed)의 땅 높이 지도. 못 재면 None. area: level.area_of"""
        return LV.height_map(*self.last_ground, area)

    def side_line(self, name):
        """같은 사진에서 X 마다 인도 폭의 가운데 Y (cells.side_line). 못 재면 None. name: "upper" / "lower"."""
        return CL.side_line(*self.last_ground, name)

    def curb_top(self, area):
        """같은 사진의 연석 윗면 높이. v2 와 같은 식(region.curb_top)으로 잼. 못 재면 None."""
        from paving_flatten import region
        P, ok = self.last_ground
        try:
            return region.curb_top(area.to_local(P[ok]), area)
        except ValueError:
            return None

    def side_angle(self, job):
        """바로 앞의 look() 사진에서 가로 블록이 벽과 틀어진 각 [deg] (다음 칸 쪽 옆면으로 잼). 못 재면 None."""
        x, y = job.get("at") or (job["x"], job["y"])
        s = -job["pack"]
        return PL.side_angle(*self.last_bed, x, y + s * 12.25, job["gravel"], side=s)

    def side_gap(self, job):
        """바로 앞의 look() 사진에서 놓인 블록과 맞추는 쪽 벽·옆 블록 사이 빈틈 [mm]. 못 재면 None."""
        at_wall = job["dir"] == "V" or job["nth"] == 0
        return PL.side_gap(*self.last_bed, job, CL.wall_at(job, "+Y" if job["pack"] > 0 else "-Y") if at_wall else None)

    def end_short(self, job):
        """바로 앞의 look() 사진에서 벽에 맞추는 블록의 끝이 벽에 붙인 자리보다 모자란 거리 [mm]. 못 재면 None."""
        return PL.end_short(*self.last_bed, job)

    def held_offset(self, d, b):
        """바로 앞의 rack() 사진에서 쥔 블록이 손 가운데에서 +Y 로 벗어난 거리. 못 재면 None."""
        return PL.held_offset(self.rack_bgr, self.K, self.g2c, d, b)


def fit_x(front, job):
    """잰 앞 블록 뒷면에서 놓을 블록 가운데 X. 끝 벽까지 남은 틈을 남은 줄에 똑같이 나눔 (마지막 줄이 아니면 0.3 ~ 0.8 mm).
    반환: (X, 틈, 바로 놓아도 되는지). 사진이 늘 같은 쪽으로 틀리면 줄마다 틈이 더 벌어지므로, 남은 틈이 모자라면 밀어 붙여 되찾음."""
    gap = (job["far_x"] - front - job["rest"]) / (job["rows_left"] + 1)
    direct = job["last"] or gap >= 0.5
    gap = max(gap, 0.0) if job["last"] else min(max(gap, 0.3), 0.8)
    return front + gap + CL.HALF[job["dir"]], gap, direct


def trusted_ends(area, ends, done):
    """블록이 놓여 있으면 가까운 쪽 벽은 전에 잰 값을 씀. 벽 바로 앞에 자갈 대신 블록이 보여 약 5 mm 앞으로 잘못 재짐
    (2026-12-24 실제: 빈 인도 356.2, 356.8 / 블록이 있을 때 351.5, 351.8)."""
    return (PL.BEDS[area]["x"][0], ends[1]) if done else tuple(ends)


CURB_FAR = 2.5      # 놓인 블록이 없을 때, 자갈이 경계석 기준보다 이만큼 넘게 다르면 경계석 기준을 씀 [mm] (level.OFF_MAX 와 같아 모든 칸을 고르게 됨)
HUMP_MAX = 2.5      # 빈 자리 자갈이 놓인 블록 밑보다 이만큼 넘게 높으면 고르라고 함 [mm]


def read_bed(area, code, bgr, P, valid, K, T, relevel=False, note=None):
    name = PL.NAMES[area]
    gravel = CL.gravel_z(P, valid, area)
    if gravel is not None and not 18 <= gravel <= 29:
        raise EyeError(f"{name}의 자갈 높이가 {gravel:.0f} mm 로 나옴 (정상 18~29)")
    g = gravel or CL.GRAVEL
    done = 0
    guess = CL.cells(code, CL.bed(area))
    order = CL.put_order(guess)                         # 놓는 순서대로 봄
    occ = [PL.occupied(P, valid, {"x": guess[k]["fx"], "y": guess[k]["fy"], "angle": guess[k]["angle"]}, g) for k in order]
    if None in occ:
        raise EyeError(f"{name}의 {order[occ.index(None)] + 1}번 자리가 카메라에 안 보임")
    heaps = []
    for i, k in enumerate(order):                       # 높은 자리가 블록인지 솟은 자갈인지 (12-28 실제: 솟은 자갈을 블록으로 보고 멈춤)
        if occ[i]:
            # 자갈이 많이 솟으면 g 도 높게 나와 블록이 낮아 보이므로 설계 높이보다 높게는 안 봄
            kind, mid, high = PL.heap(P, valid, {"x": guess[k]["fx"], "y": guess[k]["fy"], "angle": guess[k]["angle"]}, min(g, CL.GRAVEL))
            if kind == "gravel" and relevel:
                occ[i] = False
                heaps.append(f"{k + 1}번 (가운데 {mid:+.1f}, 높은 곳 {high:+.1f} mm)")
            elif kind != "block":
                what = "자갈이 솟아 있음" if kind == "gravel" else "블록인지 솟은 자갈인지 알 수 없음"
                raise EyeError(f"{name}의 {k + 1}번 자리: {what} (자갈보다 가운데 {mid:.1f}, 높은 곳 {high:.1f} mm 높음. 블록은 약 15). "
                               "자갈이면 고르게 펴고, 블록이면 바르게 놓거나 치운 뒤 다시 시작하세요")
    if heaps and note:
        note(f"{name}: 자갈이 솟은 자리 {', '.join(heaps)} -> 블록이 아니므로 놓기 전에 스크래퍼로 고름")
    done = PL.filled(occ)
    if done is None:
        k = max(i for i, o in enumerate(occ) if o)
        raise EyeError(f"{name}의 {order[k] + 1}번 자리에 블록이나 물건이 있는데 그 앞이 비어 있음. 치운 뒤 다시 시작하세요")
    if done >= 2:                                       # 땅 높이는 놓인 블록 윗면에서 구함. 남은 칸의 자갈만 보면 거기만 솟았을 때 멀쩡한 블록을 기운 것으로 봄 (12-24 실제 +3.7)
        under = float(np.median([PL.top(P, valid, {"x": guess[k]["fx"], "y": guess[k]["fy"]}) for k in order[:done]])) - 15.8
        if gravel is not None and gravel - under > HUMP_MAX and not relevel:
            raise EyeError(f"{name}의 빈 자리 자갈이 놓인 블록 밑보다 {gravel - under:.1f} mm 높음. 자갈을 고르게 편 뒤 다시 시작하세요")
        g = under
    s = CL.side_shift(P, valid, area)
    curb = CL.curb_ground(P, valid, area, s if s is not None and abs(s) <= 4 else 0.0)
    if curb is not None:                                # 자갈이 통째로 높거나 낮으면 그 높이를 따라가지 않고 경계석에 맞춤 (12-28 flatten-v2 계획)
        far = done < 2 and relevel and abs(g - curb) > CURB_FAR
        if note:
            note(f"{name}: 경계석 기준 자갈 높이 {curb:.1f}, 지금 쓰는 높이 {g:.1f} mm" + (f" -> {abs(g - curb):.1f} mm 달라 경계석 기준으로 고름" if far else ""))
        g = curb if far else g
    if area == "lower":
        ends, hi, lo = PL.measure_lower(bgr, K, T, g) or (None, None, None)
        shift = None
        if hi:
            mx, my = PL.BEDS[area]["mid"]
            line = lambda x: my + (x - mx) * np.tan(np.radians(PL.YAW))
            shift = float(np.median([y - line(x) for x, y in hi]) + np.median([y - line(x) for x, y in lo])) / 2
    else:
        ends, shift = PL.measure_bed_x(bgr, K, T, g), CL.side_shift(P, valid, area)
    if ends is None or shift is None:
        if not done:
            raise EyeError(f"{name}의 벽을 카메라로 찾지 못함")
        ends, shift = PL.BEDS[area]["x"], 0.0          # 놓인 블록에 가려서 못 재면 전에 잰 자리
    ends = trusted_ends(area, ends, done)
    off = max(abs(a - b) for a, b in zip(ends, PL.BEDS[area]["x"]))
    if off > 6 or abs(shift) > 4:
        if not done:
            raise EyeError(f"{name}가 옮겨진 것 같음 (길이 방향 {off:.1f}, 폭 방향 {shift:+.1f} mm). 위치를 다시 재야 함")
        ends, shift = PL.BEDS[area]["x"], 0.0
    return CL.bed(area, ends, shift, g), done
