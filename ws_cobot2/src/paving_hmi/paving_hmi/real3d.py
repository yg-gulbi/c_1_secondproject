"""실제 좌표 작업장 3D (12-15, V3). 모든 단계 탭(① 적재대 · ② 평탄화 위 칸 · ③ 설치 · ④ 단차)이 같은 작업장을 그린다.

사용자 12-15: "모든 3D 화면에 스크래퍼랑 적재대 위치 반영해줘… 도로도" → 물어보고 "실제 좌표로 통일".
  예전 ①③④ 3D(view3d.Stock3D·Place3D·Inspect3D)는 모형 비율 거리(build_street)라 적재대·스크래퍼 받침·로봇 거리가 실제와 달랐음.
  여기서는 로봇 베이스 기준 mm 를 그대로 장면에 놓는다 (1 장면 단위 = 75 mm = view3d.UNIT_MM, 로봇 X → 장면 +Y, 로봇 Y → 장면 −X).

값 출처 (모두 읽기만 함):
  레고판·도로·벽 W01~W10·적재대 판 = docs/parts/system/작업맵/AI_절대좌표.json. 맵은 실측보다 x 가 +7.48 커서 판 전체를 MAP_DX 옮김
    (평탄화 실측 벽 354.6·659.4, 적재대 칸도 맵 236.5/287.5 → rokey 229.01/280.01 로 같은 만큼 차이)
  적재대 칸 = rokey block_place_stock.py SLOTS (1번 280.01, 152.38 / X −51 / Y −112.37). 1·2번 = 로봇에서 먼 쪽
  설치 칸 = rokey block_place_stock.py ROW1_X 415 + 줄마다 80, 칸 Y 175.14·150.46·124.32, 4줄 X 628.4 (1번 Y 178.9),
    아래쪽 인도 = Y −272.71 (AREA_DY). HMI 칸 번호 i = rokey 작업 번호 i+1 (줄마다 1→3번) 로 봄
  스크래퍼 받침 = paving_scraper flat_precise prec_pick_x/y (12-15 실측 573.87, −222.85), 스터드 윗면 z 6.2, 벽 높이 25 (flatten.yaml)
  z 기준: M0609 메시 밑면이 base_link −45 mm → 로봇이 놓인 탁자 = z −45. 판·적재대 실물 z 는 안 잼 (그림만)
"""
import math
import os

from paving_hmi import protocol as P
from paving_hmi import view3d as V3

FONT = "NanumSquare"

# ---- 작업맵 (맵 좌표, mm)
MAP_X_SHIFT = -7.48                     # 맵 → 실측 x (평탄화 실측 벽 354.6 − 맵 362.08)
BOARD = (330.0, 715.0, -175.0, 210.0)
ROAD = (330.0, 715.0, -62.708333, 97.708333)
WALLS = [(330.0, 362.083333, 177.916667, 210.0), (362.083333, 458.333333, 193.958333, 210.0),
         (330.0, 362.083333, 97.708333, 177.916667), (458.333333, 682.916667, 193.958333, 210.0),
         (362.083333, 682.916667, 97.708333, 113.75), (666.875, 682.916667, 129.791667, 193.958333),
         (330.0, 362.083333, -175.0, -62.708333), (362.083333, 682.916667, -78.75, -62.708333),
         (362.083333, 682.916667, -175.0, -158.958333), (666.875, 682.916667, -158.958333, -94.791667)]   # W01~W10
UPPER_IN = (362.083333, 666.875, 113.75, 193.958333)      # 위쪽 인도 안쪽 (맵)
LOWER_IN = (362.083333, 666.875, -158.958333, -78.75)     # 아래쪽 인도 안쪽 (맵)
# 12-15 사용자 "인도 y 도 실측값으로": 인도 가운데 y = 평탄화 실측 (flat_precise upper_prec_start_y 153.11 / prec_start_y −120.15).
#   맵 가운데(153.85 / −118.85)와의 차이만큼 인도 안쪽·그 인도 벽·설치 칸 y 를 옮김 (폭 80.2 는 맵 그대로)
try:
    from paving_scraper.flat_precise import PRECISE_PARAMS as _PPY
    _YU, _YL = float(_PPY["upper_prec_start_y"]), float(_PPY["prec_start_y"])
except Exception:
    _YU, _YL = 153.11, -120.15
SIDE_DY = {"upper": _YU - (UPPER_IN[2] + UPPER_IN[3]) / 2, "lower": _YL - (LOWER_IN[2] + LOWER_IN[3]) / 2}
UPPER_IN = (UPPER_IN[0], UPPER_IN[1], UPPER_IN[2] + SIDE_DY["upper"], UPPER_IN[3] + SIDE_DY["upper"])
LOWER_IN = (LOWER_IN[0], LOWER_IN[1], LOWER_IN[2] + SIDE_DY["lower"], LOWER_IN[3] + SIDE_DY["lower"])
WALLS = [(x0, x1, y0 + SIDE_DY["upper"], y1 + SIDE_DY["upper"]) if y0 >= 97.7 and not (x0 == 330.0) else
         (x0, x1, y0 + SIDE_DY["lower"], y1 + SIDE_DY["lower"]) if y1 <= -62.7 and not (x0 == 330.0) else (x0, x1, y0, y1)
         for x0, x1, y0, y1 in WALLS]     # 로봇 쪽 W01·W03·W07(x 330) 은 그대로
# 도로 = 실측으로 옮긴 두 인도의 도로 쪽 벽 사이 (아래쪽 W08 윗면 ~ 위쪽 W05 밑면)
ROAD = (ROAD[0], ROAD[1], max(w[3] for w in WALLS if w[3] <= -60 and w[0] != 330.0), min(w[2] for w in WALLS if w[2] >= 90 and w[0] != 330.0))
RACK = (194.0, 330.0, -25.0, 221.0)                       # 적재대 판 (맵) → 아래 SLOTS 뒤에서 실측 자리로 다시 정함
try:   # 12-15 사용자 "실측값으로 전부": 받침 = 평탄화 노드가 집는 실측 자리 (flat_precise prec_pick_x/y, 12-15 실측 573.87, −222.85)
    from paving_scraper.flat_precise import PRECISE_PARAMS as _PP
    SCRAPER_DOCK = (float(_PP["prec_pick_x"]), float(_PP["prec_pick_y"]))
except Exception:       # paving_scraper 없이 HMI 만 띄울 때
    SCRAPER_DOCK = (573.87, -222.85)

# ---- rokey block_place_stock.py (실측 로봇 좌표, mm)
SLOT1_X, SLOT1_Y, SLOT_DX, SLOT_DY = 280.01, 152.38, -51.0, -112.37
SLOTS = [(SLOT1_X, SLOT1_Y), (SLOT1_X, SLOT1_Y + SLOT_DY), (SLOT1_X + SLOT_DX, SLOT1_Y), (SLOT1_X + SLOT_DX, SLOT1_Y + SLOT_DY)]
# 12-15 "전부 실측값": 적재대 판 = 작업 노드 적재대 자리(실물 티칭)를 블록 크기 + 25 mm 여유로 감쌈. 그릴 때 x 보정 안 받게 맵 보정을 미리 뺌
RACK = (min(x for x, _ in SLOTS) - 12.5 - 25 - MAP_X_SHIFT, max(x for x, _ in SLOTS) + 12.5 + 25 - MAP_X_SHIFT,
        min(y for _, y in SLOTS) - 37.5 - 25, max(y for _, y in SLOTS) + 37.5 + 25)
ROW1_X, ROW_DX = 415.0, 80.0
ROW_Y = [175.14, 150.46, 124.32]
ROW4_X, ROW4_Y = 628.4, [178.90, 150.46, 124.32]
COL_DY = 25.4                           # 3칸 넘을 때 늘이는 칸 간격 (ROW_Y 평균 간격)
AREA_DY = {"upper": SIDE_DY["upper"], "lower": -272.71 + (SIDE_DY["lower"] - SIDE_DY["upper"]) + SIDE_DY["upper"]}   # 칸 y 도 실측 인도로 (12-15)
BLOCK = (75.0, 25.0, 15.0)              # 블록 길이(로봇 X) · 폭 · 두께 (적재대에서는 길이가 로봇 Y)

Z_TABLE, WALL_H = -45.0, 25.0
# 12-15 사용자 "실측값으로 전부": 바닥(스터드 윗면) z = 평탄화 노드 실측 바닥 (flat_model PARAMS floor_z = flat_precise prec_floor_z).
#   TCP GripperDA_v1 = 플랜지 + 281 (jhk 실측)이면 작업 노드 놓는 높이(PLACE_Z −45.42 → 손가락 끝 ≈ 18.6)와도 맞음. 전엔 작업맵 6.2
try:
    from paving_hmi.flat_model import PARAMS as _FP
    Z_STUD = float(_FP["floor_z"])
except Exception:
    Z_STUD = 5.79
Z_RACK = Z_TABLE + 6.0                  # 적재대 칸 윗면 (그림)
SAND_TOP = Z_STUD + WALL_H - BLOCK[2]   # 설치할 모래 윗면 → 놓인 블록 윗면 = 벽 윗면


def _inspect_layout():
    """설치 칸 최종 위치 (paving_inspect config/inspect.yaml: area.origin_xy, layout.block, joint_gap_v, judge.target_z).
    12-15 사용자 "10 11 12 가 7 8 9 와 겹침": 예전엔 rokey 가 처음 놓는 점(4줄 X 628.4 = 3줄 575 와 53 mm)을 썼는데
    실제로는 놓은 뒤 −X 로 밀어 붙이고 4줄은 끌어 맞춤 → RViz(sim_local/world.py)처럼 최종 위치 = 원점부터 블록 길이씩."""
    d = {"ox": 362.08, "oy": 114.32, "L": 75.0, "W": 24.0, "gap": 1.41, "top": -11.55}
    try:
        import yaml
        from ament_index_python.packages import get_package_share_directory
        c = yaml.safe_load(open(os.path.join(get_package_share_directory("paving_inspect"), "config", "inspect.yaml")))
        lay = c["layout"]
        d.update(ox=float(c["area"]["origin_xy"][0]), oy=float(c["area"]["origin_xy"][1]), L=float(lay["block"]["length"]),
                 W=float(lay["block"]["width"]), gap=float(lay.get("joint_gap_v", lay.get("joint_gap", 0.0))),
                 top=float(c["judge"]["target_z"]))
    except Exception:
        pass
    return d


INSP = _inspect_layout()


def cell_xy(side, r, c, shift=False, cols=3):
    """설치 칸 (줄 r, 설치 순서 칸 c: 0 = Y 큰 쪽) 의 최종 블록 가운데 (x, y) mm. 줄 = 로봇에서 멀어지는 쪽 (RViz 와 같음).
    12-15 "실측값으로 전부": 작업 노드는 놓은 뒤 −X 로 벽에 닿을 때까지 밀므로 1줄 = 실측 벽(354.6)에 붙음 → x 는 실측 벽부터 블록 길이씩.
    y 는 검사 설정(inspect.yaml) 원점·간격."""
    x = UPPER_IN[0] + MAP_X_SHIFT + INSP["L"] / 2 + INSP["L"] * r
    y = INSP["oy"] + INSP["W"] / 2 + (INSP["W"] + INSP["gap"]) * (cols - 1 - c)
    if shift and r % 2:
        y -= COL_DY / 2
    return x, y + AREA_DY.get(side, 0.0)


if V3.HAVE_3D:
    gl = V3.gl
    import numpy as np
    from paving_hmi import robot_model
    from PyQt5.QtGui import QFont, QMatrix4x4

    class RealCell3D(V3.Scene3D):
        """실제 좌표 작업장 + M0609 (관절값, 베이스 = 원점). 시점은 고정 (공전 안 함)."""

        U = V3.UNIT_MM
        SAND_SIDES = ("upper", "lower")      # 평평한 모래를 그릴 인도 (② 는 아래쪽을 따로 그림)

        def __init__(self, empty_text=""):
            V3.Scene3D.__init__(self, empty_text)
            from paving_hmi import robot_model
            if robot_model.load() is not None:
                self.arm = V3.RobotArm(self)
                self.arm.set_base(0.0)
            self._collect = []                                  # 12-31 chan: _static 의 고정 상자 모음 (merge_static)
            self._static()
            self.merge_static()
            cx, cy, _ = self.w(380.0, -10.0, 0.0)               # 적재대·판·받침이 다 들어오게
            self.ELEV, self.AZIM = 34.0, -40.0
            self.set_home(30.0, (cx, cy, 2.0))
            self.intro(from_top=False)

        # 로봇 베이스 mm → 장면 (RobotArm.base_tf 와 같은 방향)
        def w(self, x, y, z):
            return -y / self.U, x / self.U, (z - Z_TABLE) / self.U

        def cad_item(self, vf, color, x, y, z):
            """CAD 메시 (mm, 원점 → 로봇 (x, y, z), 축은 로봇과 같음) → 장면 항목. (12-15)"""
            v = vf[0].astype(float)
            sv = np.stack([-(v[:, 1] + y) / self.U, (v[:, 0] + x) / self.U, (v[:, 2] + z - Z_TABLE) / self.U], axis=1)
            it = V3.QMesh(meshdata=gl.MeshData(vertexes=sv, faces=vf[1]), shader=V3.BRIGHT, smooth=False,
                               color=color, glOptions="opaque")
            self.addItem(it)
            if self.world is not None:
                it.setParentItem(self.world)
            return it

        def putr(self, it, xc, yc, z0, lx, ly, lz):
            """가운데 (xc, yc) mm, 밑면 z0, 크기 lx(로봇 X)·ly(로봇 Y)·lz mm."""
            V3.put(it, -yc / self.U, xc / self.U, (z0 - Z_TABLE) / self.U, ly / self.U, lx / self.U, lz / self.U)

        def boxr(self, color, x0, x1, y0, y1, z0, z1, opts="opaque"):
            it = V3.FaceMesh(color, opts)
            self.addItem(it)
            self.putr(it, (x0 + x1) / 2, (y0 + y1) / 2, z0, x1 - x0, y1 - y0, z1 - z0)
            if getattr(self, "_collect", None) is not None and opts == "opaque":
                self._collect.append(it)
            return it

        def merge_static(self):
            """12-31 chan (사용자 "5번 허가", 합치기 그림 3D_합치기_대상_12-31.png): _static 이 만든 불투명 고정 상자
            (레고판·받침·도로·노란 선·벽 W01~W10·모래·적재대 판·칸 자리·받침·거치대 상자)를 메시 하나로 합침 → 프레임마다 그리기 1번.
            면 색(FaceMesh 의 면 밝기)·위치는 그대로 옮겨 담으므로 보이는 모양은 같음.
            로봇이 집어 가는 것(받침 위 스크래퍼 dock_scr · 거치대 위 다짐판 rack_tmp · 롤러 dock_rol)은 숨겼다 보였다 하므로 빼고 따로 둠.
            CAD 메시(조명 셰이더)·글자는 원래 따로. 반환: 합친 상자 수."""
            got, self._collect = self._collect or [], None
            if os.environ.get("PAVING_3D_MERGE", "1") == "0":   # 끄기 (비교·문제 생길 때)
                self.static_mesh = None
                return 0
            keep = {id(it) for name in ("dock_scr", "rack_tmp", "dock_rol") for it in (getattr(self, name, None) or [])}
            boxes = [it for it in got if id(it) not in keep and it.visible() and it.parentItem() is None]
            self.static_mesh = None
            if len(boxes) < 2:
                return 0
            vs, fs, cs, n = [], [], [], 0
            for it in boxes:
                md = it.opts["meshdata"]
                v = md.vertexes()
                T = np.array(it.transform().data(), float).reshape(4, 4).T          # Qt 는 열 우선
                vs.append(v @ T[:3, :3].T + T[:3, 3])
                fs.append(md.faces() + n)
                cs.append(md.faceColors())
                n += len(v)
            md = gl.MeshData(vertexes=np.vstack(vs), faces=np.vstack(fs), faceColors=np.vstack(cs))
            self.static_mesh = V3.QMesh(meshdata=md, shader=None, smooth=False, glOptions="opaque", computeNormals=False)
            self.addItem(self.static_mesh)
            for it in boxes:
                self.removeItem(it)
            return len(boxes)

        def label(self, text, x, y, z, size=9):
            t = V3.QText(pos=self.w(x, y, z), text=text, color=V3.T_DIM, font=QFont(FONT, size, QFont.Bold))
            self.addItem(t)
            return t

        def textr(self, size=9):
            t = V3.QText(pos=(0, 0, 0), text="", color=V3.T_MAIN, font=QFont(FONT, size, QFont.Bold))
            self.addItem(t)
            return t

        def put_rot(self, it, xc, yc, z0, lx, ly, lz, deg):
            """putr 에 로봇 z 축 회전 (deg, 로봇 X 에서 Y 쪽으로). lx = 회전 전 로봇 X 길이."""
            m = QMatrix4x4()
            m.translate(-yc / self.U, xc / self.U, (z0 - Z_TABLE) / self.U)
            m.rotate(deg, 0, 0, 1)
            m.scale(ly / self.U, lx / self.U, max(lz / self.U, 1e-4))
            it.setTransform(m)

        def pile_boxes(self):
            """12-28 chan (사용자 "3D에는 딴 좌표대로 블록 세워두고"): 사진으로 찾은 더미·꺼내 둔 블록을 그 자리·각도로.
            [(x, y, z0, 각도, 색)]. 더미는 줄마다 층수만큼, 줄 = 가운데에서 폭 방향 (-1, 0, +1) x 블록 폭 (triple._lines)."""
            T, Wd = BLOCK[2], BLOCK[1]
            out, labels = [], []
            for p in self.world_piles():
                road = p.get("where") == "road"
                z0 = Z_STUD if road else Z_RACK
                ang = float(p.get("angle") or 0.0)
                t = math.radians(ang)
                vx, vy = -math.sin(t), math.cos(t)          # 폭 방향
                if (p.get("layers") or 0) > 1:
                    lines = P.pile_lines(p)
                    tops = P.pile_tops(p)
                    for i, n in enumerate(lines[:3]):
                        cx, cy = p["x"] + (i - 1) * Wd * vx, p["y"] + (i - 1) * Wd * vy
                        for k in range(n):
                            bad = k == n - 1 and tops.get(i)
                            col = V3.C_FAIL if bad else (V3.C_BLOCK if k % 2 == 0 else V3.rgba("#f6c99a"))
                            out.append((cx, cy, z0 + k * T, ang, col))
                    labels.append((p["x"], p["y"], z0 + max(lines) * T + 12,
                                   f"적재대 {max(lines)}층 · {p.get('total') or sum(lines)}장"))
                else:
                    for b in p.get("blocks") or []:
                        col = V3.C_FAIL if b.get("defect") is True else V3.rgba("#f5b041")
                        out.append((b["x"], b["y"], z0, float(b.get("angle") if b.get("angle") is not None else ang), col))
                    if p.get("blocks"):
                        labels.append((p["x"], p["y"], z0 + T + 10, f"꺼내 둠 ({'도로' if road else '판'}) {len(p['blocks'])}장"))
            return out, labels

        def world_piles(self):
            """12-28 chan: 적재대에서 찾은 더미·꺼내 둔 블록 (모든 실좌표 3D 탭에 그림). set_extra(piles) 가 먼저, 없으면 hmi_main 공급."""
            ps = self.extra.get("piles")
            if ps is None and V3.PILES_SOURCE:
                ps = V3.PILES_SOURCE()
            return ps or []

        def aside_boxes(self):
            """12-28 chan (사용자 "단차할때도 문제있으면 블록 3개 꺼내서"): 07 부분 보수가 빼 둔 블록 (repair_state aside).
            [(x, y, z0, 각도, 색)] — 가로 3장 묶음은 폭 방향으로 나란히."""
            out, labels = [], []
            for a in (V3.ASIDE_SOURCE() if V3.ASIDE_SOURCE else None) or []:
                x, y = a["xy"]
                n = int(a.get("n") or 1)
                ang = float(a.get("angle") if a.get("angle") is not None else 0.0)
                t = math.radians(ang)
                vx, vy = -math.sin(t), math.cos(t)
                z0 = Z_STUD if a.get("where") == "도로" else Z_RACK
                for k in range(n):
                    off = (k - (n - 1) / 2) * BLOCK[1]
                    out.append((x + off * vx, y + off * vy, z0, ang, V3.rgba("#f39c12")))
                labels.append((x, y, z0 + BLOCK[2] + 10, f"보수로 뺀 블록 {', '.join(map(str, a.get('cells') or []))}번 ({a.get('where') or ''})"))
            return out, labels

        def world_tick(self):
            """12-28 chan: 매 프레임 (Scene3D._tick). 더미·꺼내 둔 블록·보수로 뺀 블록을 찾은 좌표·각도 그대로."""
            if not hasattr(self, "pile_items"):
                self.pile_items, self.pile_labels = [], []
            boxes, labels = self.pile_boxes()
            b2, l2 = self.aside_boxes()
            boxes, labels = boxes + b2, labels + l2
            while len(self.pile_items) < len(boxes):
                self.pile_items.append(self.mesh(V3.C_BLOCK))
            while len(self.pile_labels) < len(labels):
                self.pile_labels.append(self.textr(9))
            L, W, T = BLOCK
            for it, bx in zip(self.pile_items, boxes):
                x, y, z0, ang, col = bx
                it.show()
                it.setColor(col)
                self.put_rot(it, x, y, z0, L, W, T * 0.94, ang)
            for it in self.pile_items[len(boxes):]:
                it.hide()
            for t, lb in zip(self.pile_labels, labels):
                t.setData(pos=self.w(lb[0], lb[1], lb[2]), text=lb[3], color=V3.T_MAIN)
            for t in self.pile_labels[len(labels):]:
                t.setData(text="")

        BED_DX = BED_DZ = 0.0    # 판(레고판·도로·벽·모래) 옮김 mm. ③④ 는 작업 노드 설치 좌표에 맞춤 (RealGrid3D, 12-15 사용자 A)

        def _static(self):
            dx, oz = MAP_X_SHIFT + self.BED_DX, self.BED_DZ
            b = BOARD
            self.boxr(V3.rgba("#d5d8dc"), b[0] + dx, b[1] + dx, b[2], b[3], Z_TABLE + min(oz, 0.0), Z_STUD - 3 + oz)   # 받침 (높이 미측정)
            self.boxr(V3.rgba("#9fb8a4"), b[0] + dx, b[1] + dx, b[2], b[3], Z_STUD - 3 + oz, Z_STUD + oz)        # 레고판
            r = ROAD
            self.boxr(V3.rgba("#5f6a6a"), r[0] + dx, r[1] + dx, r[2], r[3], Z_STUD + oz, Z_STUD + 1 + oz)        # 도로
            yc = (r[2] + r[3]) / 2
            self.boxr(V3.rgba("#f4d03f"), r[0] + dx, r[1] + dx, yc - 1.5, yc + 1.5, Z_STUD + 1 + oz, Z_STUD + 1.3 + oz)
            for x0, x1, y0, y1 in WALLS:                                                              # 벽 W01~W10
                self.boxr(V3.rgba("#bdc3c7"), x0 + dx, x1 + dx, y0, y1, Z_STUD + oz, Z_STUD + WALL_H + oz)
            for side in self.SAND_SIDES:                                                              # 인도 모래 (평평)
                u = UPPER_IN if side == "upper" else LOWER_IN
                self.boxr(V3.C_SAND, u[0] + dx, u[1] + dx, u[2], u[3], Z_STUD + oz, self.sand_top(side) + oz)
            k = RACK                                                                                  # 적재대 판
            self.boxr(V3.rgba("#e5e8e8"), k[0] + dx, k[1] + dx, k[2], k[3], Z_TABLE, Z_RACK - 1)
            for sx_, sy_ in SLOTS:                                                                    # 칸 자리
                self.boxr(V3.rgba("#aab7b8"), sx_ - 12.75, sx_ + 12.75, sy_ - 37.75, sy_ + 37.75, Z_RACK - 1, Z_RACK)
            dk = SCRAPER_DOCK                                                                         # 스크래퍼 받침
            # 12-15 CAD: 받침 V1(56 x 94 x 35) 밑면 = 집는 날끝 z − 7.5. 그 아래 지지대(높이 미측정)는 상자
            zst = (float(_PP["prec_pick_z"]) if "_PP" in globals() else 3.92) - 7.5
            stand = robot_model.cad_stl("rg2_scraper_stand_v1")
            self.boxr(V3.rgba("#85929e"), dk[0] - 30, dk[0] + 30, dk[1] - 50, dk[1] + 50, Z_TABLE, zst if stand else Z_STUD)
            if stand is not None:
                self.cad_item(stand, V3.rgba("#aab7b8"), dk[0], dk[1], zst)
            self.label("적재대", 200, 225, Z_TABLE + 20)
            self.label("아래쪽 인도", 500, -175, Z_STUD + 45)
            self.label("위쪽 인도", 500, 215, Z_STUD + 45)
            self.label("도로", 690, 17, Z_STUD + 10)
            self.label("스크래퍼 받침", dk[0], dk[1] - 25, Z_TABLE + 60)
            # 12-15 실측 "받침에 스크래퍼가 있어야 하고 집고 놓는 모션": 받침에 세워 둔 스크래퍼. 손에 쥐면(arm.scraper) 숨김
            #   scraper_node: 받침 위 TCP z 75.5 에서 집음, 날 끝 = TCP − 65 → 날 밑 z 10.5. 날 폭 75 (로봇 Y 로 봄), 두께 3, 높이 30
            # 12-15 "전부 실측값": TCP 281 = 날 끝 → 날 밑 = 실측 집는 높이 prec_pick_z (3.92). 손잡이 위끝은 그대로
            try:
                zb = float(_PP["prec_pick_z"])
            except Exception:
                zb = 3.92
            scr = robot_model.cad_stl("rg2_scraper_v5")
            if scr is not None:      # CAD 스크래퍼: 날끝 = 집는 TCP, 날 폭(CAD Y) = 로봇 Y
                self.dock_scr = [self.cad_item(scr, V3.rgba("#2c3e50"), dk[0], dk[1], zb)]
            else:
                self.dock_scr = [self.boxr(V3.rgba("#2c3e50"), dk[0] - 1.5, dk[0] + 1.5, dk[1] - 37.5, dk[1] + 37.5, zb, zb + 30),
                                 self.boxr(V3.rgba("#566573"), dk[0] - 6, dk[0] + 6, dk[1] - 6, dk[1] + 6, zb + 30, 75.5 + 40)]

            # 12-16 다짐판 거치대 (tamp_flat.yaml rack_pose, 신유찬 실측). 거치대 CAD 는 아직 없음 → 받침 상자 + 판
            #   판 밑면 = 쥐는 TCP z (손에 든 그림 view3d RobotArm.tamper 와 같은 약속: 판 밑면 = TCP)
            tr = V3.P.TAMP_RACK
            zt = tr[2]
            self.boxr(V3.rgba("#85929e"), tr[0] - 40, tr[0] + 40, tr[1] - 42, tr[1] + 42, Z_TABLE, zt)
            tcad = robot_model.cad_stl("rg2_tamper_06")
            if tcad is not None:
                self.rack_tmp = [self.cad_item(tcad, V3.rgba("#7d6608"), tr[0], tr[1], zt)]
            else:
                self.rack_tmp = [self.boxr(V3.rgba("#7d6608"), tr[0] - 35, tr[0] + 35, tr[1] - 38, tr[1] + 38, zt, zt + 8)]
            self.label("다짐판", tr[0], tr[1] - 50, Z_TABLE + 50)

            # 12-16 ④ 롤러 받침 (origin/main rg2_roller_v6_d64 stand, 74 x 56 x 42). 받침 밑면 = 꽂힌 바퀴 바닥 − 8 (CAD "공구 바닥 Z8").
            #   그 아래 지지대(높이 미측정)는 상자. 바퀴 축 = 로봇 Y (roller_test.yaml orient: 손가락이 Y 로 닫힘)
            rp = V3.P.ROLLER_PICK
            zs = rp[2] - 8.0
            rst = robot_model.cad_stl("rg2_roller_stand_v6")
            self.boxr(V3.rgba("#85929e"), rp[0] - 37, rp[0] + 37, rp[1] - 28, rp[1] + 28, Z_TABLE, zs)
            if rst is not None:
                self.cad_item(rst, V3.rgba("#aab7b8"), rp[0], rp[1], zs)
            self.dock_rol = []
            for name, col in (("rg2_roller_fork_v6", "#34495e"), ("rg2_roller_wheel_v6", "#d35400")):
                rc = robot_model.cad_stl(name)
                if rc is not None:
                    self.dock_rol.append(self.cad_item(rc, V3.rgba(col), rp[0], rp[1], rp[2]))
            self.label("롤러", rp[0] - 45, rp[1] - 40, Z_TABLE + 20)    # 아래쪽 인도 글자와 안 겹치게 낮게

        def sand_top(self, side):
            return SAND_TOP

        def busy(self):
            return True       # 저절로 공전하지 않음 (실제 좌표 작업장은 고정 시점)

        def _tick(self):
            held = bool(self.arm and getattr(self.arm, "scraper", False))
            for it in getattr(self, "dock_scr", []):     # 손에 쥐면 받침에서 사라짐 (집기·반납이 보이게, 12-15)
                it.setVisible(not held)
            th = bool(self.arm and getattr(self.arm, "tamper", False))
            for it in getattr(self, "rack_tmp", []):     # 12-16: 다짐판도 손에 쥐면 거치대에서 사라짐
                it.setVisible(not th)
            rh = bool(self.arm and getattr(self.arm, "roller", False))
            for it in getattr(self, "dock_rol", []):     # 12-16: 롤러도 손에 쥐면 받침에서 사라짐
                it.setVisible(not rh)
            super()._tick()

    # ------------------------------------------------------------------ ① 적재대
    class RealStock3D(RealCell3D):
        """view3d.Stock3D 와 같은 set_data(slots, current, max_stack, nxt). 칸 위치 = rokey SLOTS (1·2번 먼 쪽)."""

        def __init__(self, empty_text="작업 노드·재고 측정 노드 없음"):
            super().__init__(empty_text)
            self.slots, self.current, self.next, self.max_stack = [], -1, None, 3
            self.cols = []
            for i, (x, y) in enumerate(SLOTS):
                c = {"x": x, "y": y, "blocks": [], "shown": 0.0, "halo": self.glow(), "label": self.textr(9),
                     "pad": self.mesh(V3.C_PAD), "posts": [self.mesh(V3.C_STEEL), self.mesh(V3.C_STEEL)]}
                self.putr(c["pad"], x, y, Z_RACK, 28.0, 80.0, 0.8)
                self.cols.append(c)
            self.probe = self.mesh(V3.C_ACCENT)
            self.probe.hide()
            self.probe_z = 120.0
            self.set_message(empty_text)

        def set_data(self, slots, current=-1, max_stack=3, nxt=None):
            self.slots, self.current, self.next, self.max_stack = list(slots or [])[:4], current, nxt, max_stack
            if self.world_piles():                        # 12-28 chan: 3장씩 쌓는 적재대
                self.set_message("")
                self.set_hud(P.piles_text(self.world_piles()) + (" · 재는 중" if current >= 0 else ""))
                return
            if not self.slots:
                self.set_message(self.empty_text)
                self.set_hud("")
                return
            self.set_message("")
            have = sum(c or 0 for c, _, _ in self.slots)
            self.set_hud(f"적재대 블록 {have}개" + (f" · 기둥 {current + 1} 측정 중" if current >= 0 else ""))

        def animate(self, dt):
            n_sl = len(self.slots)
            L, W, T = BLOCK[0], BLOCK[1], BLOCK[2]
            if self.world_piles():                        # 12-28 chan: 3장씩이면 네 칸은 숨김 (더미는 world_tick 이 그림)
                for c in self.cols:
                    for it in c["blocks"] + c["posts"] + [c["pad"], c["halo"]]:
                        it.hide()
                    c["label"].setData(text="")
                self.probe.hide()
                return
            for c in self.cols:
                c["pad"].show()
            for i, c in enumerate(self.cols):
                cnt, h, failed = self.slots[i] if i < n_sl else (0, None, False)
                n = cnt or 0
                while len(c["blocks"]) < n:
                    c["blocks"].append(self.mesh(V3.C_BLOCK))
                c["shown"] = V3.approach(c["shown"], float(n), dt, 5.0)
                for k, b in enumerate(c["blocks"]):
                    f = max(0.0, min(1.0, c["shown"] - k))
                    if f <= 0.01:
                        b.hide()
                        continue
                    b.show()
                    self.putr(b, c["x"], c["y"], Z_RACK + k * T + (1.0 - f) * 40.0, W, L, T * 0.94 * f)   # 적재대: 길이가 로봇 Y
                    b.setColor(V3.C_BLOCK if k % 2 == 0 else V3.rgba("#f6c99a"))
                top = Z_RACK + c["shown"] * T
                post_h = max(n, self.max_stack, 1) * T + 10
                for s, p in zip((-1, 1), c["posts"]):
                    p.setVisible(i < n_sl)
                    self.putr(p, c["x"], c["y"] + s * (L / 2 + 4), Z_RACK, 4, 4, post_h)
                c["pad"].setColor(V3.C_FAIL if failed else (V3.C_ACCENT if i == self.next else V3.C_PAD))
                if i == self.current:
                    c["halo"].show()
                    c["halo"].setColor((0.24, 0.65, 1.0, self.pulse()))
                    self.putr(c["halo"], c["x"], c["y"], Z_RACK, W + 10, L + 10, max(top - Z_RACK, 5))
                else:
                    c["halo"].hide()
                if i >= n_sl:
                    c["label"].setData(text="")
                    continue
                if failed:
                    t, col = "측정 실패", (192, 57, 43, 255)
                elif cnt is None:
                    t, col = "측정 전", V3.T_DIM
                else:
                    t, col = f"{cnt}개" + (f" · {h:.1f} mm" if h is not None else ""), V3.T_MAIN
                c["label"].setData(pos=self.w(c["x"], c["y"] + 30, Z_RACK + post_h + 8), text=f"기둥 {i + 1}  {t}", color=col)   # 12-15: 기둥 위 (전엔 블록에 가려 안 보였음)
            if 0 <= self.current < min(n_sl, 4) and not (self.arm and self.arm.live):     # 측정 장치 (로봇 값 있으면 실제 팔)
                c = self.cols[self.current]
                top = Z_RACK + c["shown"] * T
                self.probe_z = V3.approach(self.probe_z, top + 8 + 25 * (0.5 + 0.5 * math.sin(self.t * 2.5)), dt, 6)
                self.probe.show()
                self.putr(self.probe, c["x"], c["y"], self.probe_z, 12, 12, 45)
            else:
                self.probe.hide()
                self.probe_z = 120.0

    # ------------------------------------------------------------------ ③·④ 설치 칸 공통
    class RealGrid3D(RealCell3D):
        """view3d.Grid3D 와 같은 set_data(rows, cols, cells, current, shift, areas). 칸 위치 = cell_xy (rokey 놓는 위치)."""

        # 12-15 사용자 A: 작업 노드 설치 좌표와 판(작업맵·평탄화 실측)이 X 23 mm · Z 62 mm 어긋나 블록이 벽에서 떨어지고
        #   그리퍼가 모래에 파묻혀 보였음 → ③④ 에서만 판을 설치 좌표로 옮김 (② 평탄화 판은 그대로)
        #   (12-15 다시: 놓는 점 대신 검사 설정의 최종 칸 위치·윗면 기준 — RViz 와 같음. 첫 판은 놓는 점 기준이라 4줄이 겹쳤음)
        # 12-15 "실측값으로 전부": 판을 따로 옮기지 않음 (② 와 같은 실측 판). 전엔 X 23 · Z 62 mm 어긋남을 판 이동으로 메웠는데
        #   원인은 TCP 길이(200 가정, 실측 281)였음. 놓인 블록 윗면 = 벽 윗면 (모래 윗면 SAND_TOP)
        BED_DX = BED_DZ = 0.0
        STOP = SAND_TOP

        def __init__(self, empty_text):
            super().__init__(empty_text)
            self.key, self.cells_it, self.pos, self.blocks = None, [], [], None
            self.rows = self.cols = 0
            self.current, self.labels_text = -1, []
            self.set_message(empty_text)

        def _size(self, i):
            """칸 i 블록 크기 (로봇 X, 로봇 Y). 12-23 chan: 패턴 세로(V) 블록은 긴 변이 로봇 Y."""
            b = self.blocks[i] if self.blocks and i < len(self.blocks) else None
            return (BLOCK[1], BLOCK[0]) if b and b.get("dir") == "V" else (BLOCK[0], BLOCK[1])

        def _layout(self, rows, cols, sides, shift):
            # 12-23 chan: 블록 자리·방향 = 작업 노드가 실제로 놓는 좌표 (protocol.plan_blocks). 세로 블록을 예전 칸 자리에서
            #   돌리기만 하면 겹쳤음 (사용자 "456 왜 저따구로 놓음? 10 11 12도"). 패턴이 없으면 예전 격자 (cell_xy)
            blocks = self.extra.get("blocks")
            n = rows * cols * len(sides)
            self.blocks = blocks if blocks and len(blocks) == n and all(blocks) else None
            key = (rows, cols, sides, shift, tuple((b["x"], b["y"], b["dir"]) for b in self.blocks) if self.blocks else None)
            if key == self.key:
                return False
            self.key = key
            for c in self.cells_it:
                for it in c["items"]:
                    self.removeItem(it)
            self.cells_it, self.pos = [], []
            for side in sides:
                for r in range(rows):
                    for c in range(cols):
                        # 12-15 사용자 "RViz 는 로봇 기준 1 2 3 인데 HMI 는 3 2 1": HMI 칸 c 를 그대로 rokey 칸 c 자리에 놨었음 →
                        #   RViz(sim_local/world.hmi_index_to_n)와 같게 HMI 칸 (r, c) = 설치 순서 r*cols + (cols−1−c) 자리
                        i = len(self.pos)
                        if self.blocks:
                            x, y = self.blocks[i]["x"], self.blocks[i]["y"]
                        else:
                            x, y = cell_xy(side, r, cols - 1 - c, shift, cols)
                        self.pos.append((x, y))
                        it = {"pad": self.mesh(V3.C_SLOT), "block": self.mesh(V3.C_BLOCK), "halo": self.glow(),
                              "label": self.textr(8), "h": 0.0, "drop": 0.0}
                        lx, ly = self._size(i)
                        self.putr(it["pad"], x, y, self.STOP - 0.3, lx + 2, ly + 2, 0.9)
                        it["items"] = [it["pad"], it["label"], it["block"], it["halo"]]
                        self.cells_it.append(it)
            return True

        def set_data(self, rows, cols, cells, current=-1, shift=False, areas=None):
            if areas:
                sides = tuple(V3.side_of(a) for a in areas)
            else:
                sides = tuple(V3.side_of(s) for s in (self.extra.get("sides") or ["upper"]))[:1]
            if rows * cols == 0 or len(cells) < rows * cols * len(sides):
                self.rows = self.cols = 0
                self.set_message(self.empty_text)
                self.set_hud("")
                for c in self.cells_it:
                    for it in c["items"]:
                        it.hide()
                self.current = -1
                return
            self.set_message("")
            built = self._layout(rows, cols, sides, shift)
            for c in self.cells_it:
                for it in c["items"][:2]:
                    it.show()
            self.rows, self.cols, self.current = rows, cols, current
            self.labels_text = [t.replace("\n", " ") for _, t in cells]
            self.update_cells(built)

        def update_cells(self, built):
            pass

    class RealPlace3D(RealGrid3D):
        """③ 설치 (view3d.Place3D 와 같은 set_extra(states, phase)). 로봇 값이 있으면 실제 팔이 블록을 듦, 없으면 블록이 적재대→칸."""

        def __init__(self, empty_text="시공 계획을 적용하세요"):
            super().__init__(empty_text)
            self.states, self.prev, self.phase = [], [], ""
            self.fly = self.mesh(V3.C_BLOCK)
            self.fly.hide()
            self.fly_more = [self.mesh(V3.C_BLOCK), self.mesh(V3.C_BLOCK)]   # 12-28 chan: 3장 한 번에 = 옆 2장도 같이
            for it in self.fly_more:
                it.hide()
            self.fly_pos, self.fly_cell = None, -1

        def update_cells(self, built):
            n = len(self.cells_it)
            st = list(self.extra.get("states") or [V3.P.CELL_WAIT] * n)[:n]
            st += [V3.P.CELL_WAIT] * (n - len(st))
            for i, it in enumerate(self.cells_it):
                was = self.prev[i] if (not built and i < len(self.prev)) else st[i]
                if st[i] == V3.P.CELL_DONE and was != V3.P.CELL_DONE:
                    it["drop"] = 40.0
                if built:
                    it["h"] = 1.0 if st[i] == V3.P.CELL_DONE else 0.0
            self.prev, self.states = st, st
            self.phase = self.extra.get("phase") or ""
            ok = sum(1 for s in st if s == V3.P.CELL_DONE)
            no = self.labels_text[self.current].split(" ")[0] if 0 <= self.current < len(self.labels_text) else ""
            self.set_hud(f"설치 {ok} / {n} 칸" + (f" · 지금 {no}번 칸 {self.phase}" if no and self.working() else ""))

        def working(self):
            return 0 <= self.current < len(self.states) and self.states[self.current] == V3.P.CELL_DOING

        def animate(self, dt):
            P_ = V3.P
            if not self.rows or len(self.states) != len(self.cells_it):
                return
            for i, (it, s) in enumerate(zip(self.cells_it, self.states)):
                x, y = self.pos[i]
                it["h"] = V3.approach(it["h"], 1.0 if s == P_.CELL_DONE else 0.0, dt, 8.0)
                it["drop"] = V3.approach(it["drop"], 0.0, dt, 5.0)
                pad = {P_.CELL_DONE: V3.C_DONE, P_.CELL_FAIL: V3.C_FAIL, P_.CELL_SKIP: V3.C_SKIP}.get(s, V3.C_SLOT)
                if s == P_.CELL_DOING:
                    pad = V3.mix(V3.C_SLOT, V3.C_DOING, 0.5 + 0.5 * math.sin(self.t * 4))
                it["pad"].setColor(pad)
                if it["h"] > 0.02:
                    it["block"].show()
                    lx, ly = self._size(i)
                    self.putr(it["block"], x, y, self.STOP + it["drop"], lx, ly, BLOCK[2] * it["h"])
                else:
                    it["block"].hide()
                if s == P_.CELL_DOING:
                    it["halo"].show()
                    it["halo"].setColor((1.0, 0.69, 0.25, self.pulse(4.0)))
                    lx, ly = self._size(i)
                    self.putr(it["halo"], x, y, self.STOP, lx + 6, ly + 6, 6)
                else:
                    it["halo"].hide()
                col = V3.T_ON if (it["h"] > 0.5 or s == P_.CELL_DOING) else (V3.T_DIM if s == P_.CELL_SKIP else V3.T_MAIN)
                it["label"].setData(pos=self.w(x - 8, y + 4, self.STOP + BLOCK[2] * it["h"] + 2 + it["drop"]),
                                    text=self.labels_text[i].split(" ")[0], color=col)
            self._fly(dt)

        def _fly(self, dt):
            """지금 칸으로 가는 블록 (로봇 값이 없을 때만): 집기(적재대 위) → 이동(칸 위) → 내려놓기 → 누르기."""
            live = bool(self.arm and self.arm.live)
            if self.arm:
                self.arm.hold = live and self.working() and self.phase in ("이동", "내려놓기")
                b = self.blocks[self.current] if self.blocks and 0 <= self.current < len(self.blocks) else None
                self.arm.hold_dir = b["dir"] if b else "H"          # 12-23 chan: 쥔 블록 방향 = 지금 놓는 블록
                # 12-31 사용자 "집은 개수대로": 작업 노드는 집은 뒤 실제로 쥔 칸만 '작업 중'으로 남김 (불량을 빼서 1·2장이면 나머지는 대기로)
                self.arm.hold_n = max(1, min(3, sum(1 for st in self.states if st == V3.P.CELL_DOING)))
            if not self.working() or live:
                self.fly.hide()
                for it in self.fly_more:
                    it.hide()
                self.fly_cell = -1
                return
            x, y = self.pos[self.current]
            hi = Z_STUD + WALL_H + 60
            pick = (SLOTS[0][0], SLOTS[0][1], Z_RACK + 6 * BLOCK[2] + 20)
            m = P.main_pile(self.world_piles())               # 12-28 chan: 3장씩이면 찾은 더미 위에서 집음
            if m:
                pick = (m["x"], m["y"], Z_RACK + max(P.pile_lines(m)) * BLOCK[2] + 20)
            tgt = {"집기": pick, "이동": (x, y, hi), "내려놓기": (x, y, self.STOP + 10),
                   "누르기": (x, y, self.STOP + 1 * math.sin(self.t * 14))}.get(self.phase, pick)
            if self.fly_cell != self.current or self.fly_pos is None:
                self.fly_cell, self.fly_pos = self.current, list(pick)
            self.fly_pos[2] = V3.approach(self.fly_pos[2], tgt[2], dt, 6.4)
            if self.phase != "이동" or self.fly_pos[2] > hi - 20:
                self.fly_pos[0] = V3.approach(self.fly_pos[0], tgt[0], dt, 4.0)
                self.fly_pos[1] = V3.approach(self.fly_pos[1], tgt[1], dt, 4.0)
            self.fly.show()
            lx, ly = self._size(self.current) if self.fly_pos[2] < hi - 20 else (BLOCK[0], BLOCK[1])
            self.putr(self.fly, self.fly_pos[0], self.fly_pos[1], self.fly_pos[2], lx, ly, BLOCK[2])
            # 12-28 chan: 같이 작업 중인 칸 (3장 한 번에) → 지금 칸과의 간격 그대로 같이 들고 감
            x0, y0 = self.pos[self.current]
            mates = [k for k, st in enumerate(self.states) if st == V3.P.CELL_DOING and k != self.current][:2]
            for it, k in zip(self.fly_more, mates + [None] * 2):
                if k is None:
                    it.hide()
                    continue
                it.show()
                kx, ky = self.pos[k]
                self.putr(it, self.fly_pos[0] + kx - x0, self.fly_pos[1] + ky - y0, self.fly_pos[2], lx, ly, BLOCK[2])

    class RealInspect3D(RealGrid3D):
        """④ 단차 (view3d.Inspect3D 와 같은 set_extra(dz, judges, tol, skip)). 블록 윗면 = 벽 윗면 + 단차 × EXAG."""

        EXAG = 2.0             # 단차 1 mm → 그림 2 mm (작아서 과장). 12-16 사용자 "단차 과장도 2배로 줄이고" (그 전 5)

        def __init__(self, empty_text="설치 후 검사합니다"):
            super().__init__(empty_text)
            self.dz, self.judges, self.tol, self.skip = [], [], None, []
            self.band = self.mesh((0.24, 0.65, 1.0, 0.16), shader=None, opts="translucent", depth=10)
            self.band.hide()
            self.probe = self.mesh(V3.C_ACCENT)
            self.probe.hide()
            self.probe_z = 120.0

        def update_cells(self, built):
            # 12-28 chan: 12-16 롤러 굴린 높이 선(draw_roller_lines) 지움. ④ 는 깊이로 재고 높이는 아래 칸 높이 지도 (insp_view.InspectPanel3D)
            P_ = V3.P
            n = len(self.cells_it)

            def fit(v, fill):
                v = list(v or [])[:n]
                return v + [fill] * (n - len(v))
            self.dz = fit(self.extra.get("dz"), None)
            self.judges = fit(self.extra.get("judges"), P_.J_NONE)
            self.skip = fit(self.extra.get("skip"), False)
            self.tol = self.extra.get("tol")
            if built:
                for it in self.cells_it:
                    it["h"] = BLOCK[2]
            ok = sum(1 for j in self.judges if j == P_.J_PASS)
            bad = sum(1 for j in self.judges if j == P_.J_FAIL)
            self.set_hud(f"합격 {ok} · 불합격 {bad}" + (f" · 허용 ±{self.tol:g} mm" if self.tol else "")
                         + f" · 단차 높이 {self.EXAG:g}배 과장")

        def animate(self, dt):
            P_ = V3.P
            if not self.rows or len(self.dz) != len(self.cells_it):
                return
            top0 = self.STOP + BLOCK[2]
            if self.tol:
                xs = [p[0] for p in self.pos]
                ys = [p[1] for p in self.pos]
                self.band.show()
                self.putr(self.band, (min(xs) + max(xs)) / 2, (min(ys) + max(ys)) / 2, top0 - self.tol * self.EXAG,
                          max(xs) - min(xs) + BLOCK[0] + 8, max(ys) - min(ys) + BLOCK[1] + 8, 2 * self.tol * self.EXAG)
            else:
                self.band.hide()
            for i, it in enumerate(self.cells_it):
                x, y = self.pos[i]
                dz, j = self.dz[i], self.judges[i]
                empty = j == P_.J_NOT_INST or (j == P_.J_NONE and self.skip[i])
                it["h"] = V3.approach(it["h"], max(BLOCK[2] + (dz or 0.0) * self.EXAG, 0.5), dt, 4.0)
                col = {P_.J_PASS: V3.C_BLOCK, P_.J_FAIL: V3.C_FAIL, P_.J_ACCEPT: V3.C_ACCEPT,
                       P_.J_MEAS_FAIL: V3.C_MEASFAIL}.get(j, V3.C_BLOCK_DIM)
                it["pad"].setColor({P_.J_PASS: V3.C_DONE, P_.J_FAIL: V3.C_FAIL}.get(j, V3.C_SLOT if not empty else V3.C_SKIP))
                if empty:
                    it["block"].hide()
                else:
                    it["block"].show()
                    it["block"].setColor(col)
                    lx, ly = self._size(i)                   # 12-23 chan: 패턴 세로 블록
                    self.putr(it["block"], x, y, self.STOP, lx, ly, it["h"])
                if i == self.current:
                    it["halo"].show()
                    it["halo"].setColor((0.24, 0.65, 1.0, self.pulse(4.0)))
                    lx, ly = self._size(i)
                    self.putr(it["halo"], x, y, self.STOP, lx + 6, ly + 6, it["h"] + 4)
                else:
                    it["halo"].hide()
                it["label"].setData(pos=self.w(x - 20, y + 4, self.STOP + (0 if empty else it["h"]) + 2),
                                    text=self.labels_text[i], color=V3.T_DIM if empty else V3.T_ON)
            if 0 <= self.current < len(self.cells_it) and not (self.arm and self.arm.live):
                x, y = self.pos[self.current]
                top = self.STOP + self.cells_it[self.current]["h"]
                self.probe_z = V3.approach(self.probe_z, top + 6 + 22 * (0.5 + 0.5 * math.sin(self.t * 3)), dt, 6)
                self.probe.show()
                self.putr(self.probe, x, y, self.probe_z, 9, 9, 45)
            else:
                self.probe.hide()
                self.probe_z = 120.0

else:
    RealCell3D = RealStock3D = RealPlace3D = RealInspect3D = None
