"""M0609 로봇 모양 (HMI V2 3D 장면용, 2026-12-14, 브랜치 chan-hmi-v2).

두산 공식 dsr_description2 의 urdf/m0609.white.urdf 와 meshes/m0609_white/*.dae 를 **읽기만** 한다 (강사 코드 수정 없음).
  - URDF 에서 관절 순서·원점(xyz, rpy)·축과 링크별 메시 파일을 읽고, COLLADA(.dae) 에서 삼각형을 읽는다.
  - fk(관절 [deg] x6) → 링크별 4x4 변환 (base_link 기준, m). 관절값은 HMI 가 받는 /dsr01/joint_states 와 같은 순서.
  - 패키지를 못 찾으면 load() 가 None → 3D 장면은 상자 모양 받침으로 대신한다.
외부 라이브러리 없이 xml.etree + numpy 만 쓴다 (pycollada·trimesh 가 이 PC 에 없음).
"""
import math
import os
import xml.etree.ElementTree as ET

import numpy as np

URDF_REL = "urdf/m0609.white.urdf"
HOME_DEG = [0.0, 0.0, 90.0, 0.0, 90.0, 0.0]      # 관절값이 없을 때 보여 줄 자세 (홈)


def _share_dirs():
    """dsr_description2 위치 후보: ROS 패키지 경로 → 이 PC 의 ws_dsr install → 소스."""
    out = []
    try:
        from ament_index_python.packages import get_package_share_directory
        out.append(get_package_share_directory("dsr_description2"))
    except Exception:
        pass
    home = os.path.expanduser("~")
    for ws in ("ws_cobot_pjt/c-1/ws_dsr", "ws_cobot_pjt/ws_dsr"):
        out.append(os.path.join(home, ws, "install/dsr_description2/share/dsr_description2"))
        out.append(os.path.join(home, ws, "src/doosan-robot2/dsr_description2"))
    return out


def _rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _tf(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    m = np.eye(4)
    m[:3, :3] = _rpy(*rpy)
    m[:3, 3] = xyz
    return m


def _axis_rot(axis, q):
    """축 axis 둘레로 q [rad] 회전 (로드리게스)."""
    a = np.asarray(axis, float)
    a = a / (np.linalg.norm(a) or 1.0)
    k = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
    m = np.eye(4)
    m[:3, :3] = np.eye(3) + math.sin(q) * k + (1 - math.cos(q)) * k @ k
    return m


def _floats(s):
    return [float(v) for v in (s or "").split()]


def load_dae(path):
    """COLLADA → (꼭짓점 Nx3, 삼각형 Mx3). 장면 노드의 변환 행렬까지 적용 (단위는 파일 그대로)."""
    root = ET.parse(path).getroot()
    ns = {"c": root.tag.split("}")[0].strip("{")}
    node_mat = {}                                             # geometry id → 노드 4x4
    for node in root.iter("{%s}node" % ns["c"]):
        ig = node.find("c:instance_geometry", ns)
        mat = node.find("c:matrix", ns)
        if ig is not None:
            m = np.array(_floats(mat.text)).reshape(4, 4) if mat is not None else np.eye(4)
            node_mat[ig.get("url").lstrip("#")] = m
    verts, faces, base = [], [], 0
    for geo in root.iter("{%s}geometry" % ns["c"]):
        mesh = geo.find("c:mesh", ns)
        if mesh is None:
            continue
        srcs = {s.get("id"): np.array(_floats(s.find("c:float_array", ns).text))
                for s in mesh.findall("c:source", ns) if s.find("c:float_array", ns) is not None}
        vin = mesh.find("c:vertices/c:input[@semantic='POSITION']", ns)
        pos = srcs[vin.get("source").lstrip("#")].reshape(-1, 3)
        m = node_mat.get(geo.get("id"), np.eye(4))
        pos = (np.c_[pos, np.ones(len(pos))] @ m.T)[:, :3]
        for tri in mesh.findall("c:triangles", ns):
            stride = max(int(i.get("offset", 0)) for i in tri.findall("c:input", ns)) + 1
            voff = int(tri.find("c:input[@semantic='VERTEX']", ns).get("offset", 0))
            p = np.array(_floats(tri.find("c:p", ns).text), dtype=np.int64).reshape(-1, stride)[:, voff]
            faces.append(p.reshape(-1, 3) + base)
        verts.append(pos)
        base += len(pos)
    if not verts:
        return None
    return np.vstack(verts).astype(np.float32), np.vstack(faces).astype(np.int32)


class M0609:
    """URDF 의 관절 사슬 + 링크 메시. links = [(링크 이름, [(꼭짓점, 삼각형, 메시 원점 4x4 x 크기), ...])]."""

    def __init__(self, share):
        root = ET.parse(os.path.join(share, URDF_REL)).getroot()
        self.joints = []                                      # (부모, 자식, 원점 4x4, 축) base 부터 순서대로
        for j in root.findall("joint"):
            if j.get("type") not in ("revolute", "continuous"):
                continue
            o = j.find("origin")
            xyz = _floats(o.get("xyz")) if o is not None else [0, 0, 0]
            rpy = _floats(o.get("rpy")) if o is not None and o.get("rpy") else [0, 0, 0]
            ax = j.find("axis")
            self.joints.append((j.find("parent").get("link"), j.find("child").get("link"), _tf(xyz, rpy),
                                _floats(ax.get("xyz")) if ax is not None else [0, 0, 1]))
        self.links = []
        for lk in root.findall("link"):
            parts = []
            for vis in lk.findall("visual"):
                mesh = vis.find("geometry/mesh")
                if mesh is None:
                    continue
                fn = mesh.get("filename").replace("package://dsr_description2/", "")
                data = load_dae(os.path.join(share, fn))
                if data is None:
                    continue
                sc = _floats(mesh.get("scale")) or [1, 1, 1]
                o = vis.find("origin")
                org = _tf(_floats(o.get("xyz")) if o is not None and o.get("xyz") else [0, 0, 0],
                          _floats(o.get("rpy")) if o is not None and o.get("rpy") else [0, 0, 0])
                parts.append((data[0], data[1], org @ np.diag(sc + [1.0])))
            if parts:
                self.links.append((lk.get("name"), parts))

    def fk(self, q_deg):
        """관절 [deg] → {링크 이름: base_link 기준 4x4 [m]}."""
        out = {"base_link": np.eye(4)}
        for k, (parent, child, org, ax) in enumerate(self.joints):
            q = math.radians(q_deg[k]) if k < len(q_deg) else 0.0
            out[child] = out.get(parent, np.eye(4)) @ org @ _axis_rot(ax, q)
        return out

    @property
    def flange(self):
        return self.joints[-1][1] if self.joints else "base_link"


_CACHE = {}


def load():
    """M0609 모델 (한 번만 읽음). 못 찾으면 None."""
    if "m" not in _CACHE:
        _CACHE["m"] = None
        for d in _share_dirs():
            if os.path.isfile(os.path.join(d, URDF_REL)):
                try:
                    _CACHE["m"] = M0609(d)
                    break
                except Exception:
                    continue
    return _CACHE["m"]


# ------------------------------------------------------------------ RG2 그리퍼 (12-14 추가)
# OnRobot onrobot_rg_description 의 meshes/rg2/visual/*.stl (m 단위) 을 읽기만 함.
# 관절 사슬은 수업 패키지 m0609_rg2_bringup/urdf (오타 고친 판) 과 같게 숫자로 옮김:
#   link_6 → tool0 (rpy π, -π/2, 0) → rg2 base_link (joint0 rpy π/2, 0, π/2, 브래킷 없는 판)
#   손가락은 finger_joint 0 rad (중간쯤 벌린 자세) 로 고정. HMI 는 그리퍼 벌림 값을 받지 않으므로.
RG2_PARTS = ("base_link", "outer_knuckle", "inner_knuckle", "inner_finger")


def _rg2_dirs():
    out = []
    try:
        from ament_index_python.packages import get_package_share_directory
        out.append(get_package_share_directory("onrobot_rg_description"))
    except Exception:
        pass
    home = os.path.expanduser("~")
    for ws in ("ws_cobot_pjt/c-1/ws_dsr", "ws_cobot_pjt/ws_dsr"):
        out.append(os.path.join(home, ws, "install/onrobot_rg_description/share/onrobot_rg_description"))
        out.append(os.path.join(home, ws, "src/onrobot-ros2/onrobot_rg_description"))
    return out


def load_stl(path):
    """바이너리 STL → (꼭짓점 Nx3, 삼각형 Mx3)."""
    b = open(path, "rb").read()
    n = int(np.frombuffer(b[80:84], "<u4")[0])
    a = np.frombuffer(b[84:84 + n * 50], dtype=np.dtype([("n", "<f4", 3), ("v", "<f4", (3, 3)), ("a", "<u2")]))
    v = a["v"].reshape(-1, 3).astype(np.float32)
    return v, np.arange(len(v), dtype=np.int32).reshape(-1, 3)


def cad_stl(name):
    """파트1 CAD STL (share/paving_hmi/cad/<name>.stl) → (꼭짓점 Nx3 mm, 삼각형) 또는 None. (12-15)
    rg2_scraper_v5: 원점 = 날끝 가운데, X 두께(당김), Y 날 폭 75, Z 위(손잡이) 69.
    rg2_scraper_stand_v1: 원점 = 밑판 밑면 가운데, X 당김, Y 날 폭 94, Z 위 35. 날끝은 받침 밑면 위 7.5."""
    try:
        from ament_index_python.packages import get_package_share_directory
        path = os.path.join(get_package_share_directory("paving_hmi"), "cad", name + ".stl")
    except Exception:
        path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "resource", "cad", name + ".stl")
    if not os.path.isfile(path):
        return None
    try:
        return load_stl(path)
    except Exception:
        return None


def _rx(q):
    return _tf((0, 0, 0), (q, 0, 0))


class RG2:
    """parts = [(꼭짓점, 삼각형, 색 이름 'body'|'finger', 플랜지(link_6) 기준 4x4)]. tip = 손가락 끝까지 거리 [m].
    tfs(q) = 손가락 관절 q [rad] 일 때 parts 순서대로 4x4 (12-15: 그리퍼 열고 닫기 그림. finger_joint 범위 -0.5585~0.7854)."""

    Q_OPEN, Q_CLOSED = 0.0, 0.75     # 벌림 / 다묾 (그림용, 실제 폭 대응은 대략)

    def __init__(self, share, q=0.0):
        mesh = {p: load_stl(os.path.join(share, "meshes/rg2/visual", p + ".stl")) for p in RG2_PARTS}
        self.base = _tf((0, 0, 0), (math.pi, -math.pi / 2, 0)) @ _tf((0, 0, 0), (math.pi / 2, 0, math.pi / 2))
        kinds = [("base_link", "body")] + [("outer_knuckle", "body"), ("inner_knuckle", "body"), ("inner_finger", "finger")] * 2
        self.parts = [(*mesh[m], kind, tf) for (m, kind), tf in zip(kinds, self.tfs(q))]
        self.tip = 0.163974 + 0.0528

    def tfs(self, q):
        base = self.base
        out = [base]
        for reflect in (1.0, -1.0):                  # 왼쪽(+1) / 오른쪽(-1) 손가락
            outer = base @ _tf((0, -reflect * 0.017178, 0.125797), (0, 0, 0 if reflect > 0 else math.pi)) @ _rx(-q)
            inner_k = base @ _tf((0, -reflect * 0.007678, 0.142297), (0, 0, (reflect - 1) * math.pi / 2)) @ _rx(-q)
            finger = outer @ _tf((0, -(0.056770 - 0.017178), 0.163974 - 0.125797)) @ _rx(q)
            out += [outer, inner_k, finger]
        return out


def load_rg2():
    """RG2 (한 번만 읽음). 못 찾으면 None → 3D 장면은 상자 3개 그리퍼로 대신."""
    if "rg2" not in _CACHE:
        _CACHE["rg2"] = None
        for d in _rg2_dirs():
            if os.path.isfile(os.path.join(d, "meshes/rg2/visual/base_link.stl")):
                try:
                    _CACHE["rg2"] = RG2(d)
                    break
                except Exception:
                    continue
    return _CACHE["rg2"]
