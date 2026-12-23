"""블록 설치 순서 (로봇과 분리). 한 개마다: 적재대 촬영(갯수·불량) -> 얕게 집기 -> 자리 위에서 놓기 -> 누르기.

높이는 모두 TCP 228 mm 기준이며 2026-12-23 실제로 12개를 놓을 때 쓴 값이다.
세로(V)는 이 방법으로 3개를 놓았다. 가로(H)는 옆 자리에 내려놓는 방법으로 9개를 놓았고, 이 방법은 처음이다.
"""
from paving_task.plan import YAW

K_TOP = 2.77                    # 다문 손끝이 윗면에 닿을 때 TCP Z - 윗면 Z (카메라)
THICK = 15.0
DEPTH = {"V": 6.0, "H": 20.3}   # 윗면에 닿는 높이에서 더 내려가는 깊이. 두 경우 모두 손끝은 윗면 아래 약 4 mm
OPEN = {"V": 45, "H": 95}       # 집기 전 벌리는 폭 [mm]
AFTER = {"V": 40, "H": 85}      # 놓을 때 벌리는 폭
HELD = {"V": (21, 29), "H": (71, 78)}
RELEASE = 32.5                  # 놓을 때 블록 밑면 Z (자갈 24, 옆 블록 윗면 39~41)
TOP = 39.0                      # 다 내려갔을 때 윗면 Z
Z_HIGH, Z_FAR, X_FAR = 275.0, 140.0, 560.0     # 먼 쪽은 높으면 팔이 다 펴짐
# 속도 [mm/s]. 블록 근처에서 힘을 재며 내려갈 때만 느리게
FAST, CARRY, DOWN, NEAR = 250, 180, 150, 60     # 빈손 이동, 블록 들고 이동, 바로 위까지 내려가기, 블록 옆에서 오르내리기
V_PICK, V_PLACE, V_PRESS = 15, 8, 3             # 집으러, 놓으러, 누르러 내려가기. 힘 값이 0.1 s 마다만 바뀌므로
                                                # 닿은 뒤 더 가는 거리는 약 속도 x 0.13 s (2 mm, 1 mm)
F_PRESS = 8                                     # 누르다 멈추는 힘 [N]. 8 mm/s, 12 N 일 때 실제로 15~46 N 까지 올라 안전 정지됨
HIGH = 5.0                      # 다 누른 뒤 윗면이 이만큼 넘게 높으면 덜 들어간 것 (정상 37.5~41.9 mm)


class Alarm(Exception):
    """작업자가 봐야 하는 문제. actions: stop 말고 고를 수 있는 것 (정지는 항상 가능)."""
    def __init__(self, code, msg, actions=(), **kw):
        super().__init__(msg)
        self.code, self.msg, self.actions, self.kw = code, msg, list(actions), kw


def travel_z(x):
    return Z_HIGH if x < X_FAR else Z_FAR


def closing(angle):
    """그리퍼가 닫히는 축의 각 (BASE X 기준) -> -90~90."""
    return (angle + 90) % 180 - 90


def judge(slots, inspect=None):
    """집을 칸 고르기. 반환 (칸 목록, 집을 칸 또는 None).
    12-23 chan (적재대 수량 담당 결정 "빨간 거 검출로 측정하는 게 말이 안 됨, 순수 뎁스로 / 알고리즘으로 짜서 할 거니까"):
      개수·위치는 paving_stock 순수 깊이 측정. 빨간 비율 판정은 뺌.
      불량은 따로 짜는 검사 알고리즘(YOLO 등)이 inspect(칸) → True/False/None 으로 주거나, 칸에 "defect" 를 넣어 줌.
      불량으로 확정된 칸만 안 집음. 검사가 아직 없으면(None) 개수로만 고름."""
    out = []
    for r in slots:
        d = inspect(r) if inspect else r.get("defect")
        r = dict(r, defect=d)
        r["usable"] = bool(r["ok"] and r["count"] and r.get("pick") and d is not True)
        out.append(r)
    good = [r for r in out if r["usable"]]
    return out, (max(good, key=lambda r: (r["count"], -r["slot"])) if good else None)


def scan(bot):
    slots, best = judge(bot.scan())
    bot.report_stock(slots)
    return slots, best


def pick(bot, slot, d):
    """집어서 이동 높이까지 올림. 반환: 놓을 때 TCP Z - 블록 밑면 Z."""
    x, y, z, a = slot["pick"]
    rot, top = closing(a - 90 if d == "V" else a), z + K_TOP
    bot.grip_start(OPEN[d])
    bot.go((x, y, Z_HIGH, rot), FAST)
    w = bot.grip(OPEN[d])
    if abs(w - OPEN[d]) > 9:
        raise Alarm("GRIP_FAIL", f"그리퍼가 {OPEN[d]} mm로 벌어지지 않음 ({w:.0f} mm)", ["retry"])
    bot.go((x, y, top + 6, rot), DOWN)
    if bot.lower((x, y, top - DEPTH[d], rot), limit=5, v=V_PICK):
        bot.go((x, y, Z_HIGH, rot), 40)
        raise Alarm("GRIP_FAIL", f"{slot['slot']}번 칸: 집으러 내려가다 닿음", ["retry"])
    w = bot.grip("close")
    lo, hi = HELD[d]
    if not lo < w < hi:
        bot.grip(OPEN[d])
        bot.go((x, y, Z_HIGH, rot), 40)
        raise Alarm("GRIP_FAIL", f"{slot['slot']}번 칸: 집기 실패 (폭 {w:.1f} mm)", ["retry"])
    bot.go((x, y, top + 12, rot), NEAR)
    bot.go((x, y, Z_HIGH, rot), CARRY)
    held(bot, d)
    return THICK + K_TOP - DEPTH[d]


def held(bot, d):
    lo, hi = HELD[d]
    if not lo < bot.width() < hi:
        raise Alarm("GRIP_FAIL", "옮기는 중 블록을 떨어뜨림. 떨어진 블록을 치운 뒤 [정지]하고 다시 시작하세요")


def drop(bot, x0, y0, z, rot, tries):
    """이미 놓은 블록에서 (dx, dy) 떨어진 곳으로 내려간 뒤, 옆으로 밀어 제자리(또는 닿는 곳)까지. 되면 True, bot.at 에 놓은 X, Y.
    바로 위에서 내리면 자리 오차 1~2 mm 만으로 밑면이 옆 블록 윗면에 걸린다 (2026-12-23 실제로 걸림)."""
    for dx, dy in tries:
        x, y = x0 + dx, y0 + dy
        bot.go((x, y, z + 12, rot), DOWN)
        if not bot.lower((x, y, z, rot), limit=4, v=V_PLACE):
            bot.lower((x0, y0, z, rot), limit=4, v=V_PLACE)     # 닿으면 거기서 멈춤 = 옆 블록에 붙음
            bot.at = bot.xy()
            return True
        bot.go((x, y, z + 12, rot), NEAR)
    return False


def place(bot, b, off):
    d, x0, y, zt = b["dir"], b["x"], b["y"], travel_z(b["x"])
    rot, z = YAW, RELEASE + off
    bot.go((x0, y, zt, rot), CARRY)
    held(bot, d)
    y0 = y
    # 먼저 놓은 블록은 -X 쪽, 가로 묶음 안에서는 +Y 쪽에 있음. 마지막 자리는 +X 벽 때문에 덜 비킴
    side = {0: 0.0, 1: -1.5, 2: -1.0}[b.get("row", 0)]
    tries = [(dx, side) for dx in ((1.5, 2.2, 0.8) if b.get("last") else (3.0, 4.0, 2.0))]
    if d == "V":
        tries += [(tries[0][0], 0.7), (tries[0][0], -0.7)]
    while not drop(bot, x0, y0, z, rot, tries):
        bot.go((x0, y0, zt, rot), DOWN)
        bot.ask(Alarm("INSERT_FAIL", f"{len(tries)}번 모두 걸림. 블록을 든 채 위에서 기다림. 자리를 확인하고 [다시 시도], "
                      "또는 [정지] 후 블록을 받치고 그리퍼 열기", ["retry"]))
        held(bot, d)
    x, y = bot.at
    bot.grip(AFTER[d])
    bot.go((x, y, z + 22, rot), NEAR)
    bot.phase("누르기")
    w = bot.grip("close")
    if w > 5:
        raise Alarm("GRIP_FAIL", f"그리퍼가 다물어지지 않음 ({w:.1f} mm)")
    up = RELEASE + THICK + K_TOP + 5
    high = 0.0
    for k in (0, 22, -22):
        p = (x + (k if d == "H" else 0), y + (k if d == "V" else 0))
        bot.go((*p, up, rot), NEAR)
        bot.lower((*p, TOP + K_TOP - 1, rot), limit=F_PRESS, v=V_PRESS)
        high = max(high, bot.height() - K_TOP) if k else 0.0      # 양 끝을 누른 뒤의 윗면 높이
        bot.go((*p, up, rot), NEAR)
    bot.go((x, y, zt, rot), FAST)
    if high > TOP + HIGH:
        raise Alarm("INSERT_FAIL", f"블록이 덜 들어감 (윗면 {high:.0f} mm, 정상 {TOP:.0f}). 벽에 걸렸을 수 있음. "
                    "[정지] 후 그 블록을 빼고 다시 누르면 이 블록부터 놓음")


def install(bot, blocks, done):
    """blocks 를 차례로 놓음. done: 끝난 순서 번호 집합."""
    todo = [(k, b) for k, b in enumerate(blocks) if k not in done]
    if not todo:
        return
    bot.prepare([b for _, b in todo])
    for k, b in todo:
        if k in done:                                # prepare 가 이미 놓인 것으로 확인한 자리
            continue
        while True:
            bot.phase("집기", k)
            try:
                _, best = scan(bot)
                if best is None:
                    raise Alarm("NO_STOCK", "집을 수 있는 정상 블록이 없음. 불량을 치우거나 블록을 채운 뒤 [보충 후 재개]", ["refill"])
                off = pick(bot, best, b["dir"])
                break
            except Alarm as e:
                if not e.actions:
                    raise
                bot.ask(e)                       # 작업자가 고를 때까지 기다림. 정지하면 여기서 빠져나감
        bot.phase("내려놓기", k)
        place(bot, b, off)
        bot.placed(k)
    bot.finish()
