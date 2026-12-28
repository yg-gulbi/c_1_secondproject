"""07-2 빈 자리를 찍은 뒤 다음에 할 일을 정한다. 계산만. ROS 없음. 길이 mm.

next_step 이 돌려주는 action:
  SCRAPE  스크래퍼로 밀기 (미는 순서는 plan 에)
  TAMP    다짐판 차례: 기준에 들었거나, 더 밀어도 나아지지 않고 남은 높이 차가 다짐판에 맡길 만함
  SUPPLY  자갈 보충          REMOVE  자갈 덜어내기
  STOP    사람이 볼 것
"""
from .repair_scrap import badness

NAMES = {'SCRAPE': '스크래퍼로 밀기', 'TAMP': '다짐판 차례', 'SUPPLY': '자갈 보충', 'REMOVE': '자갈 덜어내기', 'STOP': '멈추고 사람이 확인'}
KEYS = ('flat_mm', 'high_mm', 'low_mm')


def score(r, accept):
    """기준에 대한 비율 중 가장 큰 것. 1 이하면 합격. r: {flat_mm, high_mm, low_mm}"""
    return badness([r[k] for k in KEYS], accept)


def trust(past, accept, first):
    """계산한 만큼 실제로 나아진 비율 (0~1). 바로 앞의 밀기에서 구하고, 아직 안 밀었으면 first."""
    if not past:
        return first
    before, expected, after = (score(past[-1][k], accept) for k in ('before', 'expected', 'after'))
    return min(1.0, max(0.0, (before - after) / (before - expected))) if before > expected else 0.0


def next_step(view, make_plan, past, cfg, accept):
    """view: see_bed 의 결과. make_plan(): 미는 계획 또는 None (필요할 때만 부른다). past: 이번에 이미 민 것들 [{before, expected, after}].
    반환 {action, why, plan, ...}"""
    j, now, off = cfg['judge'], view['before'], view['mean_off_mm']

    def step(action, why, plan=None, **more):
        return {'action': action, 'why': why, 'plan': plan, 'passes': len(past), **more}
    if view['short']:
        return step('STOP', f"빈 자리가 뺀 블록들보다 {view['short_mm']:.0f} mm 짧음. 이웃 블록이 밀려 들어왔는지 볼 것")
    if view.get('moved_mm', 0.0) > j['moved_mm']:
        return step('STOP', f"밀기 전보다 빈 자리의 가장자리가 {view['moved_mm']:.0f} mm 옮겨짐. 이웃 블록이 움직였는지 볼 것")
    if abs(off) > j['volume_mm']:
        ml = abs(off) * view['gap_size_mm'][0] * view['gap_size_mm'][1] / 1000
        return step('SUPPLY' if off < 0 else 'REMOVE', f"평균 높이가 목표보다 {off:+.1f} mm, 약 {ml:.0f} mL " + ('모자람' if off < 0 else '남음'), ml=round(ml, 1))
    s = score(now, accept)
    if s <= 1.0:
        return step('TAMP', '고르기 기준에 듦')
    if len(past) >= j['passes_max']:
        why = f"정한 횟수({j['passes_max']}번)를 다 밀었음"
    else:
        plan, t = make_plan(), trust(past, accept, j['first_trust'])
        gain = (s - score(plan['expected'], accept)) * t if plan else 0.0
        why = f"더 밀면 점수 {s:.2f} → {s - gain:.2f} (1 이하가 합격, 계산대로 될 비율 {t:.1f})"
        if gain >= j['gain_min']:
            return step('SCRAPE', why, plan, gain=round(gain, 2), trust=round(t, 2))
        why = f'{why}, 별로 나아지지 않음'
    over = [k for k in KEYS if now[k] > j['tamp'][k]]
    if over:
        return step('STOP', f'{why}. 다짐판에 맡기기에는 높이 차가 큼 ({", ".join(f"{k} {now[k]:.1f}" for k in over)})')
    return step('TAMP', f'{why}. 남은 높이 차는 다짐판에 맡길 만함')
