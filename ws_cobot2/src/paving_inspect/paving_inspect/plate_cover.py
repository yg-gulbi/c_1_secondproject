"""다짐판을 경계석·벽·옆 블록에 붙여 가며 인도 폭 전체를 빠짐없이 다지는 동작 순서 (12-30 사용자). ROS 없음. 길이 mm.

전에는 판(76)을 인도(78~80) 가운데에만 대서 양쪽 경계석 옆 1~2 mm 가 안 다져졌다. 이제 X 자리마다 두 번 댄다:
  1번 (near): 카메라 쪽 경계석에 붙임.  2번 (far): Y 로만 옮겨 반대쪽 경계석에 붙임 (판을 돌리지 않음, 12-30 사용자).
  줄 양 끝 자리는 X 도 벽·옆 블록에 붙인다.
자리마다 높은 곳(view_mm)에서 찍어 Y 와 먼 쪽 X 끝을 맞추고, 낮은 곳(low_mm)으로 곧게 내려가 다시 찍어 카메라 쪽 X 끝을 맞추고
카메라 쪽 경계석 틈을 한 번 더 본 뒤 다진다 (어느 높이에서 무엇이 보이는지는 plate_edge.py). 맞출 때마다 찍어서 틈이 목표에 들 때까지 되풀이한다.
옮기는 양은 사진의 틈에서 구하므로 카메라-로봇 차이와 판을 쥔 자리의 오차가 들어가지 않는다.
카메라가 보지 못하는 쪽은 사진에서 잰 인도 폭으로 계산하고, 그것도 없으면 전처럼 정해 둔 자리에서 다진다 (로그와 기록에 남김).
두드리는 동안에는 찍지 않는다 (로봇이 움직이는 중에는 사진을 못 씀). 그동안은 1차와 같은 "높게 닿으면 걸림" 힘 확인이 지킨다.
"""
import time

from . import plate_edge as PE


class EdgeAbort(RuntimeError):
    pass


def _ends(k, n, sx):
    """k 번째 자리에서 맞출 X 끝: (카메라 쪽 끝을 맞춤, 먼 쪽 끝을 맞춤). 한 자리뿐이면 양 끝을 함께 맞출 수 없어 맞추지 않음."""
    if n == 1:
        return False, False
    lo, hi = k == 0, k == n - 1
    return (lo, hi) if sx < 0 else (hi, lo)


def _gap(r):
    return r.get('gap') if r.get('status') in (PE.OK, PE.TOUCH) else None


def _fix(r, s, target, back):
    """그 틈을 target 으로 만들려면 판을 s 방향(바깥 쪽)으로 얼마나 옮길지. 모르면 None."""
    if r.get('status') == PE.TOUCH:
        return -s * (target + back)
    g = _gap(r)
    return None if g is None else s * (g - target)


def compact(m):
    """기록용: 네 군데의 상태와 틈만."""
    out = {k: {q: m[k].get(q) for q in ('status', 'gap', 'edge', 'plate', 'plate_seen', 'why') if m[k].get(q) is not None} for k in PE.EDGES}
    out.update(sx=m['sx'], sy=m['sy'], **({'width': m['width']} if 'width' in m else {}))
    return out


def cover(robot, see, xs, y0, orient, zero, ecfg, nominal, offset, tamp_at, log, rec, dry_run=False, sleep=time.sleep, end='end'):
    """xs: 판 가운데 X 자리들 (로봇, 작은 것부터). y0: 판을 대던 Y (로봇). zero: 판 바닥이 블록 윗면일 때 TCP Z.
    see(tag) → (깊이 목록, K, BASE→카메라). nominal: plate_edge.measure 의 대략 자리 (카메라 좌표). offset: 로봇 = 카메라 + offset.
    tamp_at(x, y, out): 지금 자리 위에서 판을 내려 다지고 out 에 결과를 채움 (끝나면 어디 있어도 됨).
    rec: 기록 dict ('edge' 목록과 자리별 'spots'). end: X 끝의 틈 목표 (target_mm 의 end 벽, block 옆 블록).
    판이 정해 둔 범위를 넘게 옮겨져야 하면 EdgeAbort."""
    c, mcfg = ecfg, ecfg['measure']
    t_y, t_x, tol, back = c['target_mm']['curb'], c['target_mm'][end], c['tol_mm'], c['back_mm']
    hi_z, lo_z = zero + c['view_mm'], zero + c['low_mm']
    v, a = c['move']['vel'], c['move']['acc']
    plate_w = mcfg['plate']['size_mm'][1]
    widths, grip, trail = [], [0.0, 0.0], rec.setdefault('edge', [])
    spots = rec.setdefault('spots', [])
    ox, oy = offset

    def go(x, y, z):
        robot.movel([x, y, z, *orient], v, a)
        if c.get('settle_s'):
            sleep(c['settle_s'])

    def look(x, y, z, tag):
        depths, K, T = see(tag)
        m = PE.measure(depths, K, T, (x - ox, y - oy, z), nominal, mcfg, grip)
        n = m['y_near']
        if n.get('plate_seen') and n.get('status') == PE.OK:        # 판을 쥔 자리를 배워 두고 판이 안 보일 때 씀
            grip[1] = round(n['plate'] - (y - oy) - m['sy'] * plate_w / 2, 2)
        if 'width' in m:
            widths.append((x, m['width']))
        log.info(f'  [{tag}] {PE.line(m)}')
        return m

    def width_at(x, sx):
        """가장 가까운 X 에서 잰 인도 폭. 아직 없으면 반대쪽 경계석이 보이는 X 로 높이 떠서 옮겨 한 번 찍고 돌아온다."""
        if not widths:
            walls = nominal.get('walls') or nominal.get('x') or (None, None)
            far = mcfg['bands']['far_x'][1] + 3.0
            if None not in walls:
                lo, hi = min(walls) + ox, max(walls) + ox
                xw = max(x, lo + far) if sx < 0 else min(x, hi - far)
                if abs(xw - x) > 1.0 and lo + far <= xw <= hi - far:
                    here = robot.current_pos()
                    go(xw, here[1], hi_z)
                    look(xw, here[1], hi_z, 'width')
                    go(*here[:3])
        if not widths:
            return None, '정해 둔 인도 폭'
        xw, w = min(widths, key=lambda q: abs(q[0] - x))
        return w, f'X {xw:.0f} 에서 잰 인도 폭'

    for k, x_plan in enumerate(xs):
        y, x = y0, x_plan
        for pass_ in ('near', 'far'):
            out = {'spot': k + 1, 'pass': pass_}
            spots.append(out)
            go(x, y, hi_z)
            m, how = None, 'fixed'
            for i in range(c['tries']):                     # 높은 곳: Y 와 먼 쪽 X 끝
                m = look(x, y, hi_z, f's{k + 1}_{pass_}_hi{i}')
                sx, sy = m['sx'], m['sy']
                dy, how = None, 'fixed'
                if pass_ == 'near':
                    dy = _fix(m['y_near'], sy, t_y, back)
                    how = 'camera' if dy is not None else how
                else:
                    dy = _fix(m['y_far'], -sy, t_y, back)
                    if dy is not None:
                        how = 'camera'
                    elif _gap(m['y_near']) is not None:     # 반대쪽 경계석이 안 보이면 잰 인도 폭으로
                        w, src = width_at(x, sx)
                        w = w if w is not None else abs(nominal['y'][1] - nominal['y'][0]) - c['fallback_extra_mm']
                        far = w - plate_w - m['y_near']['gap'] - mcfg['face_mm']
                        dy, how = -sy * (far - t_y), f'width ({src} {w:.1f})'
                _, fix_far = _ends(k, len(xs), sx)
                dx = _fix(m['x_far'], -sx, t_x, back) if fix_far else None
                moves = [q for q in (dx, dy) if q is not None]
                trail.append({'spot': k + 1, 'pass': pass_, 'stage': 'hi', 'try': i, 'tcp': [round(x, 2), round(y, 2), round(hi_z, 2)],
                              'measure': compact(m), 'move': [dx, dy], 'how': how})
                if not moves or max(abs(q) for q in moves) <= tol:
                    break
                x += max(-c['max_step_mm'], min(c['max_step_mm'], dx or 0.0))
                y += max(-c['max_step_mm'], min(c['max_step_mm'], dy or 0.0))
                _limits(x, y, x_plan, y0, c)
                go(x, y, hi_z)
            if pass_ == 'far' and how == 'fixed':
                log.warn(f'  {k + 1}번 자리: 어느 경계석도 안 보여 두 번째(반대쪽)는 건너뜀')
                out.update(skipped='경계석이 안 보임')
                continue
            go(x, y, lo_z)
            for i in range(c['tries']):                     # 낮은 곳: 카메라 쪽 X 끝, 카메라 쪽 경계석 다시 확인
                m = look(x, y, lo_z, f's{k + 1}_{pass_}_lo{i}')
                sx, sy = m['sx'], m['sy']
                fix_cam, _ = _ends(k, len(xs), sx)
                dx = _fix(m['x_cam'], sx, t_x, back) if fix_cam else None
                g = _gap(m['y_near'])
                dy = None
                if m['y_near'].get('status') == PE.TOUCH or (g is not None and (g < c['min_gap_mm'] or (pass_ == 'near' and abs(g - t_y) > tol))):
                    dy = _fix(m['y_near'], sy, t_y, back)
                moves = [q for q in (dx, dy) if q is not None]
                trail.append({'spot': k + 1, 'pass': pass_, 'stage': 'lo', 'try': i, 'tcp': [round(x, 2), round(y, 2), round(lo_z, 2)],
                              'measure': compact(m), 'move': [dx, dy]})
                if not moves or max(abs(q) for q in moves) <= tol:
                    break
                x += max(-c['max_step_mm'], min(c['max_step_mm'], dx or 0.0))
                y += max(-c['max_step_mm'], min(c['max_step_mm'], dy or 0.0))
                _limits(x, y, x_plan, y0, c)
                go(x, y, lo_z)
            out.update(xy=[round(x, 2), round(y, 2)], how=how, gaps={q: _gap(m[q]) for q in PE.EDGES})
            log.info(f"  {k + 1}번 자리 {'카메라 쪽' if pass_ == 'near' else '반대쪽'}: X {x:.1f}, Y {y:.1f} ({how})")
            if dry_run:
                sleep(c['hover_s'])
            else:
                tamp_at(x, y, out)
            go(x, y, hi_z)
    return rec


def _limits(x, y, x_plan, y0, c):
    if abs(y - y0) > c['y_limit_mm'] or abs(x - x_plan) > c['x_limit_mm']:
        raise EdgeAbort(f'카메라로 맞추다 판이 정한 자리에서 X {x - x_plan:+.1f}, Y {y - y0:+.1f} mm 옮겨짐 '
                        f"(한계 X {c['x_limit_mm']}, Y {c['y_limit_mm']}): 경계석을 잘못 봤을 수 있어 멈춤")
