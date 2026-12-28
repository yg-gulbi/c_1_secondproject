"""적재대에 나란히 쌓은 3장을 한 번에 잡아 빈 곳에 내려놓는 시험 (12-28 사용자, 새 적재 방식의 첫 단계).

맨 위층이 한두 장뿐이면 (12-28 사용자) 그것만 도로로 옮기고 끝남: 붙어 있는 2장은 한 번에, 떨어져 있거나 1장이면 한 장씩 양 끝을 잡음.
다시 실행하면 그 아래 3장.

실행 (로봇이 움직임. HMI 를 끄고, 옆에서 비상정지를 누를 수 있게):
  ros2 run paving_task take_three --ros-args -p dry_run:=true     # 블록 30 mm 위, 도로 30 mm 위까지만 가서 자리 확인
  ros2 run paving_task take_three                                 # 3장 잡아서 도로에 놓기
  ros2 run paving_task take_three --ros-args -p put_back:=true    # 쥔 채 멈췄을 때 적재대 제자리에 내려놓기

적재대 자리는 정해져 있지 않음: 검은 판 전체에서 paving_stock.triple 이 찾음. 놓을 곳도 그때 사진에서 찾음: 판의 빈 곳 먼저
(paving_stock.free_spot), 손까지 들어갈 자리가 없으면 도로 (-p road:=true 면 늘 도로). 잡고 놓는 동작은 부분 보수에서 실물로 확인한
paving_inspect 의 run_lift, find_spot 을 그대로 씀. 기록: ~/c1_logs/take_three/ (json, 적재대·도로 사진 npz, 찾은 블록 그림 png).
"""
import copy
import glob
import json
import math
import os
import time

import numpy as np

from paving_inspect.plate_spot import K_TOP, color_shot, find_put, k4, plan_plate, plate_cfg
from paving_inspect.repair_lift import LiftAbort, run_lift, run_put_back, tool_rz
from paving_inspect.repair_place import PlaceError, find_spot, usual_face
from paving_inspect.rg2 import tip_rise
from paving_stock import triple as TR
from paving_stock.stock_depth import RACK_CAPTURE, RACK_TOP_MAX, median_depth, points_in_base

LOG_DIR = "~/c1_logs/take_three"
PAIR = {"width_mm": 49.0, "held_mm": [45.0, 53.0]}      # 붙은 2장을 물 때의 폭 (24.5 x 2). 나머지 (벌리는 폭, 힘, 무는 깊이) 는 3장과 같음
PAIR_SIZE = [75.0, 49.0]    # 도로에서 2장이 차지하는 크기 (인도 길이 방향, 폭 방향)
UNEVEN = 4.0                # 같이 잡는 블록의 윗면이 서로 이보다 다르면 잡지 않음
ROAD = ((395.0, 685.0), (-58.0, 88.0))      # 도로에서 블록을 찾는 범위 (repair_lift.yaml place 와 같음)
BUSY = ("paving_task", "paving_hmi", "block_place_stock")      # 이 프로그램과 같이 돌면 안 되는 노드


def for_count(cfg, n):
    """n 장을 잡을 때의 설정. 2장만 폭이 다름 (1장은 양 끝 75 mm 라 3장과 같은 폭)."""
    if n != 2:
        return cfg
    c = copy.deepcopy(cfg)
    c["grip"].update(PAIR)
    c["place"]["size_mm"]["D"] = PAIR_SIZE
    return c


def finger_top(P, valid, xy, across, side, cfg):
    """손가락 하나가 내려갈 자리에서 가장 높은 것의 BASE Z. 안 보이면 None. across: 손가락이 벌어지는 방향의 직각 [도], side ±1."""
    f, grip, t = cfg["finger"], cfg["grip"], math.radians(across)
    dx, dy = P[..., 0] - xy[0], P[..., 1] - xy[1]
    u, v = dx * math.cos(t) + dy * math.sin(t), side * (-dx * math.sin(t) + dy * math.cos(t))
    m = valid & (abs(u) < f["half_u_mm"] + 1) & (v > grip["width_mm"] / 2 + f["edge_skip_mm"]) & (v < grip["open_mm"] / 2 + f["thick_mm"] + 2)
    return float(np.percentile(P[..., 2][m], 98)) if m.sum() > 30 else None


def stack_line(s):
    """더미 하나를 알리는 글."""
    n = "모름 (더미 폭이 3장과 안 맞음)" if s["lines"] is None else f"{s['total']}장 (줄별 {', '.join(map(str, s['lines']))}층)"
    return f"적재대: 갯수 {n}, 맨 위층 {len(s['blocks'])}장, 윗면 {s['top_z']:.1f} mm"


def plan_take(bgr, depths, K, T, cfg):
    """적재대 사진 → (run_lift 가 쓰는 계획, 찾은 더미). 맨 위층이 3장이나 붙은 2장이면 한 번에 (폭 방향으로 뭄),
    아니면 첫 줄부터 한 장 (양 끝을 뭄). 못 하면 LiftAbort."""
    d = median_depth([np.asarray(q, np.float32) for q in depths])
    stacks = TR.find_stacks(bgr, d, k4(K), T)
    if not stacks:
        raise LiftAbort("검은 판에서 블록을 못 찾음")
    s = stacks[0]
    if s["top_z"] > RACK_TOP_MAX:
        raise LiftAbort(f"더미가 너무 높음 (윗면 {s['top_z']:.0f} mm, 한계 {RACK_TOP_MAX:.0f})")
    b, t = s["blocks"], math.radians(s["angle"])
    apart = abs(-(b[-1]["x"] - b[0]["x"]) * math.sin(t) + (b[-1]["y"] - b[0]["y"]) * math.cos(t))      # 첫 블록과 끝 블록의 폭 방향 거리
    side_by_side = len(b) == 3 or (len(b) == 2 and apart < 1.3 * TR.WID)
    use = b if side_by_side else b[:1]
    cfg = for_count(cfg, len(use))
    P, valid = points_in_base(d, k4(K), T), d > 0
    tops = {}
    for i, b in enumerate(use, 1):
        i = b.get("line", i)
        dx, dy = P[..., 0] - b["x"], P[..., 1] - b["y"]
        u, v = dx * math.cos(t) + dy * math.sin(t), -dx * math.sin(t) + dy * math.cos(t)
        z = P[..., 2][valid & (abs(u) < 10) & (abs(v) < 7)]              # 블록 가운데
        if len(z) < 100:
            raise LiftAbort(f"{i}번째 줄 블록 윗면이 안 보임")
        tops[i] = float(np.median(z))
    if max(tops.values()) - min(tops.values()) > UNEVEN:
        raise LiftAbort("같이 잡을 블록의 높이가 서로 다름 (" + ", ".join(f"{q:.1f}" for q in tops.values()) + " mm): 가지런히 놓고 다시")
    grip, p = cfg["grip"], cfg["pose"]
    mid = use[len(use) // 2]
    touch = mid.get("line", len(use) // 2 + 1)
    xy = np.mean([[b["x"], b["y"]] for b in use], 0)
    across = s["angle"] if side_by_side else s["angle"] + 90.0
    tip = min(tops.values()) - grip["bite_mm"]
    sides = {}
    for side in (-1, 1):
        q = finger_top(P, valid, xy, across, side, cfg)
        sides[str(side)] = None if q is None else round(q - tip, 1)
        if q is not None and q > tip - cfg["finger"]["clear_mm"]:
            raise LiftAbort(f"손가락이 내려갈 자리에 물건이 있음 (손끝보다 {q - tip:+.1f} mm). 더미 둘레를 비우고 다시")
    rx, ry = p["orient_xy"]
    return {"kind": {1: "V", 2: "D", 3: "H"}[len(use)], "cells": sorted(tops), "xy": [round(float(q), 2) for q in xy], "touch_cell": touch,
            "touch_xy": [round(mid["x"], 2), round(mid["y"], 2)], "dev_mm": {i: round(z - tops[touch], 2) for i, z in tops.items()},
            "top_z": round(tops[touch], 2), "touch_expect_z": round(tops[touch] + K_TOP, 2), "bite_mm": grip["bite_mm"], "sides": sides,
            "tcp_from_touch_mm": round(tip - tops[touch] - tip_rise(grip["width_mm"]), 2), "layers": s["layers"], "lines": s["lines"],
            "total": s["total"], "on_top": len(s["blocks"]), "angle": round(s["angle"], 1),
            "orient": [rx, ry, round(tool_rz(rx, across, p["rz_near"]), 2)]}, s


def plan_road(depths, K, T, frame, plan, T_rack, cfg, level):
    """도로 사진 → 놓을 자리와 높이 (repair_place.plan_place 와 같은 셈. 윗면 높이만 적재대 사진에서)."""
    spot, c, p = find_spot(depths, K, T, frame, plan["kind"], 540.0, cfg, level), cfg["place"], cfg["pose"]
    tx, ty = plan["touch_xy"]
    top = plan["top_z"] - float(usual_face(T_rack, level) @ np.array([tx, ty, 1.0]))      # 두 사진의 카메라 기울기 오차를 같은 식으로 뺌
    spot["road_from_top_mm"] = round(spot["road_mm"] - top, 2)
    spot["tcp_from_grip_mm"] = round(spot["road_mm"] - top + c["block_mm"] - min(plan["dev_mm"].values()), 2)
    spot["orient"] = [*p["orient_xy"], round(tool_rz(p["orient_xy"][0], p["yaw_deg"] + frame.yaw_deg, p["rz_near"]), 2)]
    return spot


def set_heights(cfg, plan):
    """더미 높이에 맞춰 옮기는 높이와 접촉 범위를 정한 설정."""
    c = plate_cfg(for_count(cfg, len(plan["cells"])), plan["top_z"])
    c["touch"].update(expect_z=plan["touch_expect_z"], cam_above_mm=12.0, cam_below_mm=6.0, cam_tol_mm=5.0)      # 높은 더미라 카메라 오차가 더 큼
    return c


def put_blocks(bgr, depths, K, T, spot):
    """내려놓은 묶음. 다음 단계에서 한 장씩 집을 자리. 못 찾으면 None."""
    d = median_depth([np.asarray(q, np.float32) for q in depths])
    if "place" in spot:                                     # 적재대 사진
        got = find_put(bgr, depths, K, T, spot)
        return got, [got] if got else []
    P = points_in_base(d, k4(K), T)
    m = (d > 0) & (P[..., 0] > ROAD[0][0]) & (P[..., 0] < ROAD[0][1]) & (P[..., 1] > ROAD[1][0]) & (P[..., 1] < ROAD[1][1])
    z = P[..., 2][m & (np.hypot(P[..., 0] - spot["xy"][0], P[..., 1] - spot["xy"][1]) > 65)]
    if len(z) < 1000:
        return None, []
    near = [g for g in TR.find_groups(bgr, d, k4(K), T, ROAD, float(np.median(z))) if g["ok"]]
    near.sort(key=lambda g: math.hypot(g["x"] - spot["xy"][0], g["y"] - spot["xy"][1]))
    return (near[0] if near and math.hypot(near[0]["x"] - spot["xy"][0], near[0]["y"] - spot["xy"][1]) < 25 else None), near


def last_held(d):
    files = [f for f in sorted(glob.glob(os.path.join(d, "take_*.json"))) if not f.endswith("_put_back.json")]
    if not files:
        raise ValueError(f"기록이 없음: {d}")
    with open(files[-1], encoding="utf-8") as f:
        rec = json.load(f)
    if not rec.get("holding") or "plan" not in rec:
        raise ValueError(f"마지막 실행이 블록을 쥔 채 끝나지 않음: {files[-1]}")
    return rec


def main(args=None):
    import cv2
    import rclpy
    import yaml
    from ament_index_python.packages import get_package_share_directory
    from paving_inspect.depth_step import view_pose
    from paving_inspect.depth_step_node import capture, go_home, load_hand_eye, scene, wait_camera
    from paving_inspect.repair_lift_node import go_look
    from paving_inspect.rg2 import Rg2
    from paving_inspect.tcp_check import check_tcp
    from rclpy.signals import SignalHandlerOptions
    rclpy.init(args=args, signal_handler_options=SignalHandlerOptions.NO)      # Ctrl+C 때 정지 명령을 보내야 함
    share = os.path.join(get_package_share_directory("paving_inspect"), "config")
    tmp = rclpy.create_node("take_three_param")
    dry_run, put_back, only_road = (bool(tmp.declare_parameter(k, False).value) for k in ("dry_run", "put_back", "road"))
    tmp.destroy_node()
    node = robot = base = None
    record = {"dry_run": dry_run}
    try:
        cfg, dcfg, insp = (yaml.safe_load(open(os.path.join(share, f), encoding="utf-8")) for f in ("repair_lift.yaml", "depth_step.yaml", "inspect.yaml"))
        r, cam, d = insp["robot"], dcfg["camera"], os.path.expanduser(LOG_DIR)
        old = last_held(d) if put_back else None
        node = rclpy.create_node("take_three", namespace=r["id"])
        log = node.get_logger()
        end = time.time() + 2.0
        while time.time() < end:                                # 다른 노드가 보일 때까지
            rclpy.spin_once(node, timeout_sec=0.1)
        busy = sorted(set(node.get_node_names()) & set(BUSY))
        if busy:
            raise ValueError(f"HMI 나 놓기 프로그램이 켜져 있음 ({', '.join(busy)}) → 끄고 다시")
        from paving_common.geometry import Workspace
        from paving_common.robot_io import RobotIO
        frame = scene(insp, "upper", [], "1", dcfg["layout"])[1]
        hand_eye, v = load_hand_eye(cam["hand_eye"]), dict(dcfg["view"], vel=cfg["move"]["vel"], acc=cfg["move"]["acc"])
        road_pose = view_pose([*cfg["place"]["view_xy"], dcfg["surface"]["expected_top_z"]], v["distance_mm"], v["tool_orient"], hand_eye)
        topic = wait_camera(node, cam)
        hand, (lo, hi) = Rg2(node), cfg["grip"]["held_mm"]
        w = hand.connect()
        if not put_back and (lo <= w <= hi or PAIR["held_mm"][0] <= w <= PAIR["held_mm"][1]):
            raise ValueError("그리퍼가 블록 폭으로 닫혀 있음: 쥐고 있으면 -p put_back:=true, 빈손이면 그리퍼를 벌리고 다시")
        ws = Workspace(**{k: tuple(q) if isinstance(q, list) else q for k, q in insp["workspace"].items()})
        robot = RobotIO(node, ws, r["id"], r["model"])
        robot.setup(r.get("tool_name", ""), r.get("tcp_name", ""), r.get("set_autonomous", True))
        os.makedirs(d, exist_ok=True)
        base = os.path.join(d, time.strftime("take_%Y%m%d_%H%M%S")) + ("_put_back" if put_back else "")

        def shoot(name):
            """지금 자리에서 (색, 깊이들, K, T)."""
            depths, K, T = capture(node, cam, r["id"], topic)[:3]
            bgr = color_shot(node)
            if bgr is None:
                raise LiftAbort("색 사진이 안 들어옴 → 카메라 확인")
            np.savez_compressed(f"{base}_{name}.npz", depths=np.stack(depths), K=K, T=T, bgr=bgr)
            return bgr, depths, K, T

        if put_back:
            check_tcp(robot, r)
            plan = record["plan"] = old["plan"]
            record["result"] = run_put_back(robot, hand, plan, set_heights(cfg, plan), log)
            log.info("적재대 제자리에 놓음")
        else:
            record["moves"], left = [], 1
            while left > 0:
                k = len(record["moves"]) + 1
                go_look(robot, r, v, list(RACK_CAPTURE))
                bgr, depths, K, T = shoot(f"rack{k}")
                plan, st = plan_take(bgr, depths, K, T, cfg)
                record.update(plan=plan, result={})                 # 멈추면 put_back 이 마지막 것을 씀
                record["moves"].append({"plan": plan, "result": record["result"]})
                cv2.imwrite(f"{base}_rack{k}.png", TR.draw(bgr, [st], k4(K), T))
                want = len(plan["cells"])
                left = 0 if dry_run else plan["on_top"] - want
                log.info(stack_line(st))
                log.info(f"집을 것: {', '.join(map(str, plan['cells']))}번 줄 {want}장{' 한 번에' if want > 1 else ''}, X {plan['xy'][0]:.1f}, Y {plan['xy'][1]:.1f}, 각도 {plan['angle']:.1f}°")
                if None in plan["sides"].values():
                    log.warn("손가락이 내려갈 자리 한쪽이 사진에 안 보임 → 더미 옆에 물건이 없는지 볼 것")
                if k == 1:
                    hand.ready(cfg["grip"]["force_steps"])          # 그리퍼가 닫힐 수 있어 블록에서 먼 곳에서
                use = set_heights(cfg, plan)
                spot = None if only_road else plan_plate(bgr, depths, K, T, plan, (st["x"], st["y"], st["angle"]), use)
                if spot is None:
                    robot.movel(road_pose, v["vel"], v["acc"])
                    time.sleep(v["settle_s"])
                    _, d2, K2, T2 = shoot(f"road{k}")
                    spot = plan_road(d2, K2, T2, frame, plan, T, use, dcfg["level"])
                where = spot.get("place", "도로")
                record["moves"][-1]["spot"] = spot
                log.info(f"놓을 자리: {where} X {spot['xy'][0]:.1f}, Y {spot['xy'][1]:.1f}" + ("" if where != "도로" or only_road else " (판에는 손까지 들어갈 빈 곳이 없음)"))
                run_lift(robot, hand, plan, use, insp["probe"], log, dry_run, out=record["result"], spot=spot)
                if dry_run:
                    break
                if record["result"].get("where") != "road":
                    log.warn(f"{where}에 못 놓고 더미에 되돌림: " + str(record["result"].get("road_error")))
                    break
                robot.movel(road_pose if where == "도로" else list(RACK_CAPTURE), v["vel"], v["acc"])
                time.sleep(v["settle_s"])
                bgr, depths, K, T = shoot(f"after{k}")
                got, seen = put_blocks(bgr, depths, K, T, spot)
                record["moves"][-1]["put_group"] = got
                cv2.imwrite(f"{base}_after{k}.png", TR.draw(bgr, seen, k4(K), T))
                n = got["count"] if got else 0
                if n != want:
                    log.warn(f"{where}에 놓았는데 사진에서 {n}장 보임 ({want}장이어야 함) → 눈으로 볼 것")
                    break
                log.info(f"{where}에 놓음. 사진에서도 {n}장" + (f". 맨 위층에 {left}장 더 있어 계속" if left else ""))
        go_home(robot, r)
    except KeyboardInterrupt:
        record["error"] = "Ctrl+C"
        print("Ctrl+C: 중단. 블록을 쥐고 있을 수 있음")
        if robot is not None:
            try:
                robot._move_stop()
            except Exception as e:  # noqa: BLE001
                print(f"정지 명령 실패: {e} → 비상정지 확인")
    except (LiftAbort, PlaceError) as e:
        record["error"], record["holding"] = str(e), getattr(e, "holding", False)
        print(f"중단: {e}")
        if record["holding"]:
            print("블록을 쥔 채 멈춰 있음 → 로봇을 옮기지 말고 -p put_back:=true 로 제자리에 놓기")
    except Exception as e:  # noqa: BLE001
        record["error"] = str(e)
        print(f"실패: {e}")
        if robot is not None:
            print("로봇은 그 자리에 있음. 블록을 쥐고 있는지, 펜던트에 알람이 있는지 확인")
    finally:
        if base is not None:
            with open(base + ".json", "w", encoding="utf-8") as f:
                json.dump(record, f, ensure_ascii=False, indent=1, default=float)
            print(f"기록 {base}.json")
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
