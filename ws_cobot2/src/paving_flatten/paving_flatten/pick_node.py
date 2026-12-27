"""받침에 걸린 스크래퍼를 카메라로 찾아 잡고, 3 cm 들어 올려 확인한 뒤 돌려놓는다 (docs/parts/flatten/pick-test.md).

pick_mode가 없으면 입력을 받거나 움직이지 않고 종료한다. 다음 모드는 질문 없이 움직인다.
  -p pick_mode:=approach  F7-1 손잡이 바로 위에서 다시 찍고 종료한다. 그리퍼는 작동하지 않는다.
  -p pick_mode:=cycle     F7-3 찾아서 한 번 잡고 들어 올린 뒤 반납하고 출발 위치로 돌아간다.
  -p pick_mode:=diagnostic  미리 비운 공간에서 수직 하강 후 정상 도착한 경우에만 출발 높이로 복귀한다.
  -p pick_mode:=recover  작업자가 현장과 복귀 경로를 점검한 직전 하강 힘 정지 기록을 checked_run으로 지정한다.
중단 시에는 스스로 움직이지 않는다. 직전 정지 기록은 10분간 유효하며 점검한 실행 번호로 한 번만 사용할 수 있다.
복귀는 5 mm/s, 하강 전 기준 15 N으로 그리퍼를 작동하지 않는다. 점검과 복귀 경로 확인은 작업자 책임이다.
진단은 카메라로 빈 공간을 판정하지 않는다. 현장에서 전 경로를 비우고 검증한 경우에만 air_path_clear를 명시한다.
시작 자세는 pick의 X, Y, 방향을 유지한 높이 182 mm다. 받침이나 스크래퍼가 있는 자리에서 진단하지 않는다.
descent_speed는 마지막 45 mm의 속도 (실수 5.0~10.0 mm/s). 진단 기본 5.0, 잡기 기본 10.0.
기존의 단계별 승인 방식은 pick_mode:=interactive로 명시할 때만 사용한다.
찾기만 하고 로봇을 움직이지 않으려면 pick_test 대신 find_scraper 를 실행한다. 파라미터는 같다.
find_scraper 에만 -p height_check:=true 를 주면 10장씩 3회 촬영하여 예상 잡기 높이를 height_check.json 에 기록한다.
"""
import fcntl
import hashlib
import json
import os
from pathlib import Path
import re
import stat
import time

import numpy as np
import rclpy
from dsr_msgs2 import srv

from . import grasp, stroke_node
from .camera_pick import NOT_YET, TOUCH, CameraPick, FindScraper, check_speed
from .gap_node import STILL
from .lower_node import LowerTest

RECOVERY_SECONDS = 600
RETURN_SPEED = 5.0


class PickTest(CameraPick):
    answer, agree = LowerTest.answer, LowerTest.agree

    def __init__(self):
        super().__init__("pick_test")
        self.interrupted = None
        self.root = Path(self.out).parent
        self.lock_fd = None
        self.returning = False

    def destroy_node(self):
        if self.lock_fd is not None:
            os.close(self.lock_fd)
            self.lock_fd = None
        return super().destroy_node()

    def controller(self):
        return dict(robot=self.robot, gripper=self.hand.srv_name, domain=self.context.get_domain_id())

    def lock_controller(self):
        """out 경로와 무관하게 같은 PC·계정·도메인에서 같은 로봇의 pick_test를 직렬화한다."""
        robot = self.resolve_service_name(f"{self.robot}/motion/move_line")
        key = hashlib.sha256(robot.encode()).hexdigest()[:16]
        path = f"/tmp/paving_flatten_{os.getuid()}_{self.context.get_domain_id()}_{key}.lock"
        self.lock_fd = os.open(path, os.O_RDWR | os.O_CREAT | os.O_NOFOLLOW, 0o600)
        info = os.fstat(self.lock_fd)
        if not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid() or info.st_nlink != 1:
            raise RuntimeError("로봇 실행 잠금 파일 오류")
        fcntl.flock(self.lock_fd, fcntl.LOCK_EX | fcntl.LOCK_NB)

    def save_start(self, pose):
        self.start = list(pose)
        with open(os.path.join(self.out, "start.json"), "x") as f:
            json.dump(dict(mode=self.mode, start=self.start, **self.controller()), f, allow_nan=False, indent=2)
        self.log(f"실제 출발 자세 저장 {self.start}")

    def run(self):
        mode = self.declare_parameter("pick_mode", "").value
        if not mode:
            raise ValueError("pick_mode 미지정. 이동 없이 종료. 접근만 하려면 approach, 잡기와 반납은 cycle을 명시할 것")
        if mode not in ("interactive", "approach", "cycle", "diagnostic", "recover"):
            raise ValueError(f"알 수 없는 pick_mode={mode!r}")
        self.mode = mode
        self.lock_controller()
        diagnostic = mode == "diagnostic"
        speed = check_speed(self.declare_parameter("descent_speed", 5.0 if diagnostic else 10.0).value)
        clear = self.declare_parameter("air_path_clear", False).value
        checked = self.declare_parameter("checked_run", "").value
        if mode == "recover":
            self.log(f"pick_mode=recover 복귀 속도 {RETURN_SPEED} mm/s")
        else:
            self.log(f"pick_mode={mode} descent_speed={speed} mm/s air_path_clear={clear}")
        if clear != diagnostic:
            raise ValueError("빈 경로 확인 air_path_clear=true와 diagnostic은 함께 지정해야 함")
        if bool(checked) != (mode == "recover"):
            raise ValueError("점검한 실행 번호 checked_run과 recover는 함께 지정해야 함")
        if mode == "recover":
            return self.recover(checked)
        os.ftruncate(self.lock_fd, 0)  # 새 시험은 직전 복귀 기록을 무효화한다.
        if diagnostic:
            return self.diagnose_descent(speed)
        interactive = mode == "interactive"
        view = self.check()
        self.save_start(view)
        first = self.search("far", last=False)
        if not first["found"]:
            raise RuntimeError(f"스크래퍼를 찾지 못해 움직이지 않음. {first['reason']}")
        if interactive and not self.agree(f"file://{first['picture']} 에서 초록 네모가 손잡이에 걸쳐 있으면 바로 위로 감 (5 mm 쯤 어긋나 보일 수 있음). 비상정지에 손을 둘 것"):
            return self.log("작업자가 승인하지 않음. 로봇은 움직이지 않음")
        if not interactive and max(stroke_node.gap(self.check(), view)) > 1:
            raise RuntimeError("스크래퍼를 찾는 동안 로봇 자세가 달라져 움직이지 않음")
        near = self.above(first["pose"], "near")
        self.overhead = [*first["pose"][:2], stroke_node.TRAVEL, *first["pose"][3:]]
        if mode == "approach":
            return self.log(f"F7-1 접근 완료. 잡지 않고 스크래퍼 위에서 종료. 그림 {near['picture']}")
        if interactive and not self.agree(f"file://{near['picture']} 에서 초록 네모가 손잡이 윗면의 네 변에 맞으면 내려가 잡음. 원래 자리에서 {np.round(near['moved_mm'], 1).tolist()} mm, {near['turned_deg']:+.1f}도"):
            return self.log("작업자가 승인하지 않음. 스크래퍼 위에 멈춰 있음")
        if mode == "cycle" and max(stroke_node.gap(self.check(high=False), near["tcp"])) > 1:
            raise RuntimeError("근접 촬영 후 로봇 자세가 달라져 잡지 않고 멈춤")
        width, lifted = self.grab(near["pose"], descent_speed=speed)
        with open(os.path.join(self.out, "result.json"), "w") as f:
            json.dump({"far": first, "near": near, "width": width, "width_lifted": lifted}, f, ensure_ascii=False, indent=1)
        self.log(f"잡기 통과. 폭 {width:.1f} mm, 들어 올린 뒤 {lifted:.1f} mm")
        if interactive and not self.agree("스크래퍼를 받침에 돌려놓음"):
            return self.log("스크래퍼를 쥔 채 끝냄")
        if mode == "cycle":
            self.check(holding=True, high=False)
        self.put()
        self.stage = "복귀"
        self.go(self.start)

    def state(self):
        pose, force = super().state()
        if len(pose) != 6 or force.shape != (3,) or not np.isfinite([*pose, *force]).all():
            raise RuntimeError("자세 또는 3축 힘 데이터 오류")
        if self.returning and (self.width is None or not 45.0 <= self.width <= 50.0):
            raise RuntimeError("복귀 중 그리퍼 열림 확인 실패")
        return pose, force

    def check_air_pose(self, expected=None, *, high):
        """빈 경로 진단과 복귀 직전의 대기 상태와 열린 폭을 확인한다."""
        self.width = None  # 각 구간 직전에 새 그리퍼 신호를 받는다.
        actual = self.check(high=high)
        if self.ask(srv.CheckMotion, "motion/check_motion").status != 0:
            raise RuntimeError("로봇이 정지해 있지 않음")
        if expected is not None and max(stroke_node.gap(actual, expected)) > 1.0:
            raise RuntimeError("복귀 또는 공중 진단 자세가 기준에서 1 mm 또는 1도 넘게 벗어남")
        if not 45.0 <= self.width <= 50.0:
            raise RuntimeError("복귀와 공중 진단은 그리퍼가 45~50 mm 열린 상태에서만 가능")
        return actual

    def arrive(self, pose, rest, limit, *, near=1.0, stop=None):
        try:
            return super().arrive(pose, rest, limit, near=near, stop=stop)
        except stroke_node.Touch:
            # 이동 전 검사, 그리퍼 닫기 이후, 복귀 중의 중단은 대상에서 제외한다.
            if stop == TOUCH and ((self.mode == "cycle" and self.stage == "잡기") or
                                  (self.mode == "diagnostic" and self.stage in ("공중 진단 준비", "공중 진단 하강"))):
                self.interrupted = (pose, rest)
            raise

    def joints(self):
        values = list(self.ask(srv.GetCurrentPosj, "aux_control/get_current_posj").pos)
        if len(values) != 6 or not np.isfinite(values).all():
            raise RuntimeError("정지 관절각 오류")
        return values

    def stopped_pose(self, expected=None):
        """정지 명령 응답과 실제 정지를 구분한다. 제어기 갱신 간격을 두고 확인한다."""
        first = self.check_air_pose(expected, high=False)
        time.sleep(0.2)
        actual = self.check_air_pose(expected, high=False)
        if max(stroke_node.gap(first, actual)) > 0.1:
            raise RuntimeError("정지 자세가 안정되지 않음")
        return actual

    def record_stop(self):
        """MoveStop 성공 뒤에만 호출한다. 여기서는 조회와 기록만 한다."""
        if self.interrupted is None:
            return
        target, rest = self.interrupted
        stopped = self.stopped_pose()
        upper = self.start[2] if self.stage == "공중 진단 준비" else target[2] + NOT_YET
        aligned = [*target[:2], stopped[2], *target[3:]]
        if not target[2] <= stopped[2] < upper or max(stroke_node.gap(stopped, aligned)) > 1:
            raise RuntimeError("정지 자세가 하강 경로를 벗어남")
        record = dict(run=self.out, time=time.time(), mode=self.mode, stage=self.stage, **self.controller(),
                      start=self.start, overhead=self.overhead if self.mode == "cycle" else None,
                      stopped=stopped, joints=self.joints(), width=self.width, rest=rest.tolist())
        raw = json.dumps(record, ensure_ascii=False, allow_nan=False, indent=2).encode()
        folder = Path(self.out)
        with (folder / "recover.json").open("xb") as f:
            f.write(raw)
        token = f"run_{folder.name}_{hashlib.sha256(raw).hexdigest()[:12]}"
        if os.pwrite(self.lock_fd, token.encode(), 0) != len(token):
            raise RuntimeError("복귀 번호 기록 실패")
        self.log(f"정지 유지. 현장 점검 후 1회 복귀용 checked_run={token}")

    def recover(self, checked):
        """작업자가 별도로 지정한 직전 힘 정지만 허용한다. 경로는 이 실행에서 입력받지 않는다."""
        here = Path(self.out)
        match = re.fullmatch(r"run_([0-9]{8}_[0-9]{6}_[0-9]{6})_([0-9a-f]{12})", checked)
        if not match or os.pread(self.lock_fd, 128, 0) != checked.encode():
            raise RuntimeError("직전 실행에 복귀 가능한 힘 정지 기록 없음")
        source = self.root / match[1]
        if source.is_symlink() or not (source / "recover.json").is_file():
            raise RuntimeError("점검한 실행의 원본 폴더 없음")
        raw = (source / "recover.json").read_bytes()
        if match[2] != hashlib.sha256(raw).hexdigest()[:12]:
            raise RuntimeError("점검한 실행 번호 또는 정지 기록 불일치")
        data = json.loads(raw)
        original = json.loads((source / "start.json").read_text())
        log = (source / "run.log").read_text()
        if (data["run"] != str(source) or data["mode"] not in ("diagnostic", "cycle") or
                original != dict(mode=data["mode"], start=data["start"], **self.controller()) or
                any(data[k] != v for k, v in self.controller().items()) or
                not all(s in log for s in (f"checked_run={checked}", "중단 Touch", "정지 명령을 보냄", "종료 code=1"))):
            raise RuntimeError("원래 실행의 로봇, 출발점 또는 정지 결과 불일치")
        os.ftruncate(self.lock_fd, 0)  # 실제 상태가 불일치하거나 통신이 끊겨도 재사용하지 않는다.
        with (source / "recover.used").open("x") as f:
            f.write(str(here))
        self.log(f"현장 점검한 실행 {checked} 복귀 1회 사용. 그리퍼 작동 없음")
        self.stage = "복귀 점검"
        actual = self.stopped_pose(data["stopped"])
        if abs(self.width - data["width"]) > 1 or np.max(np.abs(np.subtract(self.joints(), data["joints"]))) > 1:
            raise RuntimeError("정지 후 그리퍼 폭 또는 관절각이 달라짐")
        if not 0 <= time.time() - data["time"] <= RECOVERY_SECONDS:
            raise RuntimeError("정지 기록 유효 시간 초과")
        self.start = data["start"]
        self.return_to_start(actual, np.asarray(data["rest"]), data["overhead"])

    def return_to_start(self, stopped, rest, overhead=None):
        """하강 전의 힘을 계속 기준으로 쓴다. 먼저 수직으로 올라간 뒤 높은 경로만 거꾸로 지난다."""
        self.stage = "복귀"
        z = self.start[2] if overhead is None else stroke_node.TRAVEL
        if (self.start[2] < stroke_node.TRAVEL or stopped[2] >= z or rest.shape != (3,)
                or (overhead is not None and overhead[2] != stroke_node.TRAVEL)):
            raise RuntimeError("복귀 기준 또는 높이 오류")
        up = [*stopped[:2], z, *stopped[3:]]
        path = [up] if overhead is None else [up, overhead, self.start]
        peaks, actual = [], stopped
        for target in path:
            self.returning = True
            try:
                peaks.append(self.move(target, RETURN_SPEED, rest, stop=TOUCH, return_from=actual))
            finally:
                self.returning = False
            actual = self.check_air_pose(target, high=overhead is not None)
            peaks[-1] = max(peaks[-1], np.linalg.norm(self.state()[1] - rest))
            if peaks[-1] > TOUCH:
                raise stroke_node.Touch("복귀 도착 시 힘 변화 한도 초과")
        if max(stroke_node.gap(actual, self.start)) > 1:
            raise RuntimeError("출발 자세 복귀 오차 초과")
        with (Path(self.out) / "return.json").open("x") as f:
            json.dump(dict(path=path, start=self.start, returned=actual, peak_N=peaks, rest_N=rest.tolist(),
                           stop_N=TOUCH, speed_mm_s=RETURN_SPEED), f, allow_nan=False, indent=2)
        self.log(f"출발 자세 복귀 완료 {actual}, 최대 힘 변화 {max(peaks):.3f} N")
        return actual

    def diagnose_descent(self, speed):
        """별도로 비워 둔 수직 경로 전용. 인식 실패 시 이 동작으로 전환하지 않는다."""
        self.stage = "공중 진단 준비"
        pick = self.pick_pose
        if (len(pick) != 6 or not np.isfinite(pick).all()
                or not stroke_node.PICK[2] <= pick[2] < stroke_node.TRAVEL - NOT_YET - 1):
            raise ValueError("공중 진단 pick 자세 또는 하강 높이 오류")
        start = self.check_air_pose([*pick[:2], stroke_node.TRAVEL, *pick[3:]], high=True)
        self.save_start(start)
        target = [*start[:2], pick[2], *start[3:]]
        above = [*start[:2], pick[2] + NOT_YET, *start[3:]]
        report = dict(complete=False, descent_speed_mm_s=speed, accel_mm_s2=20.0, stop_N=TOUCH,
                      start=start, above=above, target=target, width_mm=self.width)

        def save():
            with open(os.path.join(self.out, "diagnostic.json"), "w") as f:
                json.dump(report, f, ensure_ascii=False, indent=2)

        self.log(f"공중 진단 수직 하강. 정상 도착 시에만 수직 복귀. 그리퍼 작동 없음. 목표 {target}")
        save()  # 중단 시에는 main이 먼저 정지하고 run.log에 사유를 남긴다.
        first = self.still()
        report["approach_peak_N"] = self.move(above, 10.0, first, stop=TOUCH, vertical_from=start)
        rest = self.still()
        self.check_air_pose(above, high=False)
        if np.linalg.norm(rest - first) > TOUCH:
            raise stroke_node.Touch("공중 진단 준비 후 힘 변화가 정지 기준을 넘음")
        self.stage = "공중 진단 하강"
        report["rest_N"] = rest.tolist()
        report["descent_peak_N"] = self.descend(target, speed, rest, vertical_from=above)
        report["end"] = self.check_air_pose(target, high=False)
        report["returned"] = self.return_to_start(report["end"], rest)
        report["complete"] = True
        save()
        self.log(f"공중 진단 완료. 마지막 하강 최대 힘 변화 {report['descent_peak_N']:.3f} N")


def main():
    return stroke_node.main(PickTest)


def check_height(node):
    """find_scraper 전용. 한 번의 정지 측정 안에서만 높이를 모은다."""
    tops, previous = [], {}
    report = {"diagnostic_only": True, "complete": False, "tops_mm": tops, "frames": node.frames}
    try:
        if node.frames != 10:
            raise ValueError("높이 진단은 회당 10장 필요")
        for i in range(1, 4):
            node.log(f"정지 높이 진단 {i}/3")
            result = node.run(sample=i)
            if not result["found"]:
                raise RuntimeError(f"{i}회차 손잡이 인식 실패. {result['reason']}")
            if i == 1:
                reference = result["tcp"]
            for pose in (result["tcp"], result["end_tcp"]):
                mm, deg = stroke_node.gap(reference, pose)
                if not np.isfinite([mm, deg]).all() or mm > STILL or deg > 0.1:
                    raise RuntimeError(f"{i}회차 그리퍼 자세 변화 {mm:.3f} mm, {deg:.3f}도")
            for key in ("color_stamps", "depth_stamps"):
                stamps = result[key]
                if (len(stamps) != node.frames or not np.isfinite(stamps).all()
                        or stamps[0] <= previous.get(key, 0) or np.any(np.diff(stamps) <= 0)):
                    raise RuntimeError(f"{i}회차 영상 시각 누락 또는 중복 ({key})")
                previous[key] = stamps[-1]
            tops.append(result["top"])
        estimate = grasp.height_estimate(tops, node.pick)
        report.update(estimate, complete=True)
        node.log(f"진단용 윗면 중앙값 {estimate['median_top_mm']:.3f} mm, 예상 잡기 Z {estimate['estimated_pick_z_mm']:.3f} mm. "
                 f"실제 잡기 Z {node.pick[2]:.3f} mm 유지")
    except Exception as e:
        report["reason"] = str(e)
        raise
    finally:
        with open(os.path.join(node.out, "height_check.json"), "w") as f:
            json.dump(report, f, ensure_ascii=False, indent=2)


def look():
    """이동 없이 한 번 찾거나 높이 진단을 한다."""
    rclpy.init()
    node, code = FindScraper(), 1
    try:
        if node.declare_parameter("height_check", False).value:
            check_height(node)
            code = 0
        else:
            code = 0 if node.run()["found"] else 1
    except Exception as e:
        node.log(f"오류 {type(e).__name__}: {e}")
    finally:
        node.log(f"종료 code={code} 저장={node.out}")
        node.destroy_node()
        rclpy.try_shutdown()
    return code
