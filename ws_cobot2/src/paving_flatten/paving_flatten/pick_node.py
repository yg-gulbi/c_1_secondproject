"""받침에 걸린 스크래퍼를 카메라로 찾아 잡고, 3 cm 들어 올려 확인한 뒤 돌려놓는다 (docs/parts/flatten/pick-test.md).

ros2 run paving_flatten pick_test --ros-args -p handeye:=T_gripper2camera.npy -p pick:="[573.4, -222.3, 55.92, 170.6, 179.02, 82.32]"
로봇과 카메라가 연결된 PC 의 터미널에서 실행한다. y 라고 답해야만 움직인다.
찾기만 하고 로봇을 움직이지 않으려면 pick_test 대신 find_scraper 를 실행한다. 파라미터는 같다.
"""
import json
import os

import numpy as np
import rclpy

from . import stroke_node
from .camera_pick import CameraPick, FindScraper
from .lower_node import LowerTest


class PickTest(CameraPick):
    answer, agree = LowerTest.answer, LowerTest.agree

    def __init__(self):
        super().__init__("pick_test")

    def run(self):
        view = self.check()
        first = self.search("far", last=False)
        if not first["found"]:
            raise RuntimeError(f"스크래퍼를 찾지 못해 움직이지 않음. {first['reason']}")
        if not self.agree(f"file://{first['picture']} 에서 초록 네모가 손잡이에 걸쳐 있으면 바로 위로 감 (5 mm 쯤 어긋나 보일 수 있음). 비상정지에 손을 둘 것"):
            return self.log("작업자가 승인하지 않음. 로봇은 움직이지 않음")
        near = self.above(first["pose"], "near")
        if not self.agree(f"file://{near['picture']} 에서 초록 네모가 손잡이 윗면의 네 변에 맞으면 내려가 잡음. 원래 자리에서 {np.round(near['moved_mm'], 1).tolist()} mm, {near['turned_deg']:+.1f}도"):
            return self.log("작업자가 승인하지 않음. 스크래퍼 위에 멈춰 있음")
        width, lifted = self.grab(near["pose"])
        with open(os.path.join(self.out, "result.json"), "w") as f:
            json.dump({"far": first, "near": near, "width": width, "width_lifted": lifted}, f, ensure_ascii=False, indent=1)
        self.log(f"잡기 통과. 폭 {width:.1f} mm, 들어 올린 뒤 {lifted:.1f} mm")
        if not self.agree("스크래퍼를 받침에 돌려놓음"):
            return self.log("스크래퍼를 쥔 채 끝냄")
        self.put()
        self.stage = "복귀"
        self.go(view)


def main():
    return stroke_node.main(PickTest)


def look():
    """로봇을 움직이지 않고 한 번 찾는다."""
    rclpy.init()
    node, code = FindScraper(), 1
    try:
        code = 0 if node.run()["found"] else 1
    except Exception as e:
        node.log(f"오류 {type(e).__name__}: {e}")
    finally:
        node.log(f"종료 code={code} 저장={node.out}")
        node.destroy_node()
        rclpy.try_shutdown()
    return code
