"""F8-4 (통합): 색 영상, 카메라 정보, 로봇 자세 조회로 measure_gap 전체를 확인한다."""
import json
import os
import threading
from dataclasses import replace

import cv2
import numpy as np
import pytest

rclpy = pytest.importorskip("rclpy")
srv = pytest.importorskip("dsr_msgs2.srv")
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import CameraInfo, CompressedImage, Image

import scene
from paving_flatten import blade, gap_node, gripper
from paving_flatten.height_map import posx_to_matrix
from test_gap import DRAWN, PLANS, UP, case
from test_height_map import PKG

P = f"/f8_{os.getpid()}"                                             # 실제 로봇이나 다른 시험과 겹치지 않는 이름


@pytest.mark.parametrize("kind", ["ok", "compressed", "moved", "empty"])
def test_f8_4_node(tmp_path, monkeypatch, kind):
    u, v, yaw = PLANS[1]
    tcp = gripper.from_stroke((u + 2, v + 2, u + 2, v + 2, yaw, UP, UP, 0.0), DRAWN)[0]                   # 계획한 자리에서 2 mm 씩 벗어나 있다
    pose, E, tip = posx_to_matrix(tcp), np.eye(4), np.array([.5, -2.5, 49.5, 1, 0, .5])
    E[:3, 3] = 1, -1, gripper.CAMERA_HIGH
    image = scene.draw(DRAWN, pose, scene.HANDEYE @ E, None if kind == "empty" else tip, high=gripper.CAMERA_HIGH)
    topic = P + ("/image/compressed" if kind == "compressed" else "/image")
    np.save(tmp_path / "he.npy", scene.HANDEYE)
    x, y = DRAWN.center
    (tmp_path / "bed.json").write_text(json.dumps({"x0": x - 152.4, "x1": x + 152.4, "y0": y - 40.1, "y1": y + 40.1, "yaw": 0.0}))
    rclpy.init(args=["--ros-args", "-p", f"robot:={P}", "-p", f"handeye:={tmp_path/'he.npy'}", "-p", f"bed:={tmp_path/'bed.json'}", "-p", f"site:={PKG/'config/site.json'}",
                     "-p", f"out:={tmp_path/'out'}", "-p", f"image:={topic}", "-p", f"info:={P}/info", "-p", "frames:=2", "-p", f"plan:=[{u}, {v}, {yaw}]"])
    monkeypatch.setattr(gap_node.rclpy, "init", lambda: None)
    monkeypatch.setattr(gap_node.rclpy, "try_shutdown", lambda: None)
    fake = rclpy.create_node("f8_world", use_global_arguments=False)
    flange, asked = [*(np.array(tcp[:3]) - gripper.LENGTH * pose[:3, 2]), *tcp[3:]], []

    def answer(_, res):
        res.pos, res.success = [flange[0] + (kind == "moved") * len(asked), *flange[1:]], True
        asked.append(1)
        return res

    fake.create_service(srv.GetCurrentToolFlangePosx, P + "/aux_control/get_current_tool_flange_posx", answer)
    msg = CompressedImage(format="rgb8; jpeg compressed bgr8", data=cv2.imencode(".jpg", image, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes()) if kind == "compressed" else \
        Image(height=720, width=1280, encoding="rgb8", step=1280 * 3, data=image[..., ::-1].tobytes())
    pictures, infos = fake.create_publisher(type(msg), topic, 5), fake.create_publisher(CameraInfo, P + "/info", 5)
    fake.create_timer(0.2, lambda: (pictures.publish(msg), infos.publish(CameraInfo(k=scene.K.ravel().tolist()))))
    ex = SingleThreadedExecutor()
    ex.add_node(fake)
    thread = threading.Thread(target=ex.spin, daemon=True)
    thread.start()
    try:
        code = gap_node.main()
    finally:
        ex.shutdown()
        thread.join(5)
        fake.destroy_node()
        rclpy.shutdown()
    out = next((tmp_path / "out").iterdir())
    log = (out / "run.log").read_text()
    assert "시작" in log and f"종료 code={code}" in log
    if kind in ("moved", "empty"):
        assert code == 1 and not (out / "gap.json").exists()
        assert ("움직임" if kind == "moved" else "날") in log
        return
    assert code == 0
    got = json.loads((out / "gap.json").read_text())
    want = blade.gaps(tip, pose, DRAWN)
    assert np.abs(np.array(list(got["gap_mm"].values())) - want).max() < 1.0
    new = pose.copy()                                                # 알려 준 만큼 옮기면 -Y 쪽 벽과 1 mm 가 된다
    new[:2, 3] += got["move_mm"]
    assert 0 < blade.gaps((*tip[:3], 0, 0, 0), new, DRAWN)[2] < 2 and abs(got["turn_deg"] - .5) < 0.3
    assert (out / "gap.png").stat().st_size > 100_000 and (out / "color_0.png").exists()


@pytest.mark.parametrize("seed", range(8))
def test_f8_9_wall_from_a_moment_ago(seed):
    """돌기가 모자라면 같은 쓸기에서 먼저 잰 벽의 자리를 쓰되, 보이는 옆벽 경계선이 그때와 같을 때만 쓴다."""
    image, pose, _, _, area, _, info, _ = case(seed)
    hide = blade.cover(scene.K, scene.HANDEYE)
    T, last = pose @ scene.HANDEYE, (area, info, gap_node.sides(image, scene.K, pose @ scene.HANDEYE, area, hide))
    if np.isnan(last[2]).all():                                          # 옆벽이 보이지 않는 자리에서는 앞의 자리도 쓰지 않는다
        assert seed % 4 == 0
        with pytest.raises(ValueError, match="보이지 않음"):
            gap_node.again(image, scene.K, T, last, hide)
        return
    found, off = gap_node.again(image, scene.K, T, last, hide)
    assert found is area and off == 0
    for dv in (-1.0, 1.0):                                               # 그 사이 벽이 옆으로 1 mm 옮겨진 것과 같다
        moved = replace(area, center=tuple(area.to_base([area.length / 2, area.width / 2 + dv]).tolist()))
        with pytest.raises(ValueError, match="다름"):
            gap_node.again(image, scene.K, T, (moved, info, last[2]), hide)
    with pytest.raises(ValueError, match="보이지 않음"):
        gap_node.again(np.full_like(image, 90), scene.K, T, last, hide)
