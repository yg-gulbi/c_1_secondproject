"""가상 영상 한 쌍을 그려 보고 걸리는 시간과 오차를 본다."""
import sys, time; sys.path.insert(0, "/home/yg-gulbi/cobot2_ws/C_1_second_project/ws_cobot2/src/paving_flatten/test")
import cv2, numpy as np, test_grasp as t, dock_scene
from paving_flatten import grasp; from paving_flatten.height_map import posx_to_matrix
t0 = time.time(); m = (3., -4., 4.); ims = []
for name, tcp, last in (("멀리", t.VIEW, False), ("위", t.above(t.PICK), True)):
    G = posx_to_matrix(tcp); im, d = dock_scene.draw(t.PICK, m, G @ t.high(), frames=3); t1 = time.time()
    try: p, i = grasp.find(im, d, dock_scene.K, G @ t.HANDEYE, t.PICK, t.NONE, last); print(name, f"그리기 {t1 - t0:.1f} 찾기 {time.time() - t1:.1f}초 오차", t.error(p, m), {k: v for k, v in i.items() if k != "at"}); ims.append(grasp.show(im[0], dock_scene.K, G @ t.HANDEYE, t.PICK, i["face_at"], i["top"], i["at"]))
    except ValueError as e: print(name, e); ims.append(cv2.resize(im[0], (1564, 880)))
    t0 = time.time()
cv2.imwrite(sys.argv[1], np.hstack(ims))
