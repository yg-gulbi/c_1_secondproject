"""문서용 그림: 가상 로봇에서 승인할 때 본 사진 두 장. 옮기기 전과 뒤 (6번 자리)."""
import glob, cv2, matplotlib; matplotlib.use("Agg"); import matplotlib.pyplot as plt
plt.rcParams["font.family"] = ["Noto Sans CJK JP", "DejaVu Sans"]
run = glob.glob("virtual/run2/node/*")[0]; fig, ax = plt.subplots(1, 3, figsize=(13, 2.9), layout="constrained", width_ratios=[1.75, 1, 1])
for a, f, crop, title in ((ax[0], "spot2_1", (430, 720, 300, 1060), "2번 -Y 쪽 긴 벽 옆, 옮긴 뒤 (계획 1 mm)"), (ax[1], "spot6_0", (480, 720, 560, 980), "6번 먼 쪽 끝, 옮기기 전 (벽에 3.8 mm 겹침)"), (ax[2], "spot6_1", (480, 720, 560, 980), "6번 먼 쪽 끝, 옮긴 뒤 (계획 1 mm)")):
    im = cv2.imread(f"{run}/{f}/gap.png")[..., ::-1]; y0, y1, x0, x1 = crop; a.imshow(im[y0:y1, x0:x1]); a.set_title(title, fontsize=10); a.set_axis_off()
fig.supxlabel("초록: 찾은 날끝 · 보라 동그라미: 찾은 벽 돌기 · 보라 선: 벽 안쪽 면 (가상 영상)", fontsize=10)
fig.savefig("lower_view.png", dpi=110); im = cv2.imread("lower_view.png"); out = "/home/yg-gulbi/cobot2_ws/C_1_second_project/docs/parts/flatten/evidence/20261224-lower-test-view.jpg"; cv2.imwrite(out, im, [cv2.IMWRITE_JPEG_QUALITY, 85])
