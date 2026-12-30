"""평탄화·메꾸기가 사진을 찍을 때마다 높이 히트맵을 새로 그리는 창 (12-30 jhk). 저장된 파일만 읽고 로봇과 ROS 에는 닿지 않는다.

python3 tools/heatmap_view.py            가장 최근 작업을 따라감
python3 tools/heatmap_view.py --png a.png [작업 폴더]    창 없이 그림으로 저장
"""
import glob
import os
import re
import sys

import numpy as np
from PIL import Image, ImageDraw, ImageFont

ROOT = os.path.expanduser("~/c1_logs/flatten")
SPAN, OK, BLOCK = 6.0, 2.5, 9.0      # 색의 끝 (mm), 메꾸기 합격 기준, 이보다 높으면 놓인 블록
W, PX, LEFT = 1000, 5, 70            # 창 폭, 2 mm 칸 하나의 화소, 왼쪽 여백
LOW, MID, HIGH, GREY = (33, 102, 172), (247, 247, 247), (178, 24, 43), (150, 150, 150)


def font(size):
    for f in glob.glob("/usr/share/fonts/**/NotoSansCJK-Regular.ttc", recursive=True) + glob.glob("/usr/share/fonts/**/Nanum*Gothic.ttf", recursive=True):
        return ImageFont.truetype(f, size)
    return ImageFont.load_default()


F, S = font(17), font(13)


def newest():
    runs = [d for d in glob.glob(ROOT + "/2*") if glob.glob(d + "/map_*/map.npz")]
    return max(runs, key=os.path.basename, default=None)


def read(run):
    """(목표 높이, [(번호, 지도, 최대 차이)], 끝난 까닭)."""
    log = open(os.path.join(run, "run.log"), encoding="utf-8", errors="ignore").read()
    goal = re.search(r"목표 ([\d.]+) mm", log)
    worst = {int(n): float(v) for n, v in re.findall(r"(\d+)번 쓴 뒤 목표와의 최대 차이 ([\d.]+) mm \(찍은 지도\)", log)}
    maps = []
    for f in glob.glob(run + "/map_*/map.npz"):
        n = os.path.basename(os.path.dirname(f))[4:]
        if n.isdigit():
            try:
                maps.append((int(n), np.load(f)["plan_z"].astype(float), worst.get(int(n))))
            except (OSError, ValueError, KeyError, EOFError):        # 아직 쓰는 중이거나 못 쓴 지도
                pass
    return float(goal[1]) if goal else None, sorted(maps, key=lambda m: m[0])


def colors(e):
    t = np.clip(np.nan_to_num(e) / SPAN, -1, 1)[..., None]
    c = np.where(t < 0, np.array(MID) + (np.array(MID) - LOW) * t, np.array(MID) + (np.array(HIGH) - MID) * t)
    c[(e > BLOCK) | ~np.isfinite(e)] = GREY
    return c.astype(np.uint8)


def picture(run):
    goal, maps = read(run)
    if goal is None or not maps:
        return None
    show = maps if len(maps) <= 4 else [maps[0], *maps[-3:]]         # 처음과 마지막 세 장
    h = maps[0][1].shape[1] * PX
    im = Image.new("RGB", (W, 92 + len(show) * (h + 50)), "white")
    d = ImageDraw.Draw(im)
    t = os.path.basename(run)
    d.text((LEFT, 8), f"{t[9:11]}:{t[11:13]}:{t[13:15]} 시작 · 목표 높이와의 차이 (사진 {len(maps)}장)", font=F, fill="black")
    for i in range(300):                                             # 색 막대
        d.line([(LEFT + i, 38), (LEFT + i, 50)], fill=tuple(int(v) for v in colors(np.array([[i / 150 * SPAN - SPAN]]))[0, 0]))
    for v in (-6, -3, 0, 3, 6):
        d.text((LEFT + (v + SPAN) / SPAN * 150 - 8, 53), f"{v:+d}" if v else "0", font=S, fill="black")
    d.text((LEFT + 325, 36), "mm   파랑 = 패임, 빨강 = 쌓임, 회색 = 놓인 블록", font=S, fill="black")
    y = 84
    for n, z, w in show:
        last = n == maps[-1][0]
        text = "쓸기 전" if n == 0 else f"{n}번 쓴 뒤"
        d.text((LEFT, y), text + (f" · 가장 많이 벗어난 곳 {w:.2f} mm" if w is not None else "") + ("  ← 가장 최근" if last else ""), font=F, fill="black")
        e = z - goal
        a = Image.fromarray(np.flipud(colors(e).transpose(1, 0, 2))).resize((z.shape[0] * PX, h), Image.NEAREST)
        im.paste(a, (LEFT, y + 26))
        d.rectangle([LEFT - 1, y + 25, LEFT + a.width, y + 26 + h], outline="black", width=2 if last else 1)
        y += h + 50
    d.text((LEFT, im.height - 20), "← 로봇 쪽", font=S, fill="black")
    d.text((LEFT + maps[0][1].shape[0] * PX - 60, im.height - 20), "먼 쪽 끝 →", font=S, fill="black")
    return im


def window():
    import tkinter as tk
    from PIL import ImageTk
    root, seen = tk.Tk(), [None]
    root.title("평탄화 히트맵")
    box = tk.Label(root, text="사진을 기다리는 중", bg="white")
    box.pack()

    def tick():
        try:
            run = newest()
            now = run and (run, len(glob.glob(run + "/map_*/map.npz")), os.path.getsize(run + "/run.log"))
            if now and now != seen[0]:
                im = picture(run)
                if im:
                    box.im = ImageTk.PhotoImage(im)
                    box.configure(image=box.im)
                seen[0] = now
        except Exception as e:                                       # 쓰는 중인 파일. 다음 번에 다시
            print("다시 읽음:", e, flush=True)
        root.after(1000, tick)
    tick()
    root.mainloop()


if __name__ == "__main__":
    if "--png" in sys.argv:
        rest = sys.argv[sys.argv.index("--png") + 1:]
        picture(rest[1] if len(rest) > 1 else newest()).save(rest[0])
    else:
        window()
