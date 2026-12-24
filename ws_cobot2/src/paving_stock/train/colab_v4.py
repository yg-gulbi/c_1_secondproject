"""12-24 chan: 4차 한 번에 (새 Colab 런타임). /content 에 part_00~07, ps.zip 이 있어야 함.
합성(옆면+더미+실배경) → 실제 적재대 12장 x20 섞기 → 1차 모델에서 이어 학습 → 평가 10장 칸별 비교."""
import csv, glob, os, shutil, subprocess, sys
def sh(c):
    print('$', c, flush=True); subprocess.run(c, shell=True, check=True)
os.chdir('/content')
# 12-24 chan: 결과를 구글 드라이브에도 저장 (런타임이 끊기면 /content 는 사라짐)
from google.colab import drive
drive.mount('/content/drive')
OUT = '/content/drive/MyDrive/paving_models'
os.makedirs(OUT, exist_ok=True)
assert len(glob.glob('/content/part_0*')) == 8, 'part 8개 필요'
sh('cat /content/part_0* > /content/block_yolo_colab.zip && md5sum /content/block_yolo_colab.zip')
sh('rm -rf /content/blk /content/ps && mkdir -p /content/blk /content/ps && cd /content/blk && unzip -q -o /content/block_yolo_colab.zip && cd /content/ps && unzip -q -o /content/ps.zip')
sh('pip -q install ultralytics')
sh('cp /content/ps/train/block_synth.py /content/blk/block_synth.py')
sh('cd /content/blk/work && rm -rf synth synth_obb && python /content/blk/block_synth.py synth /content/blk/work --n 3000 --size 1280x720 --min 2 --max 10 --stack 0.5 --side 0.35 --side_p 0.6 --out_bg')
sh('cd /content/blk/work/synth && mv labels labels_det && mv labels_obb labels && rm -f labels/*.cache')
R = '/content/ps/train/rack_real'
rows = list(csv.DictReader(open(R + '/labels.csv')))
ev, tr = [], []
for k in '1234':
    s = sorted([r for r in rows if r['slot'] == k], key=lambda r: r['file'])
    ev += s[1::2]; tr += s[0::2]
print('train', [r['file'] for r in tr]); print('eval', [r['file'] for r in ev])
E = '/content/rack_eval'
shutil.rmtree(E, ignore_errors=True); os.makedirs(E + '/images')
with open(E + '/labels.csv', 'w', newline='') as f:   # 12-24 chan: 닫지 않아 평가가 0/0 이었음
    w = csv.DictWriter(f, fieldnames=rows[0].keys()); w.writeheader()
    for r in ev:
        w.writerow(r); shutil.copy(R + '/images/' + r['file'], E + '/images/')
sh(f'python /content/ps/train/rack_real_labels.py {R} /content/real22')
S = '/content/blk/work/synth'
for r in tr:
    b = os.path.splitext(r['file'])[0]
    for i in range(20):
        shutil.copy(f'/content/real22/images/{b}.jpg', f'{S}/images/train/real_{b}_{i:02d}.jpg')
        shutil.copy(f'/content/real22/labels/{b}.txt', f'{S}/labels/train/real_{b}_{i:02d}.txt')
from ultralytics import YOLO
M1 = '/content/ps/models/block_obb_yolo11n.pt'
YOLO(M1).train(data=S + '/data.yaml', epochs=50, imgsz=640, batch=-1, patience=15, degrees=0, fliplr=0.5, flipud=0.5,
               hsv_v=0.5, project='/content/runs', name='block_obb_v4', exist_ok=True)
M4 = '/content/runs/block_obb_v4/weights/best.pt'
sh(f'cp {M4} {OUT}/block_obb_v4.pt && cp /content/runs/block_obb_v4/results.csv {OUT}/block_obb_v4_results.csv && md5sum {OUT}/block_obb_v4.pt')
print('==== 평가 10장 (학습에 안 쓴 것)', flush=True)
sh(f'cd /content/ps/train && python rack_real_eval.py {E} {M1} {M4}')
print('==== 22장 전체 (참고: 12장은 학습에 씀)', flush=True)
sh(f'cd /content/ps/train && python rack_real_eval.py {R} {M1} {M4}')
sh(f'cp {M4} /content/block_obb_v4.pt && md5sum /content/block_obb_v4.pt')
