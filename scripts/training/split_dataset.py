"""라벨링 결과(YOLO 형식)를 train/val로 나누고 data.yaml 생성.

입력:  dataset/labeled/images/*.jpg
       dataset/labeled/labels/*.txt
       dataset/labeled/classes.txt   (라벨링 도구가 만든 클래스 순서)
출력:  dataset/yolo/ (images/train, images/val, labels/..., data.yaml)
"""
import os
import random
import shutil

from core import config

SRC = os.path.join(config.BASE_DIR, "dataset", "labeled")
DST = os.path.join(config.BASE_DIR, "dataset", "yolo")
VAL_RATIO = 0.2

src_img = os.path.join(SRC, "images")
src_lbl = os.path.join(SRC, "labels")
imgs = sorted(f for f in os.listdir(src_img)
              if f.lower().endswith((".jpg", ".jpeg", ".png")))
if not imgs:
    raise SystemExit(f"{src_img} 에 이미지가 없습니다.")

random.seed(0)
random.shuffle(imgs)
n_val = max(1, int(len(imgs) * VAL_RATIO))
splits = {"val": imgs[:n_val], "train": imgs[n_val:]}

if os.path.exists(DST):
    shutil.rmtree(DST)

for split, files in splits.items():
    os.makedirs(os.path.join(DST, "images", split))
    os.makedirs(os.path.join(DST, "labels", split))
    for f in files:
        shutil.copy(os.path.join(src_img, f), os.path.join(DST, "images", split, f))
        lbl = os.path.splitext(f)[0] + ".txt"
        dst_lbl = os.path.join(DST, "labels", split, lbl)
        if os.path.exists(os.path.join(src_lbl, lbl)):
            shutil.copy(os.path.join(src_lbl, lbl), dst_lbl)
        else:
            open(dst_lbl, "w").close()  # 블록 없는 배경 이미지

classes_txt = os.path.join(SRC, "classes.txt")
if os.path.exists(classes_txt):
    with open(classes_txt, encoding="utf-8") as f:
        names = [l.strip() for l in f if l.strip()]
else:
    names = config.CLASS_NAMES
    print("classes.txt 가 없어 config.CLASS_NAMES 순서를 사용합니다. 라벨링 순서와 같은지 확인하세요!")

with open(os.path.join(DST, "data.yaml"), "w", encoding="utf-8") as f:
    f.write(f"path: {DST}\ntrain: images/train\nval: images/val\nnames:\n")
    for i, n in enumerate(names):
        f.write(f"  {i}: {n}\n")

print(f"train {len(splits['train'])}장 / val {len(splits['val'])}장")
print(f"클래스: {names}")
print(f"생성: {os.path.join(DST, 'data.yaml')}")
