"""Roboflow에서 train만 내려받았을 때 valid 세트를 만드는 스크립트.

증강된 사진은 파일명이 '원본이름.rf.해시.jpg' 형태라서,
'.rf.' 앞부분이 같은 사진끼리 묶어서 통째로 train 또는 valid로 보냅니다.
(같은 원본의 변형본이 양쪽에 섞이는 것을 방지)
"""
import os
import random
import shutil
from collections import defaultdict

from core import config

ROOT = os.path.join(config.BASE_DIR, "dataset", "roboflow")
VAL_RATIO = 0.2

tr_img = os.path.join(ROOT, "train", "images")
tr_lbl = os.path.join(ROOT, "train", "labels")
va_img = os.path.join(ROOT, "valid", "images")
va_lbl = os.path.join(ROOT, "valid", "labels")

if os.path.exists(va_img) and os.listdir(va_img):
    raise SystemExit("valid 폴더가 이미 있습니다. 중복 실행을 막기 위해 중단합니다.")
os.makedirs(va_img, exist_ok=True)
os.makedirs(va_lbl, exist_ok=True)

groups = defaultdict(list)
for f in os.listdir(tr_img):
    groups[f.split(".rf.")[0]].append(f)

keys = sorted(groups)
random.seed(0)
random.shuffle(keys)
val_keys = keys[:max(1, int(len(keys) * VAL_RATIO))]

moved = 0
for k in val_keys:
    for f in groups[k]:
        shutil.move(os.path.join(tr_img, f), os.path.join(va_img, f))
        lbl = os.path.splitext(f)[0] + ".txt"
        if os.path.exists(os.path.join(tr_lbl, lbl)):
            shutil.move(os.path.join(tr_lbl, lbl), os.path.join(va_lbl, lbl))
        moved += 1

print(f"원본 {len(keys)}개 그룹 중 {len(val_keys)}개를 valid로 이동 (사진 {moved}장)")
print(f"train {len(os.listdir(tr_img))}장 / valid {len(os.listdir(va_img))}장")
