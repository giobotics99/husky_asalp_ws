#!/usr/bin/env python3
"""Check a site vocabulary on THIS machine before the robot uses it (Ultralytics version, embeddings, detections).

  python check_vocab.py --vocab site_vocabulary_lab.yaml --model yoloe-26s-seg.pt --images mapping_frames/ --out check/
Prints the versions and the per-class detections on the mapping frames, and writes annotated images to --out:
compare them with what the operator saw in the viewer (same objects found, no new false positives).
"""
import argparse
import glob
import os
import sys

import cv2

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from perception_ai.asalp_field import load_site_vocabulary, set_vocabulary  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--vocab", required=True)
ap.add_argument("--model", default="yoloe-26s-seg.pt")
ap.add_argument("--images", required=True)
ap.add_argument("--out", default="check_vocab")
ap.add_argument("--n", type=int, default=40)
a = ap.parse_args()
import torch  # noqa: E402
import ultralytics  # noqa: E402
from ultralytics import YOLOE  # noqa: E402
print("ultralytics", ultralytics.__version__, "| torch", torch.__version__, "| cuda", torch.cuda.is_available())
voc, classes = load_site_vocabulary(a.vocab)
print("vocabulary", voc.get("site"), "made with", voc.get("detector"), "| ultralytics on STAR: 8.4.192")
m = YOLOE(a.model)
set_vocabulary(m, classes)
thr = {c["name"]: c["threshold"] for c in classes}
os.makedirs(a.out, exist_ok=True)
files = sorted(glob.glob(os.path.join(a.images, "*.png")) + glob.glob(os.path.join(a.images, "*.jpg")))
files = files[:: max(1, len(files) // a.n)][: a.n]
count = {c["name"]: 0 for c in classes}
for f in files:
    r = m.predict(f, conf=min(thr.values()), verbose=False, retina_masks=True)[0]
    for c, s in zip(r.boxes.cls.int().tolist(), r.boxes.conf.tolist()):
        n = r.names[c]
        if s >= thr.get(n, 1.1):
            count[n] += 1
    cv2.imwrite(os.path.join(a.out, os.path.basename(f)), r.plot())
print(f"detections above the per-class thresholds on {len(files)} frames:", count)
print("annotated frames in", a.out)
