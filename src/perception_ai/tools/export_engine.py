#!/usr/bin/env python3
"""Export a TensorRT engine of YOLOE WITH the site vocabulary baked in (or of a closed-set model), on the machine
that will run it (an engine is valid only for that GPU and TensorRT version).

  python export_engine.py --model yoloe-26s-seg.pt --vocab site_vocabulary_lab.yaml      -> yoloe-26s-seg__lab.engine
  python export_engine.py --model yolo26s-seg.pt                                         -> yolo26s-seg.engine
Then: ros2 launch ... model:=<engine> site_vocabulary:=<same yaml> (thresholds and navigation classes are read
from the yaml, the class embeddings from the engine).
"""
import argparse
import os
import sys

sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), ".."))
from perception_ai.asalp_field import load_site_vocabulary, set_vocabulary  # noqa: E402

ap = argparse.ArgumentParser()
ap.add_argument("--model", required=True)
ap.add_argument("--vocab", default="")
ap.add_argument("--imgsz", type=int, default=640)
ap.add_argument("--out", default="")
a = ap.parse_args()
from ultralytics import YOLO, YOLOE  # noqa: E402
if a.vocab:
    voc, classes = load_site_vocabulary(a.vocab)
    m = YOLOE(a.model)
    set_vocabulary(m, classes)
    tag = "__" + str(voc.get("site", "site"))
else:
    m, tag = YOLO(a.model), ""
p = m.export(format="engine", half=True, imgsz=a.imgsz, device=0)
out = a.out or os.path.splitext(os.path.basename(a.model))[0] + tag + ".engine"
os.replace(p, out)
print("engine ->", out, "| classes:", list(YOLO(out, task="segment").names.values()))
