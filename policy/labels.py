"""Labelling helpers for the part dataset (wide snap pose).

Photos come from data/snaps/. Labels are stored per photo in data/labels/<stem>.json:
    {"boxes": [{"box": [x, y, w, h], "cls": "ring"}, ...], "done": true}
Classes: see CLASSES. Objects that are not one of the parts (distractors) are simply not labelled.
"""
import json
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
import os
# Which photo set the label page works on: "wrist" (USB camera on the wrist, at home; default),
# "ext" (the old fixed external camera) or "robot" (the old iRVision camera)
SET = os.environ.get("MADE_LABELS", "orbbec")
if SET == "orbbec":                 # Orbbec Gemini 305 on the wrist, photos from home (Take a photo)
    SNAPS = ROOT / "data" / "orbsnaps"
    LABELS = ROOT / "data" / "labels_orb"
elif SET == "wrist":
    SNAPS = ROOT / "data" / "wristcam"
    LABELS = ROOT / "data" / "labels_wrist"
elif SET == "ext":
    SNAPS = ROOT / "data" / "extcam"
    LABELS = ROOT / "data" / "labels_ext"
else:
    SNAPS = ROOT / "data" / "snaps"
    LABELS = ROOT / "data" / "labels"
CLASSES = ["base", "ring", "hex", "base_ring", "assembled"]
WIDE_SIZE = (1024, 1272)            # photos from the wide snap pose
FIRST_WIDE = "20261211_172341"      # first photo taken from the wide snap pose


def photos():
    """Photos of the current set, oldest first."""
    if SET in ("wrist", "orbbec"):
        return sorted(p.stem for p in SNAPS.glob("2*.png"))
    if SET == "ext":
        return sorted(p.stem for p in SNAPS.glob("frame_*.png"))
    return sorted(p.stem for p in SNAPS.glob("2*.png") if p.stem[:8].isdigit() and p.stem >= FIRST_WIDE)


def propose(gray):
    """Dark objects on the bright plate -> candidate boxes [x, y, w, h]. Holes are too small,
    the plate edge is too thin, anything touching the image border is dropped."""
    bg = _bg(gray)
    diff = cv2.subtract(bg, gray)
    m = (diff > 28).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_CLOSE, np.ones((21, 21), np.uint8))
    n, _, st, _ = cv2.connectedComponentsWithStats(m)
    H, W = gray.shape
    out = []
    for x, y, w, h, area in st[1:]:
        if area < 2500 or not (60 < w < 320 and 60 < h < 320) or not 0.5 < w / h < 2:
            continue
        if x <= 5 or y <= 5 or x + w >= W - 5 or y + h >= H - 5:
            continue
        out.append([int(x), int(y), int(w), int(h)])
    return out


def shape(gray, box):
    """Hole size relative to the part outline: hexagon ~0.05, base ~0.2, ring ~0.35."""
    x, y, w, h = box
    c = gray[y:y + h, x:x + w].astype(float)
    bg = _bg(gray)[y:y + h, x:x + w].astype(float)
    dark = (bg - c > 28).astype(np.uint8)
    filled = cv2.morphologyEx(dark, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    cnts, _ = cv2.findContours(filled, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    if not cnts:
        return 0.0
    cmax = max(cnts, key=cv2.contourArea)
    solid = np.zeros_like(dark)
    cv2.drawContours(solid, [cmax], -1, 1, -1)
    return float((solid * (1 - filled)).sum() / max(cv2.contourArea(cmax), 1))


def guess(gray, box):
    """Class guess from the hole size; the user confirms or corrects it."""
    hole = shape(gray, box)
    if hole < 0.1:
        return "hex"
    if hole >= 0.28:
        return "ring"
    return "base"


def _bg(gray):
    """Smooth background (plate brightness) without the parts: median on a reduced copy (fast)."""
    small = cv2.resize(gray, None, fx=0.25, fy=0.25, interpolation=cv2.INTER_AREA)
    k = max(3, (151 // 4) | 1)
    return cv2.resize(cv2.medianBlur(small, k), (gray.shape[1], gray.shape[0]), interpolation=cv2.INTER_LINEAR)


def is_done(stem):
    """Labelled and saved as done (reads only the label file)."""
    f = LABELS / f"{stem}.json"
    return f.exists() and bool(json.loads(f.read_text()).get("done"))


def load(stem):
    f = LABELS / f"{stem}.json"
    if f.exists():
        return json.loads(f.read_text())
    gray = cv2.imread(str(SNAPS / f"{stem}.png"), 0)
    return {"boxes": [{"box": b, "cls": guess(gray, b)} for b in propose(gray)], "done": False}


def save(stem, data):
    LABELS.mkdir(parents=True, exist_ok=True)
    (LABELS / f"{stem}.json").write_text(json.dumps(data, indent=1))


# 3-class model: a base with the ring on it, or fully assembled, is "base" for YOLO.
# The stage comes from the scene (what else is on the table) and from the task's own steps.
TRAIN_CLASSES = ["base", "ring", "hex"]
TRAIN_MAP = {"base_ring": "base", "assembled": "base"}


def export(out_dir, val_every=6, classes=TRAIN_CLASSES, remap=TRAIN_MAP):
    """Write a YOLO detect dataset from the photos marked done."""
    out = Path(out_dir)
    for sub in ("train", "val"):
        (out / sub / "images").mkdir(parents=True, exist_ok=True)
        (out / sub / "labels").mkdir(parents=True, exist_ok=True)
    done = [s for s in photos() if (LABELS / f"{s}.json").exists() and load(s).get("done")]
    for i, s in enumerate(done):
        sub = "val" if i % val_every == val_every - 1 else "train"
        img = cv2.imread(str(SNAPS / f"{s}.png"))
        H, W = img.shape[:2]
        cv2.imwrite(str(out / sub / "images" / f"{s}.png"), img)
        lines = []
        for b in load(s)["boxes"]:
            x, y, w, h = b["box"]
            c = remap.get(b["cls"], b["cls"])
            lines.append(f"{classes.index(c)} {(x + w / 2) / W:.6f} {(y + h / 2) / H:.6f} {w / W:.6f} {h / H:.6f}")
        (out / sub / "labels" / f"{s}.txt").write_text("\n".join(lines) + "\n")
    (out / "parts.yaml").write_text(
        f"path: {out.resolve()}\ntrain: train/images\nval: val/images\nnames:\n"
        + "".join(f"  {i}: {c}\n" for i, c in enumerate(classes)))
    return len(done)
