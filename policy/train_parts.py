"""Train the part detector. Default: 3 classes (base, ring, hex) on data/yolo_parts3 -> data/models/parts3.pt
   (export first: labels.export('data/yolo_parts3'))."""
import sys
import shutil
from pathlib import Path

from ultralytics import YOLO

ROOT = Path(__file__).resolve().parents[1]
NAME = sys.argv[1] if len(sys.argv) > 1 else "parts3"
EXT = NAME.startswith("ext")      # fixed external camera: oblique view, so no big rotations or upside-down flips
WRIST = NAME.startswith("wrist")  # wrist camera at home: straight down, any rotation, 1920 x 1080
data = ROOT / "data" / {"parts3": "yolo_parts3", "parts": "yolo_parts"}.get(NAME, f"yolo_{NAME}") / "parts.yaml"
model = YOLO("yolo11s.pt")
aug = dict(degrees=8, fliplr=0.5, flipud=0.0, scale=0.3, translate=0.1) if EXT else \
      dict(degrees=180, fliplr=0.5, flipud=0.5, scale=0.25, translate=0.1)
model.train(data=str(data), imgsz=1280 if (EXT or WRIST) else 960, epochs=120, batch=4 if (EXT or WRIST) else 8, device="mps",
            project=str(ROOT / "data" / "runs"), name=NAME, exist_ok=True, patience=40, seed=0,
            hsv_h=0, hsv_s=0, hsv_v=0.35, mosaic=1.0, close_mosaic=15, plots=True, verbose=False, **aug)
best = ROOT / "data" / "runs" / NAME / "weights" / "best.pt"
shutil.copy(best, ROOT / "data" / "models" / f"{NAME}.pt")
print("saved", ROOT / "data" / "models" / f"{NAME}.pt")
