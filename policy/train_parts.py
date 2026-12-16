"""Train the part detector. Default: 3 classes (base, ring, hex) on data/yolo_parts3 -> data/models/parts3.pt
   (export first: labels.export('data/yolo_parts3'))."""
import sys
import shutil
from pathlib import Path

from ultralytics import YOLO

ROOT = Path(__file__).resolve().parents[1]
NAME = sys.argv[1] if len(sys.argv) > 1 else "parts3"
data = ROOT / "data" / ("yolo_parts3" if NAME == "parts3" else "yolo_parts") / "parts.yaml"
model = YOLO("yolo11s.pt")
model.train(data=str(data), imgsz=960, epochs=120, batch=8, device="mps", project=str(ROOT / "data" / "runs"),
            name=NAME, exist_ok=True, patience=40, seed=0,
            degrees=180, fliplr=0.5, flipud=0.5, hsv_h=0, hsv_s=0, hsv_v=0.35, scale=0.25, translate=0.1,
            mosaic=1.0, close_mosaic=15, plots=True, verbose=False)
best = ROOT / "data" / "runs" / NAME / "weights" / "best.pt"
shutil.copy(best, ROOT / "data" / "models" / f"{NAME}.pt")
print("saved", ROOT / "data" / "models" / f"{NAME}.pt")
