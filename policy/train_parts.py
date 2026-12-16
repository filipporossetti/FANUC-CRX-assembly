"""Train the part detector (5 classes) on data/yolo_parts. Output: data/models/parts.pt"""
import shutil
from pathlib import Path

from ultralytics import YOLO

ROOT = Path(__file__).resolve().parents[1]
data = ROOT / "data" / "yolo_parts" / "parts.yaml"
model = YOLO("yolo11s.pt")
model.train(data=str(data), imgsz=960, epochs=120, batch=8, device="mps", project=str(ROOT / "data" / "runs"),
            name="parts", exist_ok=True, patience=40, seed=0,
            degrees=180, fliplr=0.5, flipud=0.5, hsv_h=0, hsv_s=0, hsv_v=0.35, scale=0.25, translate=0.1,
            mosaic=1.0, close_mosaic=15, plots=True, verbose=False)
best = ROOT / "data" / "runs" / "parts" / "weights" / "best.pt"
shutil.copy(best, ROOT / "data" / "models" / "parts.pt")
print("saved", ROOT / "data" / "models" / "parts.pt")
