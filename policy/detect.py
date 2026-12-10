"""Find the part in a camera image and return its centre in pixels.

Two back-ends behind one function, detect(image) -> list of (u, v, score):
  - "yolo": an Ultralytics YOLO model (.pt) trained on your part. This is the
    real policy once you have labelled images.
  - "blob": a plain OpenCV detector for a dark part on the light plate. It needs
    no training: it is used to test the whole chain today and to pre-label
    images for YOLO training (see make_dataset()).

Usage:
    python policy/detect.py image.png                      # blob back-end
    python policy/detect.py image.png --model runs/gear.pt # YOLO back-end
"""

import argparse
from pathlib import Path

import cv2
import numpy as np


def detect_blob(gray, min_area_frac=0.002, max_area_frac=0.2, dark=80):
    """Dark parts on the light perforated plate. Holes are removed by size."""
    h, w = gray.shape
    blur = cv2.GaussianBlur(gray, (5, 5), 0)
    # Fixed dark threshold: the part is near black, the plate light grey.
    # (Otsu failed when the top of the image was darker: the part merged
    # with the shaded plate edge.)
    mask = ((blur < dark) * 255).astype(np.uint8)
    # Small closing only: joins the tyre treads without merging the part
    # with a table hole next to it (a big kernel shifted the centre).
    mask = cv2.morphologyEx(mask, cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    n, _, stats, cents = cv2.connectedComponentsWithStats(mask)
    out = []
    for i in range(1, n):
        x, y, bw, bh, area = stats[i]
        if not (min_area_frac * h * w <= area <= max_area_frac * h * w):
            continue  # table holes are far smaller than the part
        if x == 0 or y == 0 or x + bw >= w or y + bh >= h:
            continue  # touches the image border: plate edge, not a part
        fill = area / float(bw * bh)
        out.append((float(cents[i][0]), float(cents[i][1]), float(fill), (int(x), int(y), int(bw), int(bh))))
    out.sort(key=lambda d: -d[2])
    return out


class Detector:
    def __init__(self, model=None, conf=0.5):
        self.model = None
        self.conf = conf
        if model:
            from ultralytics import YOLO  # imported only when a model is used
            self.model = YOLO(model)

    def __call__(self, gray):
        """gray: HxW uint8. Returns [(u, v, score, (x, y, w, h)), ...], best first."""
        if self.model is None:
            return detect_blob(gray)
        rgb = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        res = self.model.predict(rgb, conf=self.conf, verbose=False)[0]
        out = []
        for b in res.boxes:
            x1, y1, x2, y2 = b.xyxy[0].tolist()
            out.append(((x1 + x2) / 2, (y1 + y2) / 2, float(b.conf[0]),
                        (int(x1), int(y1), int(x2 - x1), int(y2 - y1))))
        out.sort(key=lambda d: -d[2])
        return out


def make_dataset(images, out_dir, class_id=0):
    """Pre-label images with the blob detector in YOLO format, to check and fix by hand."""
    out = Path(out_dir)
    (out / "images").mkdir(parents=True, exist_ok=True)
    (out / "labels").mkdir(parents=True, exist_ok=True)
    for p in images:
        gray = cv2.imread(str(p), cv2.IMREAD_GRAYSCALE)
        h, w = gray.shape
        dets = detect_blob(gray)
        cv2.imwrite(str(out / "images" / (Path(p).stem + ".png")), gray)
        with open(out / "labels" / (Path(p).stem + ".txt"), "w") as f:
            for (_, _, _, (x, y, bw, bh)) in dets[:1]:
                f.write(f"{class_id} {(x + bw / 2) / w:.6f} {(y + bh / 2) / h:.6f} {bw / w:.6f} {bh / h:.6f}\n")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("image")
    ap.add_argument("--model", help="YOLO .pt file; without it the blob detector is used")
    ap.add_argument("--save", help="write an annotated copy here")
    args = ap.parse_args()
    gray = cv2.imread(args.image, cv2.IMREAD_GRAYSCALE)
    dets = Detector(args.model)(gray)
    for u, v, s, box in dets:
        print(f"u={u:.1f} v={v:.1f} score={s:.2f} box={box}")
    if not dets:
        print("nothing found")
    if args.save:
        vis = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        for u, v, s, (x, y, bw, bh) in dets:
            cv2.rectangle(vis, (x, y), (x + bw, y + bh), (0, 0, 255), 3)
            cv2.drawMarker(vis, (int(u), int(v)), (0, 255, 0), cv2.MARKER_CROSS, 40, 3)
        cv2.imwrite(args.save, vis)


if __name__ == "__main__":
    main()
