"""Train a YOLO detector for the gear from the robot's own snaps.

Steps:
  1. label every real image with the blob detector (policy/detect.py);
     check the contact sheet it writes before trusting the model
  2. validation = real images at held-out gear positions (never seen in training,
     duplicates of the same pose stay on the same side)
  3. training = the other real images + synthetic ones: gear crops pasted at
     random positions/rotations/brightness on an empty plate (the per-pixel
     median of all full-size snaps: the camera is fixed, the gear moves)
  4. fine-tune yolo11n on it and copy best.pt to --out

    python policy/train_yolo.py                       # data/snaps + data/calib
    python policy/train_yolo.py --epochs 80 --synth 400
"""

import argparse
import glob
import random
import shutil
import sys
from pathlib import Path

import cv2
import numpy as np

sys.path.insert(0, str(Path(__file__).parent))
from detect import detect_blob  # noqa: E402

ROOT = Path(__file__).resolve().parent.parent


def load_real(patterns):
    items = []
    for pat in patterns:
        for p in sorted(glob.glob(str(ROOT / pat))):
            g = cv2.imread(p, cv2.IMREAD_GRAYSCALE)
            d = detect_blob(g)
            if not d:
                print(f"  no gear found, skipped: {p}")
                continue
            items.append({"path": p, "gray": g, "box": d[0][3]})
    return items


def pose_key(it):
    """Same gear position (in relative coords) -> same key, so duplicates are split together."""
    h, w = it["gray"].shape
    x, y, bw, bh = it["box"]
    return (round((x + bw / 2) / w * 20), round((y + bh / 2) / h * 20))


def yolo_line(box, w, h):
    x, y, bw, bh = box
    return f"0 {(x + bw / 2) / w:.6f} {(y + bh / 2) / h:.6f} {bw / w:.6f} {bh / h:.6f}\n"


def write(split_dir, name, img, boxes):
    h, w = img.shape[:2]
    cv2.imwrite(str(split_dir / "images" / f"{name}.png"), img)
    with open(split_dir / "labels" / f"{name}.txt", "w") as f:
        for b in boxes:
            f.write(yolo_line(b, w, h))


def gear_crop(it, pad=6):
    """Crop of the gear plus a soft circular alpha mask (the hole shows plate, like reality)."""
    g = it["gray"]
    x, y, bw, bh = it["box"]
    x0, y0 = max(x - pad, 0), max(y - pad, 0)
    x1, y1 = min(x + bw + pad, g.shape[1]), min(y + bh + pad, g.shape[0])
    crop = g[y0:y1, x0:x1].copy()
    mask = np.zeros_like(crop, np.float32)
    cx, cy = x + bw / 2 - x0, y + bh / 2 - y0
    cv2.circle(mask, (int(cx), int(cy)), int(max(bw, bh) / 2 + 2), 1.0, -1)
    mask = cv2.GaussianBlur(mask, (7, 7), 0)
    return crop, mask


def synth(bg, crops, rng):
    img = bg.astype(np.float32).copy()
    H, W = img.shape
    crop, mask = crops[rng.randrange(len(crops))]
    ang = rng.uniform(0, 360)
    s = rng.uniform(0.92, 1.08)
    ch, cw = crop.shape
    M = cv2.getRotationMatrix2D((cw / 2, ch / 2), ang, s)
    crop_r = cv2.warpAffine(crop, M, (cw, ch), borderMode=cv2.BORDER_REPLICATE).astype(np.float32)
    mask_r = cv2.warpAffine(mask, M, (cw, ch))
    crop_r = np.clip(crop_r * rng.uniform(0.8, 1.2) + rng.uniform(-15, 15), 0, 255)
    # keep fully inside the plate area (the blob detector also refuses border parts)
    x = rng.randrange(20, W - cw - 20)
    y = rng.randrange(20, H - ch - 20)
    roi = img[y:y + ch, x:x + cw]
    img[y:y + ch, x:x + cw] = roi * (1 - mask_r) + crop_r * mask_r
    # global lighting change + noise, like the real snaps
    img = img * rng.uniform(0.85, 1.1) + rng.uniform(-10, 10)
    img += np.random.default_rng(rng.randrange(1 << 30)).normal(0, 2.5, img.shape)
    img = np.clip(img, 0, 255).astype(np.uint8)
    ys, xs = np.nonzero(mask_r > 0.5)
    box = (x + int(xs.min()), y + int(ys.min()), int(xs.max() - xs.min()), int(ys.max() - ys.min()))
    return img, box


def build(items, out, n_val_poses, n_synth, seed):
    rng = random.Random(seed)
    if out.exists():
        shutil.rmtree(out)
    for s in ("train", "val"):
        (out / s / "images").mkdir(parents=True)
        (out / s / "labels").mkdir(parents=True)

    poses = sorted({pose_key(it) for it in items})
    rng.shuffle(poses)
    val_poses = set(poses[:n_val_poses])
    train, val = [], []
    for it in items:
        (val if pose_key(it) in val_poses else train).append(it)
    for it in train:
        write(out / "train", "real_" + Path(it["path"]).stem, it["gray"], [it["box"]])
    for it in val:
        write(out / "val", "real_" + Path(it["path"]).stem, it["gray"], [it["box"]])

    # empty plate: median of full-size snaps (gear at different places in each)
    full = [it for it in items if it["gray"].shape == items[0]["gray"].shape and it["gray"].shape[1] > 1000]
    uniq = {pose_key(it): it for it in full}.values()
    bg = np.median(np.stack([it["gray"] for it in uniq]), axis=0).astype(np.uint8)
    cv2.imwrite(str(out / "background.png"), bg)
    if len(uniq) < 5:
        print("  warning: few distinct poses, the median background may still show the gear")

    crops = [gear_crop(it) for it in train if it["gray"].shape == bg.shape]
    for i in range(n_synth):
        img, box = synth(bg, crops, rng)
        write(out / "train", f"synth_{i:04d}", img, [box])

    (out / "gear.yaml").write_text(f"path: {out}\ntrain: train/images\nval: val/images\nnames:\n  0: gear\n")
    print(f"  poses: {len(poses)} ({len(val_poses)} held out for val)")
    print(f"  train: {len(train)} real + {n_synth} synthetic, val: {len(val)} real")
    return out / "gear.yaml"


def contact_sheet(split_dir, dst, n=20):
    ims = sorted((split_dir / "images").glob("*.png"))
    ims = ims[:: max(1, len(ims) // n)][:n]
    tiles = []
    for p in ims:
        im = cv2.cvtColor(cv2.imread(str(p), 0), cv2.COLOR_GRAY2BGR)
        h, w = im.shape[:2]
        for line in open(split_dir / "labels" / (p.stem + ".txt")):
            _, cx, cy, bw, bh = map(float, line.split())
            cv2.rectangle(im, (int((cx - bw / 2) * w), int((cy - bh / 2) * h)),
                          (int((cx + bw / 2) * w), int((cy + bh / 2) * h)), (0, 0, 255), max(2, w // 200))
        tiles.append(cv2.resize(im, (318, 256)))
    while len(tiles) % 5:
        tiles.append(np.zeros_like(tiles[0]))
    cv2.imwrite(str(dst), np.vstack([np.hstack(tiles[i:i + 5]) for i in range(0, len(tiles), 5)]))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--images", nargs="+", default=["data/snaps/*.png", "data/calib/*.png"])
    ap.add_argument("--dataset", default="data/yolo_gear")
    ap.add_argument("--val-poses", type=int, default=3)
    ap.add_argument("--synth", type=int, default=300)
    ap.add_argument("--base", default="yolo11n.pt")
    ap.add_argument("--epochs", type=int, default=60)
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--device", default="mps", help="mps (Mac), 0 (CUDA), cpu")
    ap.add_argument("--out", default="data/models/gear.pt")
    ap.add_argument("--seed", type=int, default=0)
    args = ap.parse_args()

    print("labelling real images with the blob detector")
    items = load_real(args.images)
    ds = ROOT / args.dataset
    data_yaml = build(items, ds, args.val_poses, args.synth, args.seed)
    contact_sheet(ds / "train", ds / "check_train.jpg")
    contact_sheet(ds / "val", ds / "check_val.jpg")
    print(f"  check the labels: {ds / 'check_train.jpg'}, {ds / 'check_val.jpg'}")

    from ultralytics import YOLO
    model = YOLO(args.base)
    model.train(
        data=str(data_yaml), epochs=args.epochs, imgsz=args.imgsz, device=args.device,
        batch=16, seed=args.seed, project=str(ROOT / "data/runs"), name="gear", exist_ok=True,
        # grayscale camera, fixed top-down view: no colour jitter, flips/rotations are fine
        hsv_h=0, hsv_s=0, hsv_v=0.3, fliplr=0.5, flipud=0.5, degrees=180, mosaic=1.0,
        plots=True, verbose=False,
    )
    best = ROOT / "data/runs/gear/weights/best.pt"
    out = ROOT / args.out
    out.parent.mkdir(parents=True, exist_ok=True)
    shutil.copy(best, out)
    print(f"model: {out}")
    m = YOLO(str(out)).val(data=str(data_yaml), imgsz=args.imgsz, device=args.device, verbose=False)
    print(f"val mAP50={m.box.map50:.3f} mAP50-95={m.box.map:.3f} P={m.box.mp:.3f} R={m.box.mr:.3f}")


if __name__ == "__main__":
    main()
