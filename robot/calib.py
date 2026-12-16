"""Pixel -> robot XY calibration for a camera that always shoots from the same Snap pose.

The table is flat, so a homography maps image pixels to table coordinates.
Collect 6 or more pairs: the part's centre in the image (pixels) and the
robot's tool point on the part's centre (mm, read from the controller).

Collect (read-only on the robot):
    python robot/calib.py collect --out robot/calib_points.csv
  For each point:
    1. put the part somewhere new on the plate, run the snap on the robot
       (Snap position + Find, or the PHYS_YOLO program up to the WAIT)
    2. press Enter: the script downloads the image and finds the part
    3. hand-guide the closed gripper tip onto the part's centre, press Enter:
       the script reads the robot position (User Frame 0 must be active)

Fit and check:
    python robot/calib.py fit robot/calib_points.csv --out robot/calib.json
"""

import argparse
import csv
import json
import re
import sys
from pathlib import Path

import cv2
import numpy as np

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
sys.path.insert(0, str(HERE.parent / "policy"))


def read_robot_xy(robot, want_tool=1):
    """Tool point in World (User Frame 0), from /md/curpos.dg (GET only).

    The World block is used whatever user frame is active on the tablet, so a
    jog in User Frame 4 is fine. The tool frame must be the gripper (UT 1).
    """
    txt = re.sub(r"<[^>]*>", "", robot.get("/md/curpos.dg").text)
    m = re.search(r"Tool #:\s*(\d+)", txt)
    tool = int(m.group(1)) if m else None
    if tool != want_tool:
        raise RuntimeError(f"Tool Frame {tool} is active on the robot, expected {want_tool}.")
    blk = txt.split("CURRENT WORLD POSITION:")[1]
    val = {k: float(re.search(rf"{k}:\s*(-?[\d.]+)", blk).group(1)) for k in "XYZ"}
    return val["X"], val["Y"], val["Z"]


def _terms(u, v, norm=(636.0, 512.0, 636.0, 512.0)):
    """Cubic terms of the normalised pixel position (for the lens-distortion correction)."""
    x, y = (u - norm[0]) / norm[2], (v - norm[1]) / norm[3]
    return np.array([1, x, y, x * x, x * y, y * y, x ** 3, x * x * y, x * y * y, y ** 3])


class Calib:
    def __init__(self, H, z, frame=0, corr=None, norm=None):
        self.norm = tuple(norm) if norm else (636.0, 512.0, 636.0, 512.0)
        self.H = np.asarray(H, dtype=float)
        self.z = z          # pick height in the same frame (mm), from the points
        self.frame = frame
        self.corr = None if corr is None else np.asarray(corr, dtype=float)   # 10x2, mm

    def to_robot(self, u, v):
        p = self.H @ np.array([u, v, 1.0])
        x, y = p[0] / p[2], p[1] / p[2]
        if self.corr is not None:
            dx, dy = _terms(u, v, self.norm) @ self.corr
            x, y = x + dx, y + dy
        return float(x), float(y)

    def save(self, path):
        Path(path).write_text(json.dumps({"H": self.H.tolist(), "z": self.z, "frame": self.frame}, indent=2))

    @classmethod
    def load(cls, path):
        d = json.loads(Path(path).read_text())
        return cls(d["H"], d.get("z", 0), d.get("frame", 0), d.get("corr"), d.get("norm"))


def fit(rows, model="affine"):
    """Fit pixel -> robot XY.

    affine (default): 6 parameters. The camera looks almost straight down,
    so perspective is negligible and this stays stable with few points.
    homography: 8 parameters, adds perspective; use it with 10+ points.
    With the first 6 real points the homography fitted them to 1.4 mm but
    missed left-out points by up to 22 mm, the affine by 6 mm at most.
    """
    px = np.array([[r["u"], r["v"]] for r in rows], dtype=float)
    mm = np.array([[r["X"], r["Y"]] for r in rows], dtype=float)
    if len(rows) < 4:
        raise SystemExit("Need at least 4 points (6+ recommended).")
    if model == "homography":
        H, _ = cv2.findHomography(px, mm, 0)
    else:
        A = np.c_[px, np.ones(len(px))]
        M, *_ = np.linalg.lstsq(A, mm, rcond=None)
        H = np.vstack([M.T, [0.0, 0.0, 1.0]])
    cal = Calib(H, float(np.mean([r["Z"] for r in rows])))
    err = [np.hypot(*(np.array(cal.to_robot(*p)) - q)) for p, q in zip(px, mm)]
    return cal, err


def leave_one_out(rows, model="affine"):
    """Error on each point when it is left out of the fit: a fair accuracy estimate."""
    out = []
    for i, r in enumerate(rows):
        cal, _ = fit([q for j, q in enumerate(rows) if j != i], model)
        out.append(float(np.hypot(*(np.array(cal.to_robot(r["u"], r["v"])) - [r["X"], r["Y"]]))))
    return out


def cmd_collect(args):
    import yaml
    from fanuc_snap import Robot
    from detect import Detector
    robot = Robot(yaml.safe_load(open(HERE / "config.yaml")))
    det = Detector(args.model)
    out = Path(args.out)
    new = not out.exists()
    with open(out, "a", newline="") as f:
        w = csv.DictWriter(f, fieldnames=["u", "v", "X", "Y", "Z"])
        if new:
            w.writeheader()
        while True:
            if input("\nPart placed and snap taken? Enter = yes, q = quit: ").strip().lower() == "q":
                break
            info = robot.status()
            dets = det(np.array(robot.image(info)))
            if not dets:
                print("  no part found in the image, try again")
                continue
            u, v = dets[0][:2]
            print(f"  part at pixel u={u:.1f} v={v:.1f}  (snap {info.get('time')})")
            input("  Now put the closed gripper tip on the part centre, then Enter: ")
            X, Y, Z = read_robot_xy(robot)
            w.writerow({"u": round(u, 2), "v": round(v, 2), "X": X, "Y": Y, "Z": Z})
            f.flush()
            print(f"  saved: robot X={X:.2f} Y={Y:.2f} Z={Z:.2f}")


def cmd_fit(args):
    rows = [{k: float(v) for k, v in r.items()} for r in csv.DictReader(open(args.points))]
    cal, err = fit(rows, args.model)
    loo = leave_one_out(rows, args.model) if len(rows) > 4 else [float("nan")] * len(rows)
    for r, e, l in zip(rows, err, loo):
        print(f"  u={r['u']:7.1f} v={r['v']:7.1f} -> fit error {e:5.2f} mm, left-out error {l:5.2f} mm")
    print(f"fit: mean {np.mean(err):.2f} mm, max {np.max(err):.2f} mm | left-out: mean {np.mean(loo):.2f} mm,"
          f" max {np.max(loo):.2f} mm | pick Z {cal.z:.1f} mm")
    cal.save(args.out)
    print(f"saved {args.out}")


def main():
    ap = argparse.ArgumentParser()
    sub = ap.add_subparsers(dest="cmd", required=True)
    c = sub.add_parser("collect")
    c.add_argument("--out", default=str(HERE / "calib_points.csv"))
    c.add_argument("--model", help="YOLO .pt (default: blob detector)")
    c.set_defaults(fn=cmd_collect)
    f = sub.add_parser("fit")
    f.add_argument("points")
    f.add_argument("--out", default=str(HERE / "calib.json"))
    f.add_argument("--model", choices=["affine", "homography"], default="affine")
    f.set_defaults(fn=cmd_fit)
    args = ap.parse_args()
    args.fn(args)


if __name__ == "__main__":
    main()
