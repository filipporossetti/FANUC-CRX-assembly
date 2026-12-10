"""Snap -> detect -> pixel to robot XY -> send target. Runs on the PC.

Loop:
  1. wait until the robot takes a new picture (PHYS_YOLO runs Find at Snap)
  2. download it, find the part (YOLO model, or the blob detector)
  3. convert the part centre to robot X, Y with robot/calib.json
  4. write R[32]=dX, R[33]=dY (from the taught pick point), R[31]=1 (only with --send)

Without --send it only prints what it would send: use that first.

    python policy/pick_server.py                       # dry run, blob detector
    python policy/pick_server.py --model gear.pt       # dry run, YOLO
    python policy/pick_server.py --model gear.pt --send
"""

import argparse
import sys
import time
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT / "robot"))
sys.path.insert(0, str(ROOT / "policy"))
from calib import Calib  # noqa: E402
from detect import Detector  # noqa: E402
from fanuc_snap import Robot  # noqa: E402
import fanuc_send  # noqa: E402


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--model", help="YOLO .pt; default is the blob detector")
    ap.add_argument("--calib", default=str(ROOT / "robot" / "calib.json"))
    ap.add_argument("--send", action="store_true", help="really write the target to the robot")
    ap.add_argument("--save", default=str(ROOT / "data" / "snaps"), help="keep every image here")
    args = ap.parse_args()

    cfg = yaml.safe_load(open(ROOT / "robot" / "config.yaml"))
    limits = (tuple(cfg["plate_x"]), tuple(cfg["plate_y"]))
    robot, det, cal = Robot(cfg), Detector(args.model), Calib.load(args.calib)
    save = Path(args.save)
    save.mkdir(parents=True, exist_ok=True)

    last = robot.status().get("ustick")
    print(f"waiting for snaps ({'SEND' if args.send else 'dry run'})")
    while True:
        info = robot.wait_new_snap(last)
        last = info["ustick"]
        t0 = time.time()
        img = robot.image(info)
        img.save(save / f"{int(time.time())}.png")
        dets = det(np.array(img))
        if not dets:
            print("no part found")
            continue
        u, v, score = dets[0][:3]
        x, y = cal.to_robot(u, v)
        print(f"part at px ({u:.0f},{v:.0f}) score {score:.2f} -> X={x:.1f} Y={y:.1f}  ({time.time() - t0:.1f}s)")
        if args.send:
            pick_xy = fanuc_send.taught_pick(robot)
            fanuc_send.send_target(robot, x, y, limits, pick_xy)
            print(f"  sent dX={x - pick_xy[0]:.1f} dY={y - pick_xy[1]:.1f}")


if __name__ == "__main__":
    main()
