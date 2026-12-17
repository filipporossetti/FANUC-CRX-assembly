"""Calibrate the wrist USB camera at the view (home) pose on the table holes.

The whole table is in view, so the holes fit the 16 x 9 grid (robot XY from the touch fit,
data/extcam/gridM.npy) only one way. Result: data/calib_wrist.json, pixel (1920 x 1080) -> table XY
with the robot at `ref_pose`. For another pose with the same orientation and height, add the pose's
X/Y shift.

    python tools/wrist_calibrate.py IMAGE.png X Y Z W P R
"""
import json, sys, time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "robot"), str(ROOT / "tools")]
from calib import Calib, _terms  # noqa: E402
from look_calibrate import holes, lattice_match, search  # noqa: E402

NORM = (960.0, 540.0, 960.0, 540.0)


def main():
    img = cv2.imread(sys.argv[1])
    pose = [float(v) for v in sys.argv[2:8]]
    gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    M = np.load(ROOT / "data/extcam/gridM.npy")
    pts = holes(gray)
    # rough guess: image +u ~ robot +X, +v ~ robot -Y, about 2 px/mm, table centre near the image centre
    s = 1.98
    centre = np.array([7.5, 4, 1]) @ M
    guess = np.c_[centre[0] + (pts[:, 0] - 880) / s, centre[1] - (pts[:, 1] - 530) / s]
    guess = search(guess, M, centre)
    for thr in (15, 10, 8, 6, 5):
        near, ok = lattice_match(guess, M, thr)
        P, W = pts[ok], near[ok]
        H, _ = cv2.findHomography(P.astype(np.float32), W.astype(np.float32), cv2.RANSAC, 3.0)
        base = cv2.perspectiveTransform(P[None].astype(np.float32), H)[0]
        C, *_ = np.linalg.lstsq(np.array([_terms(u, v, NORM) for u, v in P]), W - base, rcond=None)
        allb = cv2.perspectiveTransform(pts[None].astype(np.float32), H)[0]
        guess = allb + np.array([_terms(u, v, NORM) for u, v in pts]) @ C
    cal = Calib(H, -166.9, 0, C, NORM)
    res = np.array([np.hypot(*(np.array(cal.to_robot(u, v)) - w)) for (u, v), w in zip(P, W)])
    loo = []
    for i in range(len(P)):
        m = np.ones(len(P), bool); m[i] = False
        Hh, _ = cv2.findHomography(P[m].astype(np.float32), W[m].astype(np.float32), 0)
        b = cv2.perspectiveTransform(P[m][None].astype(np.float32), Hh)[0]
        Cc, *_ = np.linalg.lstsq(np.array([_terms(u, v, NORM) for u, v in P[m]]), W[m] - b, rcond=None)
        loo.append(np.hypot(*(np.array(Calib(Hh, 0, 0, Cc, NORM).to_robot(*P[i])) - W[i])))
    loo = np.array(loo)
    ij = np.rint(np.linalg.solve(M[:2].T, (W - M[2]).T).T).astype(int)
    print(f"holes found {len(pts)}, matched {len(P)} (rows {ij[:,0].min()}..{ij[:,0].max()}, cols {ij[:,1].min()}..{ij[:,1].max()}); "
          f"fit mean {res.mean():.2f} mm max {res.max():.2f}; left-out mean {loo.mean():.2f} mm, 95% {np.percentile(loo,95):.2f}")
    d = {"H": cal.H.tolist(), "z": cal.z, "frame": 0, "corr": cal.corr.tolist(), "norm": list(NORM),
         "ref_pose": pose, "size": [1920, 1080],
         "status": time.strftime("%Y-%m-%d") + f": {len(P)} holes, mean {res.mean():.2f} mm, left-out {loo.mean():.2f} mm"}
    (ROOT / "data/calib_wrist.json").write_text(json.dumps(d, indent=1))
    vis = img.copy()
    for (u, v), w in zip(P, W):
        cv2.circle(vis, (int(u), int(v)), 9, (0, 200, 0), 2)
    for u, v in pts:
        cv2.circle(vis, (int(u), int(v)), 3, (0, 0, 255), -1)
    cv2.imwrite(str(ROOT / "data/calib_wrist_check.png"), vis)
    print("image centre ->", np.round(cal.to_robot(960, 540), 1))


if __name__ == "__main__":
    main()
