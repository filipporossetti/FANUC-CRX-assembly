"""Calibrate the wrist camera's "look from straight above" pose with the table holes.

The robot goes to the look pose above the middle of the table, takes a picture, and the holes in it
are matched to the hole grid (robot XY from the touch fit, data/extcam/gridM.npy). Result:
data/calib_look.json (pixel -> table XY at the reference pose) and look.offset in config.yaml.

    python tools/look_calibrate.py           # moves the robot (PC_SERVER must be running)
    python tools/look_calibrate.py IMG.png   # only fit on a saved picture taken at the reference pose
"""
import json, re, sys, time
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "robot")]
import fanuc_cmd  # noqa: E402
from calib import Calib, _terms  # noqa: E402

REF = (-27.7, -594.3)        # middle of the table (hole 7,4)
NORM = (636.0, 512.0, 636.0, 512.0)


def holes(gray):
    """Table holes: small round dark spots on the bright plate."""
    bg = cv2.medianBlur(gray, 41)
    m = (cv2.subtract(bg, gray) > 30).astype(np.uint8)
    n, _, st, cen = cv2.connectedComponentsWithStats(m)
    out = []
    for k in range(1, n):
        x, y, w, h, a = st[k]
        if 12 <= a <= 900 and 0.5 < w / h < 2 and a > 0.45 * w * h:
            out.append(cen[k])
    return np.array(out)


def grab(cmd):
    before = cmd.robot.status().get("ustick")
    cmd.snap()
    info = cmd.robot.wait_new_snap(before, timeout=40)
    if info is None:
        raise TimeoutError("no new picture")
    img = cmd.robot.image(info)
    from PIL import Image
    if 600 < img.width < 1000:
        img = img.resize((img.width * 2, img.height * 2), Image.BICUBIC)
    return np.array(img)


def fit(gray, pose_ref, cfg):
    M = np.load(ROOT / "data/extcam/gridM.npy")
    grid = {(i, j): np.array([i, j, 1.0]) @ M for i in range(16) for j in range(9)}
    G = np.array(list(grid.values()))
    pts = holes(gray)
    # first guess: the photo-pose calibration, moved with the pose and shrunk by the lower height
    wide = Calib.load(ROOT / "data/calib_wide/calib_wide.json")
    sp = cfg["snap_pose"]
    foot = np.array(wide.to_robot(636, 512))
    s = (630 - (sp[2] - cfg["look"]["z"])) / 630
    shift = np.array(pose_ref[:2]) - np.array(sp[:2])
    guess = np.array([foot + shift + (np.array(wide.to_robot(u, v)) - foot) * s for u, v in pts])
    for thr in (20, 12, 8, 6):
        d = np.linalg.norm(guess[:, None] - G[None], axis=2)
        k = d.argmin(1)
        ok = d[np.arange(len(pts)), k] < thr
        P, W = pts[ok], G[k[ok]]
        H, _ = cv2.findHomography(P.astype(np.float32), W.astype(np.float32), cv2.RANSAC, 4.0)
        base = cv2.perspectiveTransform(P[None].astype(np.float32), H)[0]
        T = np.array([_terms(u, v, NORM) for u, v in P])
        C, *_ = np.linalg.lstsq(T, W - base, rcond=None)
        allb = cv2.perspectiveTransform(pts[None].astype(np.float32), H)[0]
        guess = allb + np.array([_terms(u, v, NORM) for u, v in pts]) @ C
    cal = Calib(H, cfg["task"]["table_z"], 0, C, NORM)
    res = np.array([np.hypot(*(np.array(cal.to_robot(u, v)) - w)) for (u, v), w in zip(P, W)])
    # leave-one-out on a subset, to check it predicts holes it was not fitted on
    loo = []
    for i in range(0, len(P), max(1, len(P) // 25)):
        m = np.ones(len(P), bool); m[i] = False
        Hh, _ = cv2.findHomography(P[m].astype(np.float32), W[m].astype(np.float32), 0)
        b = cv2.perspectiveTransform(P[m][None].astype(np.float32), Hh)[0]
        Cc, *_ = np.linalg.lstsq(np.array([_terms(u, v, NORM) for u, v in P[m]]), W[m] - b, rcond=None)
        c2 = Calib(Hh, 0, 0, Cc, NORM)
        loo.append(np.hypot(*(np.array(c2.to_robot(*P[i])) - W[i])))
    return cal, len(pts), len(P), res, np.array(loo)


def main():
    cmd = fanuc_cmd.load(dry_run=False)
    cfg = cmd.cfg
    if len(sys.argv) > 1:
        gray = cv2.imread(sys.argv[1], 0)
        pose_ref = cmd.look_pose(*REF)
    else:
        cmd.goto_home()
        pose_ref = cmd.goto_look(*REF)
        time.sleep(1.0)
        gray = grab(cmd)
        out = ROOT / "data/calib_look_ref.png"
        cv2.imwrite(str(out), gray)
        print("picture", out, gray.shape)
    cal, nb, nm, res, loo = fit(gray, pose_ref, cfg)
    print(f"holes found {nb}, matched {nm}; fit mean {res.mean():.2f} mm, max {res.max():.2f}; "
          f"left-out mean {loo.mean():.2f} mm, max {loo.max():.2f}")
    centre = np.array(cal.to_robot(636, 512))
    offset = np.array(pose_ref[:2]) - centre
    d = {"H": cal.H.tolist(), "z": cal.z, "frame": 0, "corr": cal.corr.tolist(), "norm": list(NORM),
         "ref_pose": [round(v, 3) for v in pose_ref], "offset": offset.round(2).tolist(),
         "status": time.strftime("%Y-%m-%d") + f": {nm} holes, mean {res.mean():.2f} mm, left-out {loo.mean():.2f} mm"}
    (ROOT / "data/calib_look.json").write_text(json.dumps(d, indent=1))
    y = (ROOT / "robot/config.yaml").read_text()
    y = re.sub(r"  offset: \[[^\]]*\]", f"  offset: [{offset[0]:.2f}, {offset[1]:.2f}]", y, count=1)
    (ROOT / "robot/config.yaml").write_text(y)
    print("saved data/calib_look.json; look.offset =", offset.round(2).tolist())
    if len(sys.argv) == 1:
        cmd.goto_home()


if __name__ == "__main__":
    main()
