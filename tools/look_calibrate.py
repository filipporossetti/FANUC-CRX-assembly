"""Calibrate the wrist camera's "look from straight above" pose with the table holes.

The robot goes to the look pose above the middle of the table, takes a picture, and the holes in it
are matched to the hole grid (robot XY from the touch fit, data/extcam/gridM.npy). Result:
data/calib_look.json (pixel -> table XY at the reference pose) and look.offset in config.yaml.

    python tools/look_calibrate.py           # moves the robot (PC_SERVER must be running)

Step 1 at the photo pose (whole table in view: the hole grid fits only one way, even if the camera was
remounted), step 2 at the look pose above the middle of the table, guessed from step 1.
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


def lattice_match(xy, M, thr=8.0):
    """Indices (i, j) of the grid hole nearest to each table point, and whether it is close enough."""
    A = np.linalg.solve(M[:2].T, (xy - M[2]).T).T          # table XY -> fractional (i, j)
    ij = np.rint(A)
    ok = (ij[:, 0] >= 0) & (ij[:, 0] <= 15) & (ij[:, 1] >= 0) & (ij[:, 1] <= 8)
    near = np.c_[ij, np.ones(len(ij))] @ M
    ok &= np.linalg.norm(near - xy, axis=1) < thr
    return near, ok


def search(guess, M, around):
    """The old calibration may be off (camera remounted): try small shifts, turns and scales of the
    guess about `around` and keep the one that puts the most holes on the grid."""
    best = (-1, None)
    for sc in (0.9, 0.95, 1.0, 1.05, 1.1):
        for rot in np.radians(np.arange(-8, 8.1, 2)):
            R = np.array([[np.cos(rot), -np.sin(rot)], [np.sin(rot), np.cos(rot)]])
            g0 = around + (guess - around) @ R.T * sc
            for dx in range(-100, 101, 8):
                for dy in range(-100, 101, 8):
                    g = g0 + [dx, dy]
                    _, ok = lattice_match(g, M, 10)
                    n = int(ok.sum())
                    if n > best[0]:
                        best = (n, g)
    return best[1]


def fit(gray, pose_ref, cfg, guess_fn, search_first=False):
    M = np.load(ROOT / "data/extcam/gridM.npy")
    pts = holes(gray)
    guess = np.array([guess_fn(u, v) for u, v in pts])
    if search_first:
        guess = search(guess, M, np.array(guess_fn(636, 512)))
    for thr in (15, 10, 8, 6):
        near, ok = lattice_match(guess, M, thr)
        P, W = pts[ok], near[ok]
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


def as_dict(cal, pose, nm, res, loo):
    return {"H": cal.H.tolist(), "z": cal.z, "frame": 0, "corr": cal.corr.tolist(), "norm": list(NORM),
            "ref_pose": [round(v, 3) for v in pose],
            "status": time.strftime("%Y-%m-%d") + f": {nm} holes, mean {res.mean():.2f} mm, left-out {loo.mean():.2f} mm"}


def report(tag, nb, nm, res, loo):
    print(f"{tag}: holes found {nb}, matched {nm}; fit mean {res.mean():.2f} mm, max {res.max():.2f}; "
          f"left-out mean {loo.mean():.2f} mm, max {loo.max():.2f}", flush=True)


def main():
    cmd = fanuc_cmd.load(dry_run=False)
    cfg = cmd.cfg
    sp = cfg["snap_pose"]
    old = Calib.load(ROOT / "data/calib_wide/calib_wide.json")

    # 1) photo pose: the whole table is in view, so the holes can only fit the grid one way
    cmd.goto_home()
    cmd.move_joints(cfg["snap_joints"])
    time.sleep(1.0)
    g1 = grab(cmd)
    cv2.imwrite(str(ROOT / "data/calib_wide/wide_remount.png"), g1)
    wide, nb, nm, res, loo = fit(g1, sp, cfg, old.to_robot, search_first=True)
    report("photo pose", nb, nm, res, loo)
    bak = ROOT / "data/calib_wide/calib_wide_before_remount.json"
    if not bak.exists():
        bak.write_text((ROOT / "data/calib_wide/calib_wide.json").read_text())
    (ROOT / "data/calib_wide/calib_wide.json").write_text(json.dumps(as_dict(wide, sp, nm, res, loo), indent=1))

    # 2) look pose above the middle of the table: guess from step 1 (moved, and shrunk by the lower height)
    foot = np.array(wide.to_robot(636, 512))
    s = (630 - (sp[2] - cfg["look"]["z"])) / 630
    first = cmd.look_pose(*REF)
    shift0 = np.array(first[:2]) - np.array(sp[:2])
    # the image centre is where the camera looks: put it on REF exactly
    pose_ref = list(first)
    pose_ref[0] -= (foot + shift0)[0] - REF[0]
    pose_ref[1] -= (foot + shift0)[1] - REF[1]
    cmd.send(fanuc_cmd.LINEAR, pose_ref)
    time.sleep(1.0)
    g2 = grab(cmd)
    cv2.imwrite(str(ROOT / "data/calib_look_ref.png"), g2)
    shift = np.array(pose_ref[:2]) - np.array(sp[:2])
    guess = lambda u, v: foot + shift + (np.array(wide.to_robot(u, v)) - foot) * s
    cal, nb, nm, res, loo = fit(g2, pose_ref, cfg, guess)
    report("look pose", nb, nm, res, loo)
    offset = np.array(pose_ref[:2]) - np.array(cal.to_robot(636, 512))
    d = as_dict(cal, pose_ref, nm, res, loo)
    d["offset"] = offset.round(2).tolist()
    (ROOT / "data/calib_look.json").write_text(json.dumps(d, indent=1))
    y = (ROOT / "robot/config.yaml").read_text()
    y = re.sub(r"  offset: \[[^\]]*\]", f"  offset: [{offset[0]:.2f}, {offset[1]:.2f}]", y, count=1)
    (ROOT / "robot/config.yaml").write_text(y)
    print("saved data/calib_look.json; look.offset =", offset.round(2).tolist(), flush=True)
    cmd.goto_home()


if __name__ == "__main__":
    main()
