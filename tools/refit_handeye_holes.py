"""Refit the wrist camera calibration on the table holes seen in the saved calibration photos
(data/camera/calib/NN.jpg + NN_pose.json). No robot motion.

Every hole is a fixed point on the table (z = table_z). Unknowns: camera-to-tool pose X (6), lens distortion
k1, k2, and each hole's X, Y. Minimises the pixel error of every hole in every photo.
    .venv/bin/python tools/refit_handeye_holes.py
Writes data/camera/handeye.json (old one kept as handeye_parts.json).
"""
import glob
import json
import sys
from pathlib import Path

import cv2
import numpy as np
from scipy.optimize import least_squares
from scipy.sparse import lil_matrix

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / "gui"), str(ROOT / "policy")]
import orbcam  # noqa: E402
import yaml  # noqa: E402

TABLE_Z = yaml.safe_load(open(ROOT / "robot" / "config.yaml"))["task"]["table_z"]


def holes(img):
    g = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
    bg = cv2.medianBlur(g, 31)
    m = (cv2.subtract(bg, g) > 35).astype(np.uint8)
    n, lab, st, cen = cv2.connectedComponentsWithStats(m)
    out = []
    for i in range(1, n):
        x, y, w, h, a = st[i]
        if 15 < a < 300 and max(w, h) < 22 and min(w, h) >= 3:
            out.append(cen[i])
    return np.array(out)


def rotvec(R):
    a = np.arccos(np.clip((np.trace(R) - 1) / 2, -1, 1))
    if a < 1e-9:
        return np.zeros(3)
    return a / (2 * np.sin(a)) * np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]])


def project(Xm, k, intr, Tinv_list, W):
    """W (N,3) world points; returns per frame (N,2) pixels."""
    out = []
    for Ti in Tinv_list:
        M = np.linalg.inv(Xm) @ Ti
        P = (M[:3, :3] @ W.T).T + M[:3, 3]
        x, y = P[:, 0] / P[:, 2], P[:, 1] / P[:, 2]
        r2 = x * x + y * y
        f = 1 + k[0] * r2 + k[1] * r2 * r2
        out.append(np.c_[x * f * intr["fx"] + intr["cx"], y * f * intr["fy"] + intr["cy"]])
    return out


def main():
    he0 = orbcam.HandEye.load(ROOT / "data" / "camera" / "handeye.json")
    intr = he0.intr
    files = sorted(glob.glob(str(ROOT / "data" / "camera" / "calib" / "[0-9][0-9].jpg")))
    poses, dets = [], []
    for f in files:
        poses.append(json.loads(Path(f.replace(".jpg", "_pose.json")).read_text()))
        dets.append(holes(cv2.imread(f)))
    Tinv = [np.linalg.inv(orbcam.wpr_matrix(p)) for p in poses]
    print(len(files), "photos,", int(np.mean([len(d) for d in dets])), "holes per photo")

    # starting hole positions: frame 0 through the current calibration, on the table plane
    T0 = he0.cam_to_world(poses[0])
    W = []
    for u, v in dets[0]:
        r = T0[:3, :3] @ he0.ray(u, v)
        s = (TABLE_Z - T0[2, 3]) / r[2]
        W.append((T0[:3, 3] + s * r)[:2])
    W = np.array(W)
    Xm, k = he0.X.copy(), np.zeros(2)

    for it in range(4):
        tol = [25, 12, 6, 4][it]
        Wz = np.c_[W, np.full(len(W), TABLE_Z)]
        pred = project(Xm, k, intr, [Ti for Ti in Tinv], Wz)
        obs = []                                   # (frame, hole, u, v)
        for fi, (pp, dd) in enumerate(zip(pred, dets)):
            if not len(dd):
                continue
            for hi, p in enumerate(pp):
                d = np.hypot(*(dd - p).T)
                j = int(d.argmin())
                if d[j] < tol:
                    obs.append((fi, hi, dd[j][0], dd[j][1]))
        obs = np.array(obs)
        fi_, hi_ = obs[:, 0].astype(int), obs[:, 1].astype(int)
        nh = len(W)

        def resid(q):
            X = np.eye(4)
            X[:3, :3] = orbcam.rotvec_matrix(q[:3]); X[:3, 3] = q[3:6]
            kk = q[6:8]
            Wq = np.c_[q[8:].reshape(nh, 2), np.full(nh, TABLE_Z)]
            Xi = np.linalg.inv(X)
            r = np.empty((len(obs), 2))
            for f in np.unique(fi_):
                s = fi_ == f
                M = Xi @ Tinv[f]
                P = (M[:3, :3] @ Wq[hi_[s]].T).T + M[:3, 3]
                x, y = P[:, 0] / P[:, 2], P[:, 1] / P[:, 2]
                r2 = x * x + y * y
                fac = 1 + kk[0] * r2 + kk[1] * r2 * r2
                r[s, 0] = x * fac * intr["fx"] + intr["cx"] - obs[s, 2]
                r[s, 1] = y * fac * intr["fy"] + intr["cy"] - obs[s, 3]
            return r.ravel()

        q0 = np.r_[rotvec(Xm[:3, :3]), Xm[:3, 3], k, W.ravel()]
        sp = lil_matrix((2 * len(obs), len(q0)), dtype=int)
        rows = np.arange(len(obs))
        for c in range(8):
            sp[2 * rows, c] = 1; sp[2 * rows + 1, c] = 1
        for a in range(2):
            sp[2 * rows, 8 + 2 * hi_ + a] = 1; sp[2 * rows + 1, 8 + 2 * hi_ + a] = 1
        sol = least_squares(resid, q0, jac_sparsity=sp, loss="soft_l1", f_scale=1.5, x_scale="jac", max_nfev=200)
        q = sol.x
        Xm = np.eye(4); Xm[:3, :3] = orbcam.rotvec_matrix(q[:3]); Xm[:3, 3] = q[3:6]
        k, W = q[6:8], q[8:].reshape(nh, 2)
        e = np.hypot(*resid(q).reshape(-1, 2).T)
        print(f"pass {it + 1}: {len(obs)} hole sightings, pixel error median {np.median(e):.2f}, 90% {np.percentile(e, 90):.2f}; "
              f"k1 {k[0]:+.4f} k2 {k[1]:+.4f}; tilt {np.degrees(np.arccos(abs(Xm[2, 2]))):.2f} deg; cam in tool {Xm[:3, 3].round(1)}")

    # pixel error -> mm on the table at home (about 0.82 mm per pixel at 510 mm)
    mm_px = 510 / intr["fx"]
    res = {"mean_mm": float(np.median(e) * mm_px), "max_mm": float(np.percentile(e, 95) * mm_px),
           "px_median": float(np.median(e)), "k": k.tolist(), "n_holes": int(nh), "n_sightings": int(len(obs)),
           "tilt_deg": round(float(np.degrees(np.arccos(abs(Xm[2, 2])))), 2), "cam_in_tool": Xm[:3, 3].round(1).tolist(),
           "method": "table holes"}
    out = ROOT / "data" / "camera" / "handeye.json"
    old = json.loads(out.read_text())
    (ROOT / "data" / "camera" / "handeye_parts.json").write_text(json.dumps(old))
    he = orbcam.HandEye(intr, Xm, res)
    he.k = k
    d = {"intr": intr, "X": Xm.tolist(), "k": k.tolist(), "res": res, "holes": W.round(2).tolist()}
    out.write_text(json.dumps(d, indent=1))
    print("saved", out)
    # check against holes touched by the gripper on 2026-12-16 (tool point, gripper vertical)
    try:
        T = json.loads((ROOT / "data" / "calib_wide" / "touches2.json").read_text())
        for name, v in T.items():
            if isinstance(v, list) and len(v) >= 6 and name in "ABCDE":
                dd = np.hypot(*(W - np.array(v[:2])).T)
                j = int(dd.argmin())
                print(f"touched hole {name} {np.round(v[:2], 1)}: camera says {W[j].round(1)}, diff {(W[j] - v[:2]).round(1)}")
    except Exception as ex:
        print("(no touch check:", ex, ")")


if __name__ == "__main__":
    main()
