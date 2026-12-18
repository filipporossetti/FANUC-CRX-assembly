"""Orbbec Gemini 305 on the wrist, looking straight down: frames, hand-eye geometry, parts from depth.

Geometry (gripper vertical, W=180 P=0, as in all work and look poses):
    camera point Pc = ((u-cx) z/fx, (v-cy) z/fy, z)          z = depth in mm
    world XY = TCP_xy + Rot(R) . M . (Pc_xy - c0)              M: 2x2 camera->tool (rotation, mirror)
    world Z  = TCP_z + zc - Pc_z                                c0: camera XY of the tool axis
M, c0 and zc come from calibrate(): the robot moves and turns above one part that stays still.
"""
import io
import json
import threading
import time
import urllib.request

import cv2
import numpy as np


def rot(deg):
    a = np.radians(deg)
    return np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])


class OrbCam:
    """Client of tools/orbbec_server.py (which owns the camera, as administrator)."""

    def __init__(self, url, log):
        self.url, self.log = url.rstrip("/"), log
        self.col = self.dep = None
        self.t, self.ok, self.intr = 0.0, False, None
        self.lk = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    def _get(self, path, timeout=3):
        with urllib.request.urlopen(self.url + path, timeout=timeout) as r:
            return r.read()

    def _run(self):
        warned = False
        while True:
            try:
                if self.intr is None:
                    self.intr = json.loads(self._get("/info"))["intr"]
                z = np.load(io.BytesIO(self._get("/pair.npz")))
                col = cv2.imdecode(z["jpg"], cv2.IMREAD_COLOR)
                with self.lk:
                    self.col, self.dep, self.t, self.ok = col, z["dep"], time.time(), True
                warned = False
                time.sleep(0.15)
            except Exception as e:
                self.ok = False
                if not warned:
                    self.log(f"Orbbec helper not answering ({e}). Start it: sudo -E .venv/bin/python tools/orbbec_server.py")
                    warned = True
                time.sleep(2)

    def latest(self, max_age=1.0):
        with self.lk:
            if self.col is None or time.time() - self.t > max_age:
                return None
            return self.col.copy()

    def pair(self, max_age=1.0):
        """Colour + depth (mm, aligned) taken now: waits for a frame newer than the call."""
        t0 = time.time()
        while time.time() - t0 < 3:
            with self.lk:
                if self.col is not None and self.t > t0 + 0.05:
                    return self.col.copy(), self.dep.copy()
            time.sleep(0.05)
        return None, None

    def jpeg(self, width=960, q=70):
        f = self.latest(2.0)
        if f is None:
            return None
        h = int(f.shape[0] * width / f.shape[1])
        return cv2.imencode(".jpg", cv2.resize(f, (width, h)), [cv2.IMWRITE_JPEG_QUALITY, q])[1].tobytes()

    def depth_jpeg(self, width=960, top_mm=50):
        """Depth as height above the table (plane fitted, so a tilted camera is fine): table dark blue,
        parts warm, top_mm and higher red, no reading black."""
        with self.lk:
            d = None if self.dep is None else self.dep.astype(np.float32)
        if d is None or not (d > 0).any():
            return None
        h = int(d.shape[0] * width / d.shape[1])
        d = cv2.resize(d, (width, h), interpolation=cv2.INTER_NEAREST)
        hm, _ = height_map(d, table_plane(d, step=4))
        g = np.clip(hm / top_mm * 255, 0, 255).astype(np.uint8)
        vis = cv2.applyColorMap(g, cv2.COLORMAP_TURBO)
        vis[d == 0] = 0
        return cv2.imencode(".jpg", vis, [cv2.IMWRITE_JPEG_QUALITY, 75])[1].tobytes()

class HandEye:
    def __init__(self, intr, M=None, c0=None, zc=None, res=None):
        self.intr = intr
        self.M = np.array(M if M is not None else [[1, 0], [0, 1]], float)
        self.c0 = np.array(c0 if c0 is not None else [0, 0], float)
        self.zc = float(zc or 0.0)
        self.res = res
        self.ok = M is not None

    @classmethod
    def load(cls, path):
        d = json.loads(open(path).read())
        return cls(d["intr"], d["M"], d["c0"], d["zc"], d.get("res"))

    def save(self, path, extra=None):
        d = {"intr": self.intr, "M": self.M.tolist(), "c0": self.c0.tolist(), "zc": self.zc, "res": self.res, **(extra or {})}
        open(path, "w").write(json.dumps(d, indent=1))

    def cam(self, u, v, z):
        i = self.intr
        return np.array([(u - i["cx"]) * z / i["fx"], (v - i["cy"]) * z / i["fy"], z])

    def to_world(self, pc, pose):
        """pc = camera point (mm); pose = (X, Y, Z, W, P, R) of the tool point when the frame was taken."""
        T = np.array(pose[:2], float)
        xy = T + rot(pose[5]) @ (self.M @ (np.array(pc[:2]) - self.c0))
        return float(xy[0]), float(xy[1]), float(pose[2] + self.zc - pc[2])

    def dir_world(self, ang_img, pose):
        """Image direction (deg, 0 = +u, 90 = +v) -> world direction (deg)."""
        i = self.intr
        a = np.radians(ang_img)
        d = rot(pose[5]) @ (self.M @ np.array([np.cos(a) / i["fx"], np.sin(a) / i["fy"]]))
        return float(np.degrees(np.arctan2(d[1], d[0])))

    def to_image(self, x, y, zw, pose):
        z = pose[2] + self.zc - zw
        if z <= 1:
            return None
        pc = np.linalg.solve(self.M, rot(-pose[5]) @ (np.array([x, y]) - np.array(pose[:2]))) + self.c0
        i = self.intr
        return [float(pc[0] * i["fx"] / z + i["cx"]), float(pc[1] * i["fy"] / z + i["cy"])]

    @staticmethod
    def fit(obs, intr, table_z):
        """obs: [(pose, pc_xy_of_part_centre, table_depth_mm)] with the part fixed on the table.
        Linear least squares in M, b = M c0 and the part position W:  W - Rot(R) M pc + Rot(R) b = T."""
        A, B = [], []
        for pose, pc, _ in obs:
            Rm = rot(pose[5]); px, py = pc[0], pc[1]
            for r in range(2):
                row = np.zeros(8)
                # -(Rm @ M @ pc)[r] = -(Rm[r,0]*(m11 px + m12 py) + Rm[r,1]*(m21 px + m22 py))
                row[0], row[1] = -Rm[r, 0] * px, -Rm[r, 0] * py
                row[2], row[3] = -Rm[r, 1] * px, -Rm[r, 1] * py
                row[4], row[5] = Rm[r, 0], Rm[r, 1]
                row[6 + r] = 1.0
                A.append(row); B.append(pose[r])
        A, B = np.array(A), np.array(B)
        q, *_ = np.linalg.lstsq(A, B, rcond=None)
        M = q[:4].reshape(2, 2)
        c0 = np.linalg.solve(M, q[4:6])
        W = q[6:8]
        res = np.linalg.norm((A @ q - B).reshape(-1, 2), axis=1)
        zc = float(np.mean([table_z - p[2] + td for p, _, td in obs]))
        he = HandEye(intr, M, c0, zc, {"mean_mm": float(res.mean()), "max_mm": float(res.max()),
                                       "scale": float(np.sqrt(abs(np.linalg.det(M)))), "part": W.tolist()})
        return he, res


# ---------------------------------------------------------------- parts from depth
def table_plane(dep, step=6, iters=300, tol=6.0, seed=0):
    """The table seen by the camera: the biggest flat surface in the image. A plane has
    1/depth = a u + b v + c (exact for a pinhole camera, also when it is tilted). RANSAC on a
    grid of pixels, then a least-squares refit on its points. Returns (a, b, c)."""
    h, w = dep.shape
    vv, uu = np.mgrid[0:h:step, 0:w:step]
    z = dep[::step, ::step].astype(np.float64)
    m = z > 0
    U, V, Zd = uu[m].astype(float), vv[m].astype(float), z[m]
    if len(Zd) < 50:
        return np.array([0.0, 0.0, 1.0 / max(float(np.median(Zd)) if len(Zd) else 1000.0, 1.0)])
    X = np.c_[U, V, np.ones(len(U))]
    Y = 1.0 / Zd
    rng = np.random.default_rng(seed)
    best, best_n = None, -1
    for _ in range(iters):
        idx = rng.choice(len(U), 3, replace=False)
        try:
            c = np.linalg.solve(X[idx], Y[idx])
        except np.linalg.LinAlgError:
            continue
        pred = X @ c
        ok = pred > 0
        inl = ok & (np.abs(Zd - 1.0 / np.where(ok, pred, 1)) < tol)
        n = int(inl.sum())
        if n > best_n:
            best, best_n = inl, n
    coef, *_ = np.linalg.lstsq(X[best], Y[best], rcond=None)
    return coef


def plane_depth(coef, u, v):
    return 1.0 / (coef[0] * u + coef[1] * v + coef[2])


def height_map(dep, coef):
    """Height above the table (mm, along the line of sight) per pixel, 0 where there is no depth."""
    h, w = dep.shape
    vv, uu = np.mgrid[0:h, 0:w]
    tz = plane_depth(coef, uu, vv).astype(np.float32)
    hm = (tz - dep.astype(np.float32)).astype(np.float32)
    hm[dep == 0] = 0
    return hm, tz


def _hex_like(cnt):
    peri = cv2.arcLength(cnt, True)
    ap = cv2.approxPolyDP(cnt, 0.03 * peri, True)
    return len(ap) == 6


def find_parts(col, dep, he, pose, heights, min_h=12.0):
    """Parts standing on the table, from the depth image. -> list of dicts like the YOLO detections
    (cls, conf, box, u, v, x, y, z_top, h, angle, period)."""
    import orient
    coef = table_plane(dep)
    hm, tz = height_map(dep, coef)
    mask = (hm > min_h).astype(np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(mask)
    zt = float(np.median(tz))
    px_mm = he.intr["fx"] / max(zt, 1)                 # pixels per mm on the table
    out = []
    for k in range(1, n):
        x, y, w, h, area = st[k]
        if area < (12 * px_mm) ** 2 or area > (90 * px_mm) ** 2:
            continue                                   # smaller than 12 mm or bigger than 90 mm across
        comp = (lab == k)
        hv = hm[comp]
        htop = float(np.percentile(hv, 90))
        top = (comp & (hm > htop - 4)).astype(np.uint8)
        cs, _ = cv2.findContours(top, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        if not cs:
            continue
        cnt = max(cs, key=cv2.contourArea)
        filled = np.zeros_like(top)
        cv2.drawContours(filled, [cnt], -1, 1, -1)
        fa = float(filled.sum())
        hole = 1.0 - float((top & filled).sum()) / max(fa, 1)
        m = cv2.moments(filled, True)
        if m["m00"] == 0:
            continue
        u, v = m["m10"] / m["m00"], m["m01"] / m["m00"]
        if htop < 25:
            cls = "ring"
        elif htop > 35:
            cls = "assembled"
        elif _hex_like(cnt):
            cls = "hex"
        else:
            cls = "base"
        ztop = float(np.median(dep[top > 0][dep[top > 0] > 0])) if (dep[top > 0] > 0).any() else zt - htop
        X, Y, Z = he.to_world(he.cam(u, v, ztop), pose)
        d = {"cls": cls, "conf": 0.9, "box": [int(x), int(y), int(w), int(h)], "u": float(u), "v": float(v),
             "x": X, "y": Y, "z_top": Z, "h": htop, "hole": hole, "src": "depth"}
        e = orient.edge_angle((filled * 255).astype(np.uint8), (x, y, w, h), cls)
        if e is not None:
            d["angle"] = he.dir_world(e[0], pose) % e[1]
            d["period"] = e[1]
        out.append(d)
    return out, coef


class DepthCal:
    """One frame of the wrist Orbbec as a 'calibration' for the GUI's detection code:
    to_robot(u, v) uses the measured depth at that pixel and the robot pose of the frame."""

    def __init__(self, he, dep, pose, min_h=10.0):
        self.he, self.dep, self.pose, self.min_h = he, dep, list(pose), min_h
        self.coef = table_plane(dep)
        self.hm, self.tz = height_map(dep, self.coef)

    def _depth_at(self, u, v, r=4):
        h, w = self.dep.shape
        u, v = int(round(u)), int(round(v))
        p = self.dep[max(0, v - r):min(h, v + r + 1), max(0, u - r):min(w, u + r + 1)]
        p = p[p > 0]
        if p.size:
            return float(np.median(p))
        return float(plane_depth(self.coef, u, v))

    def centre(self, box, hwin=None):
        """Centre of the part's top surface inside a detection box: (u, v, top depth, height) or None.
        hwin = (low, high): only heights in that range (mm) count, e.g. to leave out the gripper's jaws."""
        bx, by, bw, bh = [int(round(a)) for a in box]
        h, w = self.dep.shape
        x0, y0, x1, y1 = max(0, bx), max(0, by), min(w, bx + bw), min(h, by + bh)
        if x1 - x0 < 4 or y1 - y0 < 4:
            return None
        hm = self.hm[y0:y1, x0:x1]
        m = hm > self.min_h
        if hwin:
            m &= (hm > hwin[0]) & (hm < hwin[1])
        if m.sum() < 30:
            return None
        n, lab, st, _ = cv2.connectedComponentsWithStats(m.astype(np.uint8))
        k = 1 + int(np.argmax(st[1:, 4]))                 # biggest raised blob in the box
        comp = lab == k
        top = float(np.percentile(hm[comp], 90))
        sel = comp & (hm > top - 4)
        vv, uu = np.nonzero(sel)
        if len(uu) < 10:
            return None
        d = self.dep[y0:y1, x0:x1][sel]
        d = d[d > 0]
        return float(uu.mean() + x0), float(vv.mean() + y0), float(np.median(d)) if d.size else None, top

    def to_robot(self, u, v, z=None):
        z = z if z is not None else self._depth_at(u, v)
        X, Y, _ = self.he.to_world(self.he.cam(u, v, z), self.pose)
        return X, Y

    def world_z(self, u, v, z=None):
        z = z if z is not None else self._depth_at(u, v)
        return self.he.to_world(self.he.cam(u, v, z), self.pose)[2]

    def dir_world(self, ang_img):
        return self.he.dir_world(ang_img, self.pose)


def blob_centre(dep, intr, min_h=12.0):
    """The biggest object standing on the table (not touching the image border), for the hand-eye
    calibration: (u, v, top depth mm, table depth mm at that pixel, height mm) or None."""
    coef = table_plane(dep)
    hm, tz = height_map(dep, coef)
    m = (hm > min_h).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    h, w = dep.shape
    best = None
    for k in range(1, n):
        x, y, bw, bh, area = st[k]
        if x <= 2 or y <= 2 or x + bw >= w - 2 or y + bh >= h - 2 or area < 300:
            continue
        if best is None or area > best[1]:
            best = (k, area)
    if best is None:
        return None
    comp = lab == best[0]
    top = float(np.percentile(hm[comp], 90))
    sel = comp & (hm > top - 4)
    vv, uu = np.nonzero(sel)
    d = dep[sel]
    d = d[d > 0]
    u, v = float(uu.mean()), float(vv.mean())
    return u, v, float(np.median(d)), float(plane_depth(coef, u, v)), top
