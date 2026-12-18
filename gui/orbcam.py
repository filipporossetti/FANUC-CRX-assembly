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

def wpr_matrix(pose):
    """FANUC pose (X, Y, Z, W, P, R) -> 4x4 tool-to-world matrix (R = Rz(r) Ry(p) Rx(w))."""
    w, p, r = np.radians(pose[3:6])
    cw, sw, cp, sp, cr, sr = np.cos(w), np.sin(w), np.cos(p), np.sin(p), np.cos(r), np.sin(r)
    Rx = np.array([[1, 0, 0], [0, cw, -sw], [0, sw, cw]])
    Ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    Rz = np.array([[cr, -sr, 0], [sr, cr, 0], [0, 0, 1]])
    T = np.eye(4)
    T[:3, :3] = Rz @ Ry @ Rx
    T[:3, 3] = pose[:3]
    return T


def rotvec_matrix(v):
    v = np.asarray(v, float)
    th = np.linalg.norm(v)
    if th < 1e-12:
        return np.eye(3)
    k = v / th
    K = np.array([[0, -k[2], k[1]], [k[2], 0, -k[0]], [-k[1], k[0], 0]])
    return np.eye(3) + np.sin(th) * K + (1 - np.cos(th)) * K @ K


class HandEye:
    """Camera on the wrist, any mounting angle: X = camera-to-tool 4x4 (from calibrate)."""

    def __init__(self, intr, X=None, res=None, k=None):
        self.intr = intr
        self.X = np.array(X, float) if X is not None else None
        self.res = res
        self.k = np.array(k if k is not None else [0.0, 0.0], float)   # radial lens distortion k1, k2
        self.ok = X is not None

    @classmethod
    def load(cls, path):
        d = json.loads(open(path).read())
        he = cls(d["intr"], d["X"], d.get("res"), d.get("k"))
        he.shift = np.array(d.get("shift") or [0.0, 0.0], float)   # measured table offset (jaws over a hole)
        return he

    def save(self, path, extra=None):
        d = {"intr": self.intr, "X": self.X.tolist(), "k": self.k.tolist(), "res": self.res, **(extra or {})}
        open(path, "w").write(json.dumps(d, indent=1))

    def ray(self, u, v):
        i = self.intr
        xd, yd = (u - i["cx"]) / i["fx"], (v - i["cy"]) / i["fy"]
        x, y = xd, yd
        for _ in range(8):                    # undo the lens distortion
            r2 = x * x + y * y
            f = 1 + self.k[0] * r2 + self.k[1] * r2 * r2
            x, y = xd / f, yd / f
        return np.array([x, y, 1.0])

    def cam(self, u, v, z):
        return self.ray(u, v) * z

    def cam_to_world(self, pose):
        return wpr_matrix(pose) @ self.X

    def to_world(self, pc, pose):
        q = self.cam_to_world(pose) @ np.r_[pc, 1.0]
        return float(q[0]), float(q[1]), float(q[2])

    def dir_world(self, ang_img, pose, u=None, v=None, z=500.0):
        """Image direction (deg, 0 = +u, 90 = +v) at pixel (u, v), depth z -> world direction (deg)."""
        i = self.intr
        u = i["cx"] if u is None else u
        v = i["cy"] if v is None else v
        a = np.radians(ang_img)
        p0 = np.array(self.to_world(self.cam(u, v, z), pose))
        p1 = np.array(self.to_world(self.cam(u + 10 * np.cos(a), v + 10 * np.sin(a), z), pose))
        d = p1 - p0
        return float(np.degrees(np.arctan2(d[1], d[0])))

    def to_image(self, x, y, zw, pose):
        q = np.linalg.inv(self.cam_to_world(pose)) @ np.array([x, y, zw, 1.0])
        if q[2] <= 1:
            return None
        i = self.intr
        a, b = q[0] / q[2], q[1] / q[2]
        r2 = a * a + b * b
        f = 1 + self.k[0] * r2 + self.k[1] * r2 * r2
        return [float(a * f * i["fx"] + i["cx"]), float(b * f * i["fy"] + i["cy"])]

    def on_table(self, u, v, pose, h, table_z):
        """World point where pixel (u, v)'s ray meets the plane h mm above the table (no depth needed)."""
        T = self.cam_to_world(pose)
        r = T[:3, :3] @ self.ray(u, v)
        s = (table_z + h - T[2, 3]) / r[2]
        p = T[:3, 3] + s * r
        p[:2] += getattr(self, "shift", 0.0)
        return p

    def tcp_image(self, pose, below=0.0):
        """Pixel of the point `below` mm under the tool point (what the gripper is above)."""
        T = wpr_matrix(pose)
        p = T @ np.array([0, 0, below, 1.0])
        return self.to_image(p[0], p[1], p[2], pose)

    @staticmethod
    def fit(frames, intr, table_z):
        """frames: [{"pose": [...], "plane": (n, d), "parts": {id: (u, v, h)}}] with the parts fixed on the
        table. Unknowns: camera-to-tool X (6) and each part's top point (3). Each frame: part top = the
        pixel's ray on the table plane raised by h; the table plane must be world z = table_z."""
        from scipy.optimize import least_squares
        ids = sorted({k for f in frames for k in f["parts"]})
        hmed = {k: float(np.median([f["parts"][k][2] for f in frames if k in f["parts"]])) for k in ids}
        Ts = [wpr_matrix(f["pose"]) for f in frames]

        def tops(f):
            n, d = f["plane"]
            out = {}
            for k, (u, v, _) in f["parts"].items():
                r = HandEye(intr).ray(u, v)
                out[k] = r * (d - hmed[k]) / (n @ r)
            return out
        P = [tops(f) for f in frames]

        def unpack(q):
            X = np.eye(4)
            X[:3, :3] = rotvec_matrix(q[:3])
            X[:3, 3] = q[3:6]
            W = {k: q[6 + 3 * j:9 + 3 * j] for j, k in enumerate(ids)}
            return X, W

        def resid(q):
            X, W = unpack(q)
            r = []
            for f, T, pf in zip(frames, Ts, P):
                M = T @ X
                for k, pc in pf.items():
                    r.extend(M[:3, :3] @ pc + M[:3, 3] - W[k])
                n, d = f["plane"]
                nw = M[:3, :3] @ n
                p0 = M[:3, :3] @ (n * d) + M[:3, 3]
                r.extend([200 * nw[0], 200 * nw[1], p0[2] - table_z])
            return np.array(r)

        best = None
        T0 = Ts[0]
        for yaw in (0, 90, 180, 270):
            for flip in (False, True):
                Rq = rotvec_matrix([0, 0, np.radians(yaw)])
                if flip:
                    Rq = Rq @ rotvec_matrix([np.pi, 0, 0])
                ang = np.arccos(np.clip((np.trace(Rq) - 1) / 2, -1, 1))
                if ang < 1e-9:
                    rv = np.zeros(3)
                elif abs(ang - np.pi) < 1e-6:
                    ax = np.sqrt(np.clip((np.diag(Rq) + 1) / 2, 0, None))
                    rv = ax / np.linalg.norm(ax) * ang
                else:
                    rv = ang / (2 * np.sin(ang)) * np.array([Rq[2, 1] - Rq[1, 2], Rq[0, 2] - Rq[2, 0], Rq[1, 0] - Rq[0, 1]])
                X0 = np.eye(4); X0[:3, :3] = Rq; X0[:3, 3] = [0, 0, -90]
                q0 = list(rv) + [0, 0, -90]
                for k in ids:
                    f0 = next(i for i, f in enumerate(frames) if k in f["parts"])
                    w = (Ts[f0] @ X0 @ np.r_[P[f0][k], 1.0])[:3]
                    q0 += list(w)
                sol = least_squares(resid, np.array(q0, float), loss="soft_l1", f_scale=2.0, max_nfev=4000)
                if best is None or sol.cost < best.cost:
                    best = sol
        X, W = unpack(best.x)
        r = resid(best.x)
        pts = []
        k3 = 0
        for f, pf in zip(frames, P):
            for _ in pf:
                pts.append(np.linalg.norm(r[k3:k3 + 3])); k3 += 3
            k3 += 3
        pts = np.array(pts)
        tilt = float(np.degrees(np.arccos(abs(X[2, 2]))))
        res = {"mean_mm": float(pts.mean()), "max_mm": float(pts.max()), "n_frames": len(frames),
               "tilt_deg": round(tilt, 1), "cam_in_tool": X[:3, 3].round(1).tolist(),
               "parts": {str(k): W[k].round(1).tolist() for k in ids}, "part_h": hmed}
        return HandEye(intr, X, res), pts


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


def plane_nd(coef, intr):
    """Table plane in camera coordinates: unit normal n (towards the camera's +z) and distance d, n.P = d."""
    a, b, c = coef
    n = np.array([a * intr["fx"], b * intr["fy"], c + a * intr["cx"] + b * intr["cy"]])
    d = 1.0 / np.linalg.norm(n)
    return n * d, d


def on_plane(intr, coef, u, v, h=0.0):
    """Camera point where pixel (u, v)'s ray meets the plane `h` mm above the table (towards the camera)."""
    n, d = plane_nd(coef, intr)
    r = np.array([(u - intr["cx"]) / intr["fx"], (v - intr["cy"]) / intr["fy"], 1.0])
    return r * (d - h) / (n @ r)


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
        hk = (heights or {}).get(cls, htop)
        X, Y, Z = he.to_world(on_plane(he.intr, coef, u, v, hk), pose)
        d = {"cls": cls, "conf": 0.9, "box": [int(x), int(y), int(w), int(h)], "u": float(u), "v": float(v),
             "x": X, "y": Y, "z_top": Z, "h": htop, "hole": hole, "src": "depth"}
        e = orient.edge_angle((filled * 255).astype(np.uint8), (x, y, w, h), cls)
        if e is not None:
            d["angle"] = he.dir_world(e[0], pose, u, v, float(on_plane(he.intr, coef, u, v, hk)[2])) % e[1]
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

    table_z = -166.9

    def to_robot(self, u, v, z=None, h=None):
        if h is not None:                    # colour pixel + known height: no depth needed (it is noisy)
            p = self.he.on_table(u, v, self.pose, h, self.table_z)
            return float(p[0]), float(p[1])
        return self._to_robot_depth(u, v, z, h)

    def _to_robot_depth(self, u, v, z=None, h=None):
        """Pixel -> table XY. With h (part height, mm) the point is the ray on the table plane raised by h:
        the plane is fitted on thousands of pixels, much steadier than one depth reading."""
        if h is not None:
            pc = on_plane(self.he.intr, self.coef, u, v, h)
        else:
            pc = self.he.cam(u, v, z if z is not None else self._depth_at(u, v))
        X, Y, _ = self.he.to_world(pc, self.pose)
        return X, Y

    def dir_world(self, ang_img, u=None, v=None, h=0.0):
        i = self.he.intr
        u = i["cx"] if u is None else u
        v = i["cy"] if v is None else v
        p = self.he.on_table(u, v, self.pose, h, self.table_z)
        T = self.he.cam_to_world(self.pose)
        z = float((np.linalg.inv(T) @ np.r_[p, 1.0])[2])
        return self.he.dir_world(ang_img, self.pose, u, v, z)


def dark_centre(col, box, pad=15):
    """Centre of the dark part inside box (x, y, w, h) of the colour image: the parts are black on a light
    table, so the colour outline is much sharper than the depth. None if unclear."""
    x, y, w, h = box
    H, W = col.shape[:2]
    x0, y0, x1, y1 = max(0, x - pad), max(0, y - pad), min(W, x + w + pad), min(H, y + h + pad)
    g = cv2.cvtColor(col[y0:y1, x0:x1], cv2.COLOR_BGR2GRAY)
    g = cv2.GaussianBlur(g, (5, 5), 0)
    _, m = cv2.threshold(g, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((5, 5), np.uint8))
    n, lab, st, cen = cv2.connectedComponentsWithStats(m)
    if n < 2:
        return None
    k = 1 + int(np.argmax(st[1:, 4]))
    if st[k, 4] < 0.3 * w * h:
        return None
    cs, _ = cv2.findContours((lab == k).astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
    mm = cv2.moments(max(cs, key=cv2.contourArea))          # filled outline: the hole does not matter
    if mm["m00"] == 0:
        return None
    return float(mm["m10"] / mm["m00"] + x0), float(mm["m01"] / mm["m00"] + y0)


def blobs(dep, min_h=12.0, min_area=4000, col=None):
    """Objects standing on the table (not touching the image border): table coef and
    [(u, v, height mm, area px)], centre of each object's top surface."""
    coef = table_plane(dep)
    dep = cv2.medianBlur(dep, 5)                      # depth speckle off
    hm, tz = height_map(dep, coef)
    m = (hm > min_h).astype(np.uint8)
    m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))
    n, lab, st, _ = cv2.connectedComponentsWithStats(m)
    h, w = dep.shape
    out = []
    for k in range(1, n):
        x, y, bw, bh, area = st[k]
        if x <= 2 or y <= 2 or x + bw >= w - 2 or y + bh >= h - 2 or area < min_area:
            continue
        comp = lab == k
        top = float(np.percentile(hm[comp], 90))
        if top > 80:
            continue                                  # not a part (gripper, arm, ...)
        sel = comp & (hm > top - 6)
        vv, uu = np.nonzero(sel)
        u, v = float(uu.mean()), float(vv.mean())
        if col is not None:
            c = dark_centre(col, (int(x), int(y), int(bw), int(bh)))
            if c is None:
                continue
            u, v = c
        out.append((u, v, top, int(area)))
    return coef, out
