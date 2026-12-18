"""Local web GUI: snap, see the detection, pick. Runs on the PC, talks to PC_SERVER.

    python gui/app.py            # then open http://localhost:8800
    python gui/app.py --model gear.pt

Starts in DRY RUN: commands are only printed in the log. Turn on
"Send to robot" in the page when PC_SERVER is running and you are at the robot.
"""

import argparse
import base64
import io
import json
import os
import re
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path

import cv2
import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path[:0] = [str(ROOT / "robot"), str(ROOT / "policy")]
import fanuc_cmd  # noqa: E402
from calib import Calib  # noqa: E402
from detect import Detector  # noqa: E402

GUI = Path(__file__).resolve().parent
PAGE = (GUI / "index.html").read_bytes()
STATIC = {".woff2": "font/woff2", ".svg": "image/svg+xml", ".png": "image/png"}
SNAPS = ROOT / "data" / "snaps"
EXTSNAPS = ROOT / "data" / "extsnaps"
RUNS = ROOT / "data" / "runs"

# robot alarms in plain words: (what happened, what to do)
ALARM_HELP = {
    "SYST-320": ("The robot touched something and stopped (contact force over the limit).",
                 "Check nothing is stuck, press RESET on the tablet, then Run PC_SERVER again."),
    "SYST-321": ("Something is still pushing on the robot (contact force not released).",
                 "Move the obstacle or the part away, then RESET."),
    "SYST-329": ("The robot backed off after a contact (push to escape).", "Nothing to do if it is now free."),
    "SYST-319": ("The program resumed by itself after a contact.", "Nothing to do."),
    "SYST-325": ("The weight on the robot does not match the payload set.",
                 "Re-identify the payload (Setup > UTool Payload Setup) and apply it to DCS."),
    "SYST-348": ("Payload monitor: the measured weight differs from the payload set.",
                 "Re-identify the payload and apply it to DCS."),
    "MOTN-018": ("Position not reachable.", "The target is outside the robot's reach: nudge back or retake the photo."),
    "MOTN-017": ("Limit error: a joint would go past its limit.", "RESET; turn the wrist back by hand (J6) and retry."),
    "MOTN-023": ("Stopped near a singularity (wrist straight).", "RESET and move the robot a little away by hand."),
    "SRVO-001": ("Operator panel E-stop pressed.", "Release the E-stop, then RESET."),
    "SRVO-002": ("Tablet E-stop pressed.", "Release the E-stop on the tablet, then RESET."),
    "INTP-":    ("The robot program stopped with an error.", "RESET, then PC_SERVER: Go To Beginning, Run."),
    "PRIO-230": ("EtherNet/IP adapter warning (not used here).", "Ignore."),
    "MOTN-056": ("Speed limited by the safety settings.", "Ignore."),
}


def alarm_help(alarms):
    out = []
    for a in alarms or []:
        for code, (what, todo) in ALARM_HELP.items():
            if code in a:
                out.append({"code": code.rstrip("-"), "what": what, "todo": todo})
                break
    return out
LOOKS = ROOT / "data" / "looks"       # wrist-camera pictures taken straight above a part   # every analysed frame of the external camera
CAL_W = 1272  # width of the images the calibration was made on


sys.path.insert(0, str(ROOT / "policy"))
import task as tasklib  # noqa: E402


def _plain(o):
    """numpy numbers and booleans (from the calibration maths) -> plain Python for JSON."""
    if isinstance(o, np.generic):
        return o.item()
    if isinstance(o, np.ndarray):
        return o.tolist()
    raise TypeError(f"{type(o).__name__} is not JSON serializable")


class ExtCam:
    """The fixed USB camera: one thread owns it, keeps the latest frame, reopens it if it drops."""

    def __init__(self, index, log):
        self.index, self.log = index, log
        self.frame, self.t, self.ok = None, 0.0, False
        self.lk = threading.Lock()
        threading.Thread(target=self._run, daemon=True).start()

    def _open(self):
        import cv2
        c = cv2.VideoCapture(self.index, cv2.CAP_AVFOUNDATION)
        c.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
        c.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
        return c

    def _run(self):
        cap, fails = self._open(), 0
        while True:
            ok, f = cap.read()
            if not ok:
                fails += 1
                self.ok = False
                if fails > 60:
                    cap.release(); time.sleep(1); cap = self._open(); fails = 0
                time.sleep(0.05)
                continue
            fails = 0
            with self.lk:
                self.frame, self.t, self.ok = f, time.time(), True

    def latest(self, max_age=1.0):
        with self.lk:
            if self.frame is None or time.time() - self.t > max_age:
                return None
            return self.frame.copy()

    def jpeg(self, width=960, q=70):
        import cv2
        f = self.latest(2.0)
        if f is None:
            return None
        h = int(f.shape[0] * width / f.shape[1])
        return cv2.imencode(".jpg", cv2.resize(f, (width, h)), [cv2.IMWRITE_JPEG_QUALITY, q])[1].tobytes()


class App:
    def __init__(self, model=None):
        self.logs = []
        self.cmd = fanuc_cmd.load(dry_run=True, log=self.log)
        self.robot = self.cmd.robot
        self.cal = Calib.load(ROOT / "data" / "calib_wide" / "calib_wide.json")   # robot camera, wide snap pose
        ex = self.cmd.cfg.get("extcam")
        self.ext = None
        self.he = None                # Orbbec hand-eye calibration (camera -> tool)
        self.orb = bool(ex and ex.get("mode") == "orbbec")
        self.frame_pose = None        # robot pose of the last analysed Orbbec frame
        if ex and not os.environ.get("NO_EXTCAM"):
            if self.orb:
                from orbcam import OrbCam, HandEye
                oc = self.cmd.cfg.get("orbcam") or {}
                self.ext = OrbCam(oc.get("url", "http://127.0.0.1:8805"), self.log)
                hp = ROOT / oc.get("handeye", "data/camera/handeye.json")
                if hp.exists():
                    self.he = HandEye.load(hp)
                    self.log(f"Orbbec hand-eye calibration loaded ({self.he.res and round(self.he.res['mean_mm'], 2)} mm)")
                else:
                    self.log("Orbbec camera not calibrated yet: put a part under the gripper and press Camera calibration")
                self.cal_ext, self.ext_c = None, None
            else:
                self.ext = ExtCam(ex.get("index", 0), self.log)
                self.cal_ext = Calib.load(ROOT / ex["calib"])
                self.ext_c = np.array(ex["cam"], float)
        self.alock = threading.Lock()
        # two-camera mode: the wrist camera looks straight down at a part before the robot works on it
        lk = self.cmd.cfg.get("look") or {}
        self.look_cal = self.look_model = None
        if lk.get("use") and (ROOT / lk["calib"]).exists():
            d = json.loads((ROOT / lk["calib"]).read_text())
            self.look_cal = Calib(d["H"], d.get("z", 0), 0, d.get("corr"), d.get("norm"))
            self.look_ref = d["ref_pose"]
            from ultralytics import YOLO
            self.look_model = YOLO(str(ROOT / lk.get("model", "data/models/parts3.pt")))
        self.det = Detector(model)
        self.det_name = Path(model).stem if model else "blob"
        self.busy = None              # name of the running action
        self.lock = threading.Lock()
        self.last = None              # last image result
        self.img_seq = 0              # bumped on every new image: the page reloads when it changes
        self.task = None              # {"steps": [...], "i": current, "step_mode", "waiting", "error"}
        self.task_go = threading.Event()
        self.runner = None
        self._miss = {}
        self.at_view = False
        if self.ext is not None:     # start watching only once everything above exists
            threading.Thread(target=self._watch, daemon=True).start()

    def log(self, msg):
        line = time.strftime("%H:%M:%S ") + str(msg)
        print(line, flush=True)
        self.logs = (self.logs + [line])[-200:]

    # -- read-only status ---------------------------------------------------
    def status(self):
        """Cached for 1.5 s: the controller's web pages are slow (each read up to seconds) and several
        things ask at once; only the cheap fields are always fresh."""
        now = time.time()
        c = getattr(self, "_st", None)
        if c and now - self._st_t < 1.5:
            c = dict(c)
            c.update({"dry_run": self.cmd.dry_run, "busy": self.busy, "log": self.logs[-40:], "img_seq": self.img_seq,
                      "task": self.task, "screw": self.cmd.progress})
            return c
        out = self._status()
        self._st, self._st_t = out, time.time()
        return out

    def _status(self):
        out = {"dry_run": self.cmd.dry_run, "busy": self.busy, "log": self.logs[-40:], "img_seq": self.img_seq,
               "detector": self.det_name, "task": self.task, "ext": self.ext is not None,
               "ext_ok": bool(self.ext and self.ext.ok), "at_view": self.at_view,
               "task_missing": tasklib.missing_config(self.cmd.cfg),
               "screw": self.cmd.progress, "corr": self.corr_mean()}
        try:
            txt = re.sub(r"<[^>]*>", "", self.robot.get("/md/curpos.dg").text)
            blk = txt.split("CURRENT WORLD POSITION:")[1]
            out["pose"] = {k: float(re.search(rf"{k}:\s*(-?[\d.]+)", blk).group(1)) for k in "XYZWPR"}
            js = [float(x) for x in re.findall(r"Joint\s+\d:\s*(-?[\d.]+)", txt)[:6]]
            out["joints"] = js if len(js) == 6 else None
            cf = re.search(r"CFG:\s*([^,\n]*),\s*(-?\d+),\s*(-?\d+),\s*(-?\d+)", blk)
            out["cfg"] = {"flip": cf.group(1).strip(), "turns": [int(cf.group(i)) for i in (2, 3, 4)]} if cf else None
            m = re.search(r"Tool #:\s*(\d+)", txt)
            out["tool"] = int(m.group(1)) if m else None
            sp, p = self.cmd.cfg["snap_pose"], out["pose"]
            dpos = max(abs(p[k] - v) for k, v in zip("XYZ", sp[:3]))
            dang = max(abs((p[k] - v + 180) % 360 - 180) for k, v in zip("WPR", sp[3:]))
            out["at_snap"] = dpos < 2.0 and dang < 1.0
            sj = self.cmd.cfg.get("snap_joints")
            if sj and out["at_snap"]:
                # same place but wrist wound differently = the photo would spin the wrist first
                js = [float(x) for x in re.findall(r"Joint\s+\d:\s*(-?[\d.]+)", txt)[:6]]
                if len(js) == 6 and max(abs(js[k] - sj[k]) for k in (3, 4, 5)) > 10:
                    out["at_snap"] = False
                    out["wrist_flipped"] = True
            wj = (self.cmd.cfg.get("extcam") or {}).get("view_joints") or self.cmd.cfg.get("work_joints")
            out["at_home"] = bool(wj and js and len(js) == 6 and max(abs(js[k] - wj[k]) for k in range(6)) < 1.0)
            hq = (self.cmd.cfg.get("orbcam") or {}).get("home_pose") if self.orb else None
            if hq:
                P = out["pose"]
                out["at_home"] = (max(abs(P[k] - hq[i]) for i, k in enumerate("XYZ")) < 2
                                  and abs((P["R"] - hq[5] + 180) % 360 - 180) < 1)
            out["cam_ok"] = bool(self.ext and self.ext.ok)
            out["cam_calibrated"] = self.he is not None if self.orb else None
            out["cmd_reg"] = self.cmd.state()
            al = re.sub(r"<[^>]*>", "", self.robot.get("/md/erract.ls").text)
            al = al.split("ERRACT.LS")[-1].splitlines()[1:]
            out["alarms"] = [re.sub(r'\s+', ' ', a.replace('"', '')).strip() for a in al if a.strip()][:4]
            out["alarm_help"] = alarm_help(out["alarms"])
            out["pc_server"] = self.pc_server()
            # where the jaws are now, on the image (undo the jaw-offset compensation)
            po = self.cmd.cfg.get("pad_offset")
            gx, gy, gr = out["pose"]["X"], out["pose"]["Y"], out["pose"]["R"]
            if po:
                import math
                ox, oy = po["xy"]
                def rot(a):
                    a = math.radians(a)
                    return ox * math.cos(a) - oy * math.sin(a), ox * math.sin(a) + oy * math.cos(a)
                (a1, b1), (a0, b0) = rot(gr), (rot(po["r_cal"]) if po.get("r_cal") is not None else (0.0, 0.0))
                gx, gy = gx + (a1 - a0), gy + (b1 - b0)
            if self.orb:
                p = out["pose"]
                self.live_pose = [p[k] for k in "XYZWPR"]
                # where each detected part is in the live picture now (detections come from the last photo)
                hs = (self.cmd.cfg.get("orbcam") or {}).get("heights") or {}
                tz = self.cmd.cfg["task"]["table_z"]
                def uvs(d):
                    if "x" not in d or self.he is None or not self.frame_pose:
                        return None
                    z = tz + float(hs.get(d.get("cls"), 0))
                    a = self.he.to_image(d["x"], d["y"], z, self.live_pose)
                    b = self.he.to_image(d["x"] + 20, d["y"], z, self.live_pose)
                    a0 = self.he.to_image(d["x"], d["y"], z, self.frame_pose)
                    b0 = self.he.to_image(d["x"] + 20, d["y"], z, self.frame_pose)
                    if not (a and b and a0 and b0):
                        return None
                    s = float(np.hypot(b[0] - a[0], b[1] - a[1]) / max(np.hypot(b0[0] - a0[0], b0[1] - a0[1]), 1e-6))
                    return [a[0], a[1], s]
                out["dets_uv"] = [uvs(d) for d in ((self.last or {}).get("dets") or [])]
            out["grip_uv"] = self.to_image(gx, gy) if out["pose"]["Z"] < 400 else None
            out["connected"] = True
        except Exception as e:
            out["connected"] = False
            out["error"] = str(e).split("(Caused")[0][:160]
        return out

    def pc_server(self):
        """PC_SERVER state from the controller (cached 2 s): RUNNING / PAUSED / ABORTED and its line."""
        now = time.time()
        if now - getattr(self, "_pcs_t", 0) < 2 and getattr(self, "_pcs", None):
            return self._pcs
        try:
            txt = re.sub(r"<[^>]*>", "", self.robot.get("/KCL/show%20tasks").text)
            line = next((l for l in txt.splitlines() if "PC_SERVER" in l), "")
            st = re.search(r"Status:\s*([A-Z]+)", line)
            ln = re.search(r"Line:\s*(\d+)", line)
            self._pcs = {"status": st.group(1) if st else "NOT LOADED", "line": int(ln.group(1)) if ln else None}
        except Exception:
            self._pcs = {"status": "?", "line": None}
        self._pcs_t = now
        return self._pcs

    # -- actions (one at a time, in a thread) ---------------------------------
    def run(self, name, fn):
        with self.lock:
            if self.busy:
                return {"ok": False, "error": f"busy: {self.busy}"}
            self.busy = name
            self.cmd.cancel.clear()

        def work():
            try:
                fn()
            except Exception as e:
                self.log(f"ERROR in {name}: {e}")

            finally:
                self.busy = None
        threading.Thread(target=work, daemon=True).start()
        return {"ok": True}

    def _at_view(self):
        """Wrist camera: the calibration holds only with the robot at the view pose."""
        ex = self.cmd.cfg.get("extcam") or {}
        if self.orb:
            # Orbbec on the wrist: usable from any pose with the gripper vertical, once calibrated
            if self.he is None:
                return False
            try:
                p, _ = self.cmd.current()
            except Exception:
                return False
            return abs(abs(p[3]) - 180) < 1.5 and abs(p[4]) < 1.5
        if ex.get("mode") != "wrist":
            return True
        try:
            js = self.cmd.joints()
        except Exception:
            return False
        vj = ex["view_joints"]
        return max(abs(js[k] - vj[k]) for k in range(6)) < 0.2

    def _watch(self):
        """The fixed camera watches the table all the time: detect the parts about once a second.
        (The automatic stop when a part disappeared was removed on 2026-12-17: it stopped the robot by mistake.)"""
        while True:
            time.sleep(0.8 if not self.orb else 2.0)
            if self.busy is not None:
                continue              # an action is running: it reads the robot itself, don't add load
            self.at_view = self._at_view()
            if not self.at_view:
                continue              # the camera is moving with the arm: its positions would be wrong
            try:
                self.grab_ext(save=False)
            except Exception as e:
                self.log(f"(camera watch: {e})")
                time.sleep(2)

    # which parts each step needs on the table (at the place the task planned for them)
    NEEDS = {"hover_ring": ("ring", "base"), "grasp_ring": ("ring", "base"), "lower_ring": ("base",),
             "hover_hex": ("hex", "base"), "grasp_hex": ("hex", "base"), "screw": ("base",)}

    def _hidden_by_arm(self, x, y, h, pose):
        """Is the line of sight from the camera to (x, y, h) blocked by the arm? The arm is taken as
        the gripper (from 30 mm above the pad tips) up to the wrist, then the forearm toward the base."""
        w = self.cmd.cfg["extcam"].get("watch") or {}
        rad = w.get("arm_radius_mm", 55)
        z0 = self.cmd.cfg["task"]["table_z"]
        C = self.ext_c
        g = np.array([pose["X"], pose["Y"], pose["Z"] - z0])     # pad tips, height above the table
        pts = [g + [0, 0, dz] for dz in range(30, 400, 25)]
        top = g + [0, 0, 400]
        sh = np.array([0.0, 0.0, -z0])                            # J2 axis above the table
        pts += [top + (sh - top) * k for k in np.linspace(0, 1, 12)]
        P = np.array([x, y, h])
        # the gripper on or just above the part covers it (jaws around it): count it as hidden
        if np.hypot(g[0] - x, g[1] - y) < w.get("near_gripper_mm", 110) and g[2] < 250:
            return True
        for q in pts:
            if q[2] <= h or q[2] >= C[2]:
                continue
            k = (q[2] - h) / (C[2] - h)                           # where the sight line is at that height
            s = P[:2] + (C[:2] - P[:2]) * k
            if np.hypot(*(s - q[:2])) < rad:
                return True
        return False

    def _guard(self):
        if self.busy != "task" or not self.task or not self.runner:
            self._miss = {}
            return
        i = self.task.get("i", -1)
        steps = self.task.get("steps") or []
        if not 0 <= i < len(steps):
            return
        st = steps[i]
        sid = st["id"] if st.get("state") != "done" else (steps[i + 1]["id"] if i + 1 < len(steps) else None)
        need = self.NEEDS.get(sid, ())
        if not need:
            return
        w = self.cmd.cfg["extcam"].get("watch") or {}
        try:
            pose, _ = self.cmd.current()
            pose = dict(zip("XYZWPR", pose))
        except Exception:
            return
        dets = (self.last or {}).get("dets", [])
        hh = self.cmd.cfg["extcam"].get("h") or {}
        now = time.time()
        miss = getattr(self, "_miss", {})
        for name in need:
            key = "base_ring" if name == "base" and "base_ring" in self.runner.parts else name
            p = self.runner.parts.get(key)
            if not p:
                continue
            seen = any(np.hypot(d["x"] - p["x"], d["y"] - p["y"]) < w.get("near_mm", 45) for d in dets if not d.get("ignored"))
            if seen or self._hidden_by_arm(p["x"], p["y"], hh.get(key, 15), pose):
                miss.pop(name, None)
                continue
            miss.setdefault(name, now)
            if now - miss[name] > w.get("missing_s", 5):
                self._miss = {}
                self.log(f"STOP: the camera no longer sees the {name} where it was (X={p['x']:.0f} Y={p['y']:.0f}), "
                         "and the arm is not in the way. Task stopped.")
                self.task["error"] = f"The {name} is gone from the table: task stopped."
                self.cmd.stop()
                return
        self._miss = miss

    def snap_ext(self):
        """'Take a photo' with the wrist camera: go to the view pose first if the robot is elsewhere."""
        if not self._at_view():
            self.cmd.goto_home()
            time.sleep(0.8)
        self.grab_ext()

    def grab_ext(self, save=True):
        """Analyse the current frame of the fixed camera (no robot move). save=True keeps the frame
        (data/extsnaps) and logs it; the continuous watch does neither."""
        import cv2
        if self.orb:
            return self._grab_orb(save)
        f = None
        for _ in range(40):
            f = self.ext.latest(0.5)
            if f is not None:
                break
            time.sleep(0.05)
        if f is None:
            raise RuntimeError("No image from the external camera. Is it plugged in (and the viewer window closed)?")
        if save:
            ex = self.cmd.cfg.get("extcam") or {}
            folder = ROOT / "data" / "wristcam" if ex.get("mode") == "wrist" else EXTSNAPS
            folder.mkdir(parents=True, exist_ok=True)
            name = time.strftime("%Y%m%d_%H%M%S.png")
            cv2.imwrite(str(folder / name), f)
            self.log(f"photo saved: {folder.name}/{name} ({len(list(folder.glob('2*.png')))} in total)")
        from PIL import Image
        img = Image.fromarray(cv2.cvtColor(f, cv2.COLOR_BGR2GRAY))
        self.analyse(img, {"time": time.strftime("%H:%M:%S"), "process": "external camera"},
                     cal=self.cal_ext, k=1.0, ext=True, quiet=not save, colour=f)

    # -- Orbbec on the wrist -----------------------------------------------
    def _still_pair(self):
        """Colour + depth taken with the robot standing still, and the pose they were taken at."""
        p0, _ = self.cmd.current()
        col, dep = self.ext.pair()
        p1, _ = self.cmd.current()
        if col is None:
            raise RuntimeError("No image from the Orbbec camera. Start the helper in a terminal: "
                               "sudo -E .venv/bin/python tools/orbbec_server.py (and close OrbbecViewer)")
        if max(abs(p0[i] - p1[i]) for i in range(3)) > 0.5 or abs(p0[5] - p1[5]) > 0.3:
            return None, None, None              # the arm moved while the frame was taken
        return col, dep, p1

    def _grab_orb(self, save):
        import cv2
        from orbcam import DepthCal
        from PIL import Image
        if self.he is None:
            raise RuntimeError("The Orbbec camera is not calibrated yet: put one part under the gripper, "
                               "gripper vertical 15-25 cm above it, and press Camera calibration.")
        col, dep, pose = self._still_pair()
        if col is None:
            return
        if save:
            folder = ROOT / "data" / "orbsnaps"
            folder.mkdir(parents=True, exist_ok=True)
            stem = time.strftime("%Y%m%d_%H%M%S")
            cv2.imwrite(str(folder / f"{stem}.png"), col)
            np.save(folder / f"{stem}_depth.npy", dep)
            (folder / f"{stem}_pose.json").write_text(json.dumps([float(v) for v in pose]))
            self.log(f"photo saved: orbsnaps/{stem}.png ({len(list(folder.glob('2*.png')))} in total)")
        cal = DepthCal(self.he, dep, pose)
        cal.table_z = self.cmd.cfg["task"]["table_z"]
        self.frame_pose = list(pose)
        img = Image.fromarray(cv2.cvtColor(col, cv2.COLOR_BGR2GRAY))
        self.analyse(img, {"time": time.strftime("%H:%M:%S"), "process": "wrist Orbbec"},
                     cal=cal, k=1.0, ext=True, quiet=not save, colour=col)

    def _orb_dets(self, col, dep, pose, hwin=(6, 60)):
        """Parts in one Orbbec frame (no change to what the page shows): YOLO classes, depth positions."""
        import cv2, orient
        from orbcam import DepthCal, find_parts
        cal = DepthCal(self.he, dep, pose)
        gray = cv2.cvtColor(col, cv2.COLOR_BGR2GRAY)
        out = []
        model = self.det.model
        if model is not None and "hex" in model.names.values():
            from detect import parts
            for d in parts(model, col, imgsz=1280, keep=0.2):
                cc = cal.centre(d["box"], hwin)
                if not cc:
                    continue
                hk = self._part_h(d["cls"], cc[3])
                x, y = cal.to_robot(cc[0], cc[1], h=hk)
                d.update({"u": cc[0], "v": cc[1], "x": x, "y": y, "h": cc[3]})
                e = orient.edge_angle(gray, d["box"], d["cls"])
                if e is not None:
                    d["angle"], d["period"] = float(cal.dir_world(e[0], cc[0], cc[1], hk) % e[1]), e[1]
                out.append(d)
        if not out:
            for d in find_parts(col, dep, self.he, pose, (self.cmd.cfg.get("orbcam") or {}).get("heights"))[0]:
                if hwin[0] < d["h"] < hwin[1]:
                    out.append(d)
        return out

    def refine(self, key, x, y):
        """Robot stopped just above a part (or above where the held part goes): find that part again in the
        colour image (dark outline on the light table) and return its position {x, y, angle, period}, or
        None if it is not seen. Close up, a pixel is a fraction of a mm."""
        if self.cmd.dry_run or self.he is None or self.ext is None:
            return None
        import cv2, orient
        from orbcam import DepthCal
        time.sleep(0.3)                               # let the arm settle
        p0, _ = self.cmd.current()
        oc = self.cmd.cfg.get("orbcam") or {}
        name = {"base_ring": "base"}.get(key, key)
        h = self._part_h(name)
        dz = (oc.get("refine") or {}).get("look_dz")
        if dz:
            # Just above the part, the jaws hide half of it. Look from higher up, with the part in the middle
            # of the picture, then come back.
            from fanuc_cmd import LINEAR
            up = [p0[0], p0[1], p0[2] + dz, *p0[3:]]
            i = self.he.intr
            c = self.he.on_table(i["cx"], i["cy"], up, 2 * h, self.cmd.cfg["task"]["table_z"])
            look = [x - (c[0] - p0[0]), y - (c[1] - p0[1]), up[2], *p0[3:]]
            self.cmd.check_pose(look)
            self.cmd.send(LINEAR, up)
            self.cmd.send(LINEAR, look)
            time.sleep(0.4)
            pose, _ = self.cmd.current()
            col, dep = self.ext.pair()
            self.cmd.send(LINEAR, up)
            self.cmd.send(LINEAR, list(p0))
        else:
            pose = p0
            col, dep = self.ext.pair()
        if col is None:
            return None
        cal = DepthCal(self.he, dep, pose)
        cal.table_z = self.cmd.cfg["task"]["table_z"]
        g = cv2.GaussianBlur(cv2.cvtColor(col, cv2.COLOR_BGR2GRAY), (5, 5), 0)
        _, m = cv2.threshold(g, 0, 255, cv2.THRESH_BINARY_INV + cv2.THRESH_OTSU)
        m = cv2.morphologyEx(m, cv2.MORPH_OPEN, np.ones((9, 9), np.uint8))
        cs, _ = cv2.findContours(m, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE)
        H, W = g.shape
        search = (oc.get("refine") or {}).get("search_mm", 50)
        best = None
        h_top = self._part_h(name) * 2                # close up the outline is the part's top rim
        for c in cs:
            if cv2.contourArea(c) < 3000:
                continue                              # table holes, dirt
            fitc = self._circle_fit(c, W, H, cal, h_top, ((oc.get("radius") or {}).get(name)))
            if fitc is None:
                continue
            px, py, rad = fitc
            if not 12 <= rad <= 50:
                continue                              # not a part: a jaw pad, a shadow, the table edge
            dist = float(np.hypot(px - x, py - y))
            if dist < search and (best is None or dist < best[0]):
                mm = cv2.moments(c)
                u, v = mm["m10"] / mm["m00"], mm["m01"] / mm["m00"]
                best = (dist, u, v, px, py, cv2.boundingRect(c))
        try:
            LOOKS.mkdir(parents=True, exist_ok=True)
            stem = time.strftime(f"%Y%m%d_%H%M%S_{key}")
            cv2.imwrite(str(LOOKS / f"{stem}.jpg"), col, [cv2.IMWRITE_JPEG_QUALITY, 90])
            (LOOKS / f"{stem}_pose.json").write_text(json.dumps([float(a) for a in pose]))
        except Exception:
            pass
        if best is None:
            self.log(f"camera: {key} not seen within {search} mm of X={x:.1f} Y={y:.1f}")
            return None
        _, u, v, px, py, box = best
        out = {"x": px, "y": py}
        if not (oc.get("refine") or {}).get("use_xy", True):
            out = {"x": x, "y": y}                     # keep the home photo's position, correct only the rotation
        e = orient.edge_angle(cv2.cvtColor(col, cv2.COLOR_BGR2GRAY), box, name)
        ang = float(cal.dir_world(e[0], u, v, h) % e[1]) if e is not None else None
        if ang is not None and (oc.get("refine") or {}).get("use_angle", False):
            out["angle"], out["period"] = ang, e[1]
        self.log(f"camera close-up: {key} at X={px:.1f} Y={py:.1f}"
                 + (f" (angle {ang:.0f}, not used)" if ang is not None and "angle" not in out else ""))
        return out

    @staticmethod
    def _circle_fit(c, W, H, cal, h, r0=None):
        """Round parts cut by the image border or by a jaw pad: fit a circle, on the table, to the outline
        points that are not on the image border. -> (x, y, radius) or None."""
        import cv2
        hull = cv2.convexHull(c)[:, 0, :].astype(float)
        pts = []
        for k in range(len(hull)):
            a, b = hull[k], hull[(k + 1) % len(hull)]
            n = max(2, int(np.hypot(*(b - a)) // 3))
            pts += [a + (b - a) * s for s in np.linspace(0, 1, n, endpoint=False)]
        P = np.array(pts)
        P = P[(P[:, 0] > 8) & (P[:, 0] < W - 8) & (P[:, 1] > 8) & (P[:, 1] < H - 8)]
        if len(P) < 30:
            return None
        Wp = np.array([cal.to_robot(u, v, h=h) for u, v in P])
        A, b = np.c_[2 * Wp, np.ones(len(Wp))], (Wp ** 2).sum(1)
        for _ in range(3):
            s, *_ = np.linalg.lstsq(A, b, rcond=None)
            cx, cy = s[:2]
            r = float(np.sqrt(max(s[2] + cx * cx + cy * cy, 0)))
            d = np.abs(np.hypot(*(Wp - [cx, cy]).T) - r)
            k = d < max(2.5 * np.median(d), 1.0)
            if k.sum() < 20:
                return None
            A, b, Wp = A[k], b[k], Wp[k]
        if r0:                                         # known size: only the centre is free (stable on a short arc)
            c0 = np.array([cx, cy])
            for _ in range(10):
                d = Wp - c0
                n = np.hypot(*d.T)
                J = -d / n[:, None]
                c0 = c0 - np.linalg.lstsq(J, n - r0, rcond=None)[0]
            cx, cy, r = c0[0], c0[1], r0
        return float(cx), float(cy), r

    def _part_h(self, cls, measured=None):
        """Height used to place a part's outline centre: half the part's height (the outline seen by the
        tilted camera spans its top and its bottom)."""
        hs = (self.cmd.cfg.get("orbcam") or {}).get("heights") or {}
        if cls in hs:
            return float(hs[cls]) / 2
        return float(measured) / 2 if measured is not None else 0.0

    def calibrate_handeye(self):
        """Automatic camera calibration from home: the parts stay on the table, the robot shifts, rises and
        turns around its pose in small steps (the camera follows every part from frame to frame). From where
        the parts and the table appear each time, the camera's exact place and angle on the wrist are fitted."""
        from orbcam import HandEye, blobs, plane_nd
        c = self.cmd
        if c.dry_run:
            raise RuntimeError("Switch off Dry run first: the calibration moves the robot.")
        if self.ext is None or not self.ext.intr:
            raise RuntimeError("No Orbbec camera: is the camera service running?")
        t = c.cfg["task"]
        p0, _ = c.current()
        if abs(abs(p0[3]) - 180) > 2 or abs(p0[4]) > 2:
            raise RuntimeError("Put the gripper vertical (W 180, P 0) first, e.g. Go home.")
        if p0[2] - t["table_z"] < 200:
            raise RuntimeError("Too low: start from home (gripper at least 20 cm above the table).")
        intr = self.ext.intr
        # small steps (<= 10 mm, 15 deg) so every part can be followed from one frame to the next
        legs = [(30, 0, 0, 0), (-30, 0, 0, 0), (0, 30, 0, 0), (0, -30, 0, 0), (0, 0, 40, 0),
                (0, 0, 0, 45), (0, 0, 0, -45), (25, 25, 20, 30), (-25, -25, 20, -30)]
        path = [(0, 0, 0, 0)]
        for L in legs:
            n = max(1, int(np.ceil(max(abs(L[0]) / 10, abs(L[1]) / 10, abs(L[2]) / 20, abs(L[3]) / 15))))
            out = [tuple(v * k / n for v in L) for k in range(1, n + 1)]
            path += out + list(reversed(out[:-1])) + [(0, 0, 0, 0)]
        frames, tracks = [], None
        for i, (dx, dy, dz, dr) in enumerate(path):
            if self.task_go is not None and getattr(self, "_cancel", False):
                break
            q = list(p0)
            q[0] += dx; q[1] += dy; q[2] += dz; q[5] = tasklib._norm(q[5] + dr)
            c.check_pose(q)
            try:
                if i:
                    c.send(fanuc_cmd.LINEAR, q)
                time.sleep(0.6)                   # stopped at q (fine move): the pose is q, no slow read needed
                col, dep = self.ext.pair()
            except Exception as e:
                self.log(f"calibration {i + 1}/{len(path)}: {str(e)[:80]} - stopping here, fitting what was measured")
                break
            pose = q
            if dep is None:
                continue
            coef, bl = blobs(dep, col=col)
            try:
                cd = ROOT / "data" / "camera" / "calib"
                cd.mkdir(parents=True, exist_ok=True)
                import cv2
                cv2.imwrite(str(cd / f"{i:02d}.jpg"), col, [cv2.IMWRITE_JPEG_QUALITY, 95])
                np.save(cd / f"{i:02d}_depth.npy", dep)
                (cd / f"{i:02d}_pose.json").write_text(json.dumps(q))
            except Exception:
                pass
            if tracks is None:
                tracks = {k: (b[0], b[1]) for k, b in enumerate(bl)}
                self.log(f"calibration: following {len(tracks)} part(s) in the picture")
                if not tracks:
                    raise RuntimeError("No part seen on the table: put one or more parts in view and retry.")
            seen = {}
            for k, (pu, pv) in tracks.items():
                cand = [b for b in bl if np.hypot(b[0] - pu, b[1] - pv) < 70]
                if cand:
                    b = min(cand, key=lambda b: np.hypot(b[0] - pu, b[1] - pv))
                    seen[k] = (b[0], b[1], b[2])
                    tracks[k] = (b[0], b[1])
            if seen:
                frames.append({"pose": list(pose), "plane": plane_nd(coef, intr), "parts": seen})
                try:
                    (ROOT / "data" / "camera").mkdir(parents=True, exist_ok=True)
                    (ROOT / "data" / "camera" / "calib_frames.json").write_text(json.dumps(
                        [{"pose": f["pose"], "plane": [f["plane"][0].tolist(), f["plane"][1]],
                          "parts": {str(k): v for k, v in f["parts"].items()}} for f in frames]))
                except Exception:
                    pass
            if i % 5 == 0:
                self.log(f"calibration {i + 1}/{len(path)}: {len(seen)} part(s) seen")
        try:
            c.send(fanuc_cmd.LINEAR, list(p0))
        except Exception as e:
            self.log(f"(could not send the robot back home: {e})")
        if len(frames) < 10:
            raise RuntimeError(f"Only {len(frames)} good views: keep the parts in view and retry.")
        self.log(f"calibration: fitting on {len(frames)} views…")
        he, pts = HandEye.fit(frames, intr, t["table_z"])
        oc = c.cfg.get("orbcam") or {}
        path_ = ROOT / oc.get("handeye", "data/camera/handeye.json")
        path_.parent.mkdir(parents=True, exist_ok=True)
        he.save(path_, {"frames": [{"pose": f["pose"], "plane": [f["plane"][0].tolist(), f["plane"][1]],
                                     "parts": {str(k): v for k, v in f["parts"].items()}} for f in frames],
                        "time": time.strftime("%Y-%m-%d %H:%M:%S")})
        self.he = he
        r = he.res
        self.log(f"camera calibrated on {len(frames)} views: error mean {r['mean_mm']:.2f} mm, max {r['max_mm']:.2f} mm; "
                 f"camera tilted {r['tilt_deg']} deg, at {r['cam_in_tool']} mm from the tool point. "
                 f"Parts at " + "; ".join(f"X={v[0]} Y={v[1]}" for v in r["parts"].values()))
        if r["mean_mm"] > 2:
            self.log("WARNING: the calibration looks poor. Check the parts did not move, and retry.")

    def grab(self, after_ustick=None):
        if after_ustick is not None:
            info = self.robot.wait_new_snap(after_ustick, timeout=30)
            if info is None:
                raise TimeoutError("no new picture from the robot within 30 s")
        else:
            info = self.robot.status()
        self.log("downloading image…")
        img = self.robot.image(info)
        if 600 < img.width < 1000:
            # fast half-size image: bring it back to the full size, so calibration, labels and
            # part-shape thresholds all work in the same pixels
            from PIL import Image
            img = img.resize((img.width * 2, img.height * 2), Image.BICUBIC)
        SNAPS.mkdir(parents=True, exist_ok=True)
        img.save(SNAPS / time.strftime("%Y%m%d_%H%M%S.png"))
        # The calibration was made on full images (1272 x 1024). The tablet's Touch Up
        # preview is smaller: scale pixel positions back to the calibration size.
        k = CAL_W / img.width
        if img.width < 600:            # 320 x 256 Touch Up preview; 636 x 512 is the normal fast image
            self.log(f"WARNING: {img.width}x{img.height} preview image, not a full snap: coordinates scaled x{k:.2f}")
        self.analyse(img, info, cal=self.cal, k=k, ext=False)

    def _unparallax(self, x, y, cls, ext):
        """A part seen from above at an angle looks shifted away from the camera: pull it back."""
        if ext and self.orb:
            return x, y               # the depth gives the true position: no parallax correction
        if ext:
            hh = (self.cmd.cfg["extcam"].get("h") or {}).get(cls, 0)
            if hh:
                C = self.ext_c
                f = (C[2] - hh) / C[2]
                return C[0] + (x - C[0]) * f, C[1] + (y - C[1]) * f
            return x, y
        px = self.cmd.cfg.get("parallax") or {}
        hh = (px.get("h") or {}).get(cls, 0)
        if hh:
            cx, cy = px["cam_xy"]
            f = hh / px.get("cam_h", 630)
            return x + (cx - x) * f, y + (cy - y) * f
        return x, y

    def analyse(self, img, info, cal, k, ext, quiet=False, colour=None):
        with self.alock:
            self._analyse(img, info, cal, k, ext, quiet, colour)

    def _analyse(self, img, info, cal, k, ext, quiet, colour=None):
        self.an = (cal, k, ext)          # kept to draw robot targets back on this image
        gray = np.array(img)
        preview = img.width < 600
        dets, scene = [], None
        model = self.det.model
        if model is not None and "hex" in model.names.values():
            # part model: class, rotation, scene check
            import cv2, orient, scene as scn
            from detect import parts
            def locate(d, cls):
                # centre and rotation for the given class (the base is measured from its hole)
                o = orient.orient(gray, d["box"], cls)
                bx, by, bw, bh = d["box"]
                if colour is not None:
                    # wrist camera straight above: the YOLO box centre is the part centre. The shape-based
                    # centre (orient) was tuned on the old camera and is off by 2-6 mm here (once 27 mm);
                    # it is used only for the rotation.
                    u, v = bx + bw / 2, by + bh / 2
                    if hasattr(cal, "centre"):
                        # Orbbec: centre of the part's dark outline in the colour image (depth is too noisy)
                        from orbcam import dark_centre
                        cc = dark_centre(colour, tuple(int(round(a)) for a in d["box"]))
                        if cc:
                            u, v = cc
                    if False and cls in ("ring", "base", "base_ring"):   # off: the circle caught table holes (ring 5-11 mm off); the box was right once the jaw offset is compensated
                        # round parts with two flats: the YOLO box is loose (up to 40 px larger than the part,
                        # 11 mm off on 2026-12-17); the circle around the dark outline is the part itself
                        cc = orient.outline(gray, d["box"])
                        if cc is not None and len(cc) > 30:
                            (cu, cvv), rad = cv2.minEnclosingCircle(cv2.convexHull(cc.astype(np.float32)))
                            if abs(cu - u) < 40 and abs(cvv - v) < 40 and rad < 0.6 * max(bw, bh):
                                u, v = float(cu), float(cvv)
                else:
                    u, v = (o[0], o[1]) if o else (bx + bw / 2, by + bh / 2)
                x, y = cal.to_robot(u, v, h=self._part_h(cls, d.get("h"))) if hasattr(cal, "centre") else cal.to_robot(u * k, v * k)
                x, y = self._unparallax(x, y, cls, ext)
                d.update({"u": u, "v": v, "score": d["conf"], "x": x, "y": y, "in_box": self._inside(x, y)})
                d.pop("angle", None); d.pop("period", None)
                if colour is not None:
                    # wrist camera: rotation from the straight edges (hexagon sides, ring/base flats)
                    e = orient.edge_angle(gray, d["box"], cls)
                    if e is not None:
                        o = (u, v, e[0], e[1], e[2])
                if o and hasattr(cal, "dir_world"):
                    d["angle"] = float(cal.dir_world(o[2], u, v, self._part_h(cls, d.get("h"))) % o[3])
                    d["period"] = o[3]
                elif o:
                    # image angle -> robot angle through the calibration (local direction)
                    a = np.radians(o[2])
                    x2, y2 = cal.to_robot((u + 20 * np.cos(a)) * k, (v + 20 * np.sin(a)) * k)
                    x2, y2 = self._unparallax(x2, y2, cls, ext)
                    d["angle"] = float(np.degrees(np.arctan2(y2 - y, x2 - x)) % o[3])
                    d["period"] = o[3]
            # the wrist-camera model was trained on colour photos at 1280 px: give it the colour frame
            for d in parts(model, colour if colour is not None else gray,
                           imgsz=1280 if colour is not None else None):
                locate(d, d["cls"])
                dets.append(d)
            if not dets and hasattr(cal, "centre"):
                # Orbbec and YOLO sees nothing (not trained on this camera yet): parts from the depth alone
                from orbcam import find_parts
                for d in find_parts(colour, cal.dep, self.he, cal.pose, (self.cmd.cfg.get("orbcam") or {}).get("heights"))[0]:
                    d.update({"score": d["conf"], "in_box": self._inside(d["x"], d["y"])})
                    dets.append(d)
            dets.sort(key=lambda d: -d["conf"])
            sc = scn.interpret(dets)
            scene = {"scene": sc["scene"], "fit": sc.get("fit", 0), "message": sc["message"],
                     "parts": {p: dets.index(dd) for p, dd in sc.get("parts", {}).items()}}
            used = set(scene["parts"].values())
            # The scene decides what each object is: if YOLO said "base+ring" but the only
            # consistent scene says it is the base, show and use it as the base.
            for p, i in scene["parts"].items():
                d = dets[i]
                if d["cls"] != p:
                    quiet or self.log(f"object {i + 1}: YOLO said {d['cls']} ({d['conf']:.2f}), the scene says {p}")
                    d["yolo_cls"] = d["cls"]
                    d["cls"] = p
                    locate(d, p)
            for i, d in enumerate(dets):
                d["ignored"] = sc["scene"] != "unclear" and i not in used   # not one of the 3 parts: a distractor
            quiet or self.log(scene["message"])
        else:
            for u, v, score, box in self.det(gray):
                x, y = cal.to_robot(u * k, v * k)
                dets.append({"u": u, "v": v, "score": score, "box": box, "x": x, "y": y,
                             "in_box": self._inside(x, y)})
        jpg = None
        if not ext:            # the fixed camera's picture comes live from /api/frame.jpg
            small = img.copy()
            small.thumbnail((800, 800))
            buf = io.BytesIO()
            small.save(buf, "JPEG", quality=85)
            jpg = base64.b64encode(buf.getvalue()).decode()
        self.last = {"jpg": jpg, "w": img.width, "h": img.height,
                     "scale": k, "preview": preview,
                     "dets": dets, "scene": scene, "time": info.get("time"), "process": info.get("process"),
                     "source": "external" if ext else "robot"}
        if scene and self.busy != "task":
            pl = tasklib.plan(scene, dets)
            self.task = {"steps": pl["steps"], "i": -1, "waiting": False, "scene": scene["scene"],
                         "error": None if pl["ok"] else pl["error"], "message": pl.get("message")}
        self.img_seq += 1
        self.last["seq"] = self.img_seq
        if quiet:
            return
        self.log(f"image {info.get('time')}: {len(dets)} part(s) found"
                 + (f", best at X={dets[0]['x']:.1f} Y={dets[0]['y']:.1f}" if dets else ""))

    def _inside(self, x, y):
        c = self.cmd.cfg
        return c["work_x"][0] <= x <= c["work_x"][1] and c["work_y"][0] <= y <= c["work_y"][1]

    def snap(self):
        if self.ext is not None:
            self.snap_ext()
            return
        if not self.status().get("at_snap"):
            self.cmd.goto_snap()      # always photograph from the calibrated position
        before = self.robot.status().get("ustick")
        self.cmd.snap()
        self.grab(None if self.cmd.dry_run else before)

    def look_at(self, name, x, y):
        """Wrist camera straight above (x, y): find the part there and return its exact centre and
        rotation, or None. Seen from straight above, the centre does not depend on the part's height."""
        if self.look_cal is None:
            return None
        import orient
        from detect import parts
        from PIL import Image
        pose = self.cmd.goto_look(x, y)
        if self.cmd.dry_run:
            self.log(f"[dry run] look at the {name} with the wrist camera")
            return None
        time.sleep(0.4)
        before = self.robot.status().get("ustick")
        self.cmd.snap()
        info = self.robot.wait_new_snap(before, timeout=40)
        if info is None:
            self.log(f"look {name}: no picture from the wrist camera, keeping the fixed camera's position")
            return None
        img = self.robot.image(info)
        if 600 < img.width < 1000:
            img = img.resize((img.width * 2, img.height * 2), Image.BICUBIC)
        LOOKS.mkdir(parents=True, exist_ok=True)
        img.save(LOOKS / time.strftime(f"%Y%m%d_%H%M%S_{name}.png"))
        gray = np.array(img)
        k = CAL_W / img.width
        shift = np.array(pose[:2]) - np.array(self.look_ref[:2])
        cls = "base" if name in ("base", "base_ring", "assembled") else name
        to_xy = lambda u, v: np.array(self.look_cal.to_robot(u * k, v * k)) + shift
        best = None
        for d in parts(self.look_model, gray, keep=0.2):
            bx, by, bw, bh = d["box"]
            p = to_xy(bx + bw / 2, by + bh / 2)
            dist = float(np.hypot(*(p - [x, y])))
            score = dist - (40 if d["cls"] == cls else 0)
            if dist < 80 and (best is None or score < best[0]):
                best = (score, d)
        if best is None:
            self.log(f"look {name}: not found under the wrist camera, keeping the fixed camera's position")
            return None
        d = best[1]
        o = orient.orient(gray, d["box"], cls)
        bx, by, bw, bh = d["box"]
        u, v = (o[0], o[1]) if o else (bx + bw / 2, by + bh / 2)
        X, Y = to_xy(u, v)
        out = {"x": float(X), "y": float(Y)}
        if o:
            a = np.radians(o[2])
            X2, Y2 = to_xy(u + 20 * np.cos(a), v + 20 * np.sin(a))
            out["angle"] = float(np.degrees(np.arctan2(Y2 - Y, X2 - X)) % o[3])
            out["period"] = o[3]
        self.log(f"look {name}: X={X:.1f} Y={Y:.1f}" + (f" angle={out['angle']:.0f}" if "angle" in out else "")
                 + f" (fixed camera: X={x:.1f} Y={y:.1f}, diff {X - x:+.1f} {Y - y:+.1f} mm)")
        return out

    def _snap_for_task(self):
        if self.ext is not None:
            # check photo from the view pose
            self.cmd.goto_home()
            time.sleep(0.8)
            self.grab_ext()
            return self.last
        self.snap()
        return self.last

    def pick_part(self, i, back):
        d = self.last["dets"][i]
        cfg = self.cmd.cfg
        name = d.get("cls")
        if name not in ("ring", "hex"):
            raise RuntimeError(f"Picking a '{name}' is not set up (only ring and hexagon are picked in the task).")
        miss = [m for m in tasklib.missing_config(cfg) if m in ("table_z", "jaw_r0") or m.startswith(f"parts.{name}")]
        if miss:
            raise RuntimeError("Measure first (robot/config.yaml, task): " + ", ".join(miss))
        r = tasklib.grip_r(cfg, d.get("angle"), d.get("period", 360), name, cfg["task"].get("r_home", 0))
        z = cfg["task"]["table_z"] + cfg["task"]["parts"][name]["grip"]
        self.log(f"pick {name} at X={d['x']:.1f} Y={d['y']:.1f}, R={r:.1f}, Z={z:.1f}")
        self.cmd.pick_at(d["x"], d["y"], z, r)
        if back:
            self.cmd.goto_home()

    # -- robot -> image, previews, corrections, run history --------------------
    def to_image(self, x, y, cls=None):
        """Image pixel (u, v) of robot point (x, y) at the height of part `cls` (inverse of locate)."""
        if self.orb:
            pose = getattr(self, "live_pose", None) or self.frame_pose   # the live picture moves with the robot
            if self.he is None or not pose:
                return None
            t = self.cmd.cfg["task"]
            hh = ((self.cmd.cfg.get("orbcam") or {}).get("heights") or {}).get(cls, 0) if cls else 0
            return self.he.to_image(x, y, t["table_z"] + hh, pose)
        if not getattr(self, "an", None):
            return None
        cal, k, ext = self.an
        if ext and cls:
            hh = (self.cmd.cfg["extcam"].get("h") or {}).get(cls, 0)
            if hh:
                C = self.ext_c
                f = (C[2] - hh) / C[2]
                x, y = C[0] + (x - C[0]) / f, C[1] + (y - C[1]) / f
        want = np.array([x, y], float)
        uv = np.array([480.0, 270.0]) if not self.last else np.array([self.last.get("w", 960) / 2, self.last.get("h", 540) / 2])
        for _ in range(30):
            f0 = np.array(cal.to_robot(uv[0] * k, uv[1] * k))
            J = np.column_stack([(np.array(cal.to_robot((uv[0] + 1) * k, uv[1] * k)) - f0),
                                 (np.array(cal.to_robot(uv[0] * k, (uv[1] + 1) * k)) - f0)])
            try:
                step = np.linalg.solve(J, want - f0)
            except np.linalg.LinAlgError:
                return None
            uv = uv + step
            if np.abs(step).max() < 0.05:
                break
        return [float(uv[0]), float(uv[1])]

    def preview(self, sid):
        """Where the next step sends the jaws, drawn on the image: centre + the two jaw pads at the planned R."""
        rn = getattr(self, "runner", None)
        pv = rn.peek(sid) if rn else None
        if not pv:
            return None
        cls = pv["part"]
        c = self.to_image(pv["x"], pv["y"], cls)
        if not c:
            return None
        n = np.radians(pv["r"] - self.cmd.cfg["task"]["jaw_r0"])      # jaw closing direction, robot frame
        nx, ny, tx, ty = np.cos(n), np.sin(n), -np.sin(n), np.cos(n)
        rad = {"ring": 19, "hex": 16, "base": 22, "base_ring": 22}.get(cls, 18)
        jaws = []
        for sgn in (1, -1):
            cx, cy = pv["x"] + sgn * rad * nx, pv["y"] + sgn * rad * ny
            a = self.to_image(cx + 9 * tx, cy + 9 * ty, cls); b = self.to_image(cx - 9 * tx, cy - 9 * ty, cls)
            if a and b:
                jaws.append(a + b)
        return {**pv, "u": c[0], "v": c[1], "jaws": jaws}

    def _set_preview(self):
        try:
            tk = self.task
            if tk and 0 <= tk.get("i", -1) < len(tk["steps"]):
                tk["preview"] = self.preview(tk["steps"][tk["i"]]["id"])
            elif tk:
                tk["preview"] = None
        except Exception as e:
            self.log(f"(preview failed: {e})")

    CORR = ROOT / "data" / "corrections.json"
    CORR_ORB = ROOT / "data" / "corrections_orb.json"

    def corr_load(self):
        try:
            return json.loads((self.CORR_ORB if self.orb else self.CORR).read_text())
        except Exception:
            return {}

    def corr_mean(self):
        return {k: [float(np.mean([r[i] for r in v])) for i in range(4)] for k, v in self.corr_load().items() if v}

    def corr_save_run(self):
        rn = getattr(self, "runner", None)
        if not rn or not rn.off:
            return {"ok": False, "error": "No corrections in this run."}
        d = self.corr_load()
        for k, v in rn.off.items():
            d.setdefault(k, []).append([float(x) for x in (list(v) + [0, 0, 0, 0])[:4]])
            d[k] = d[k][-10:]                       # the last 10 runs
        (self.CORR_ORB if self.orb else self.CORR).write_text(json.dumps(d, indent=1))
        self.log("saved corrections: " + ", ".join(f"{k} X{v[0]:+.1f} Y{v[1]:+.1f} R{v[2]:+.1f}" for k, v in rn.off.items()))
        return {"ok": True, "corr": self.corr_mean()}

    def run_record(self, ev, **kw):
        r = getattr(self, "run_rec", None)
        if r is not None:
            r["events"].append({"t": time.strftime("%H:%M:%S"), "ev": ev, **kw})

    def run_save(self):
        r = getattr(self, "run_rec", None)
        if r is None:
            return
        try:
            r["off"] = {k: list(v) for k, v in (self.runner.off if self.runner else {}).items()}
            r["log"] = [l for l in self.logs if l[:8] >= r["start"]]
            (RUNS / r["id"] / "run.json").write_text(json.dumps(r, indent=1, default=float))
        except Exception as e:
            self.log(f"(could not save the run: {e})")

    def run_task(self, step_mode):
        cfg = self.cmd.cfg
        if self.cmd.dry_run and tasklib.missing_config(cfg):
            cfg = tasklib.with_placeholders(cfg)
            self.log("dry run: unmeasured task values replaced by placeholders, just to preview the steps")
        runner = tasklib.Runner(self.cmd, self._snap_for_task, self.log, cfg)
        runner.look_fn = self.look_at if self.look_cal is not None else None
        runner.refine_fn = self.refine if (self.orb and self.he is not None) else None
        self.runner = runner
        if self.ext is not None and self._at_view():
            self.grab_ext()          # keep the photo the task starts from (data/wristcam), to check positions afterwards
        runner.load_scene(self.last)
        cm = self.corr_mean()                         # orbbec: its own file (corrections_orb.json)
        if cm:
            runner.off = {k: list(v) for k, v in cm.items()}
            self.log("using saved corrections: " + ", ".join(f"{k} X{v[0]:+.1f} Y{v[1]:+.1f} R{v[2]:+.1f}" for k, v in cm.items()))
        self.cmd.progress = None
        # run history: start photo, detections, every step target, corrections, log
        rid = time.strftime("%Y%m%d_%H%M%S")
        (RUNS / rid).mkdir(parents=True, exist_ok=True)
        try:
            import cv2
            fr = self.ext.latest(2) if self.ext is not None else None
            if fr is not None:
                cv2.imwrite(str(RUNS / rid / "start.jpg"), fr, [cv2.IMWRITE_JPEG_QUALITY, 90])
        except Exception:
            pass
        self.run_rec = {"id": rid, "start": time.strftime("%H:%M:%S"), "step_mode": step_mode,
                        "w": (self.last or {}).get("w"), "h": (self.last or {}).get("h"),
                        "dets": [{k: v for k, v in d.items() if k in ("cls", "box", "u", "v", "x", "y", "angle", "conf", "ignored")}
                                 for d in (self.last or {}).get("dets", [])],
                        "scene": (self.last or {}).get("scene"), "saved_corr": cm, "events": [], "result": "running"}
        steps = self.task["steps"]
        try:
            self._task_loop(runner, steps, step_mode)
            self.run_rec["result"] = "finished"
        except Exception as e:
            self.run_rec["result"] = f"failed: {e}"
            raise
        finally:
            self.task["preview"] = None
            self.run_save()
        if not self._at_view():
            self.cmd.goto_home()

    def _task_loop(self, runner, steps, step_mode):
        for i, s in enumerate(steps):
            self.task["i"] = i
            self._set_preview()
            pv = self.task.get("preview")
            self.run_record("step", id=s["id"], target=({k: pv[k] for k in ("x", "y", "r", "u", "v", "what", "part")} if pv else None))
            if step_mode:
                self.task["waiting"] = True
                self.task_go.clear()
                while not self.task_go.wait(0.2):
                    if self.cmd.cancel.is_set():
                        raise RuntimeError("Task cancelled.")
                self.task["waiting"] = False
            s["state"] = "running"
            self.log(f"task step {i + 1}/{len(steps)}: {s['en']}")
            try:
                runner.run_step(s["id"])
            except Exception as e:
                s["state"] = "failed"
                self.task["error"] = str(e)
                raise
            s["state"] = "done"
        self.task["i"] = len(steps)
        self.log("task finished")

    def pick(self, x, y, back):
        self.log(f"pick at X={x:.1f} Y={y:.1f}")
        self.cmd.pick(x, y)
        if back:
            self.cmd.goto_snap()

    def handle(self, path, body):
        c = self.cmd
        if path == "/api/dry_run":
            if self.busy:
                return {"ok": False, "error": "wait for the current action"}
            c.dry_run = bool(body.get("on"))
            self.log("DRY RUN on: nothing is sent" if c.dry_run else "SEND TO ROBOT on: commands move the robot")
            return {"ok": True}
        if path == "/api/stop":
            ok = c.stop()
            return {"ok": True, "stopped": ok}
        if path == "/api/reset":
            # after a collision or an error: end the GUI sequence and clear the pending command
            c.cancel.set()
            for _ in range(20):
                if not self.busy:
                    break
                time.sleep(0.1)
            self.busy = None
            try:
                c.clear_cmd()
            except Exception as e:
                self.log(f"reset: could not clear R[31]: {e}")
            c.cancel.clear()
            self.log("reset: GUI ready. On the tablet: RESET, abort PC_SERVER, lift the robot, start PC_SERVER again")
            return {"ok": True}
        if path == "/api/cancel":
            c.cancel.set()
            self.log("cancel requested: stops after the current step (use the E-stop to stop now)")
            return {"ok": True}
        if path == "/api/image":
            return self.run("image", lambda: self.grab())
        if path == "/api/goto_snap":
            return self.run("go home", c.goto_home)
        if path == "/api/snap":
            return self.run("snap", self.snap)
        if path == "/api/handeye":
            return self.run("camera calibration", self.calibrate_handeye)
        if path == "/api/open":
            return self.run("open", lambda: c.send(fanuc_cmd.OPEN))
        if path == "/api/close":
            return self.run("close", lambda: c.send(fanuc_cmd.CLOSE))
        if path == "/api/task/plan":
            if not self.last or not self.last.get("scene"):
                return {"ok": False, "error": "Take a photo with the part model first."}
            pl = tasklib.plan(self.last["scene"], self.last["dets"])
            if pl["ok"]:
                self.task = {"steps": pl["steps"], "i": -1, "waiting": False, "error": None,
                             "scene": pl.get("scene"), "message": pl.get("message")}
            return pl
        if path == "/api/task/run":
            if not self.task or not self.task["steps"]:
                return {"ok": False, "error": "No task planned: take a photo first."}
            miss = tasklib.missing_config(c.cfg)
            if miss and not c.dry_run:
                return {"ok": False, "error": "Measure first (robot/config.yaml, task): " + ", ".join(miss)}
            if not c.cfg.get("joint_cmd") and not c.dry_run:
                return {"ok": False, "error": "PC_SERVER needs command 6 (joint angles) for the task."}
            for s in self.task["steps"]:
                s["state"] = "todo"
            self.task.update(i=0, error=None, step_mode=bool(body.get("step_mode", True)))
            return self.run("task", lambda: self.run_task(self.task["step_mode"]))
        if path == "/api/task/next":
            self.task_go.set()
            return {"ok": True}
        if path == "/api/task/nudge":
            # only while the task is paused between steps (the robot is not moving)
            if not (self.task and self.task.get("waiting") and getattr(self, "runner", None)):
                return {"ok": False, "error": "Nudge only while the task waits for Next step."}
            dx, dy, dr, dz = (max(-5.0, min(5.0, float(body.get(k, 0)))) for k in ("dx", "dy", "dr", "dz"))
            try:
                self.runner.nudge(dx, dy, dr, dz)
            except Exception as e:
                return {"ok": False, "error": str(e)}
            self.run_record("nudge", target=self.runner.focus, dx=dx, dy=dy, dr=dr, dz=dz)
            self._set_preview()
            return {"ok": True, "off": self.runner.off}
        if path == "/api/corr/save":
            return self.corr_save_run()
        if path == "/api/corr/reset":
            (app.CORR_ORB if app.orb else app.CORR).write_text("{}")
            app.log("saved corrections cleared")
            return {"ok": True}
        if path == "/api/pick" and "i" in body:
            return self.run("pick", lambda: self.pick_part(int(body["i"]), bool(body.get("back"))))
        if path == "/api/pick":
            if "u" in body:
                x, y = self.cal.to_robot(float(body["u"]), float(body["v"]))
            else:
                x, y = float(body["x"]), float(body["y"])
            return self.run("pick", lambda: self.pick(x, y, bool(body.get("back"))))
        if path == "/api/to_robot":
            k = (self.last or {}).get("scale", 1.0)
            x, y = self.cal.to_robot(float(body["u"]) * k, float(body["v"]) * k)
            return {"ok": True, "x": x, "y": y, "in_box": self._inside(x, y)}
        return {"ok": False, "error": "unknown"}


def serve(app, port):
    class H(BaseHTTPRequestHandler):
        def log_message(self, *a):
            pass

        def _send(self, code, data, ctype="application/json"):
            if not isinstance(data, bytes):
                data = json.dumps(data, default=_plain).encode()
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            self.path, _, self.raw_q = self.path.partition("?")
            if self.path in ("/", "/index.html"):
                return self._send(200, (GUI / "index.html").read_bytes(), "text/html; charset=utf-8")
            if self.path.startswith("/static/"):
                f = (GUI / "static" / self.path[len("/static/"):]).resolve()
                if not str(f).startswith(str((GUI / "static").resolve())) or not f.is_file():
                    return self._send(404, {"error": "not found"})
                ctype = {".js": "text/javascript", ".stl": "application/octet-stream"}.get(f.suffix, "application/octet-stream")
                return self._send(200, f.read_bytes(), ctype)
            if self.path.startswith("/api/frame.jpg"):
                j = app.ext.jpeg() if app.ext is not None else None
                if not j:
                    return self._send(503, {"error": "no frame"})
                return self._send(200, j, "image/jpeg")
            if self.path.startswith("/api/depth.jpg"):
                j = app.ext.depth_jpeg() if app.ext is not None and hasattr(app.ext, "depth_jpeg") else None
                if not j:
                    return self._send(503, {"error": "no depth"})
                return self._send(200, j, "image/jpeg")
            if self.path == "/api/live.mjpg":
                if app.ext is None:
                    return self._send(404, {"error": "no external camera"})
                self.send_response(200)
                self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
                self.end_headers()
                try:
                    while True:
                        j = app.ext.jpeg()
                        if j:
                            self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(j) + j + b"\r\n")
                        time.sleep(1 / 12)
                except (BrokenPipeError, ConnectionResetError):
                    return
            if self.path == "/api/status":
                return self._send(200, app.status())
            if self.path == "/api/last":
                return self._send(200, app.last or {})
            if self.path == "/runs":
                return self._send(200, (GUI / "runs.html").read_bytes(), "text/html; charset=utf-8")
            if self.path == "/api/runs":
                out = []
                for d in sorted(RUNS.glob("*/run.json"), reverse=True)[:60]:
                    try:
                        j = json.loads(d.read_text())
                        out.append({"id": j["id"], "result": j.get("result"), "off": j.get("off"),
                                    "steps": sum(1 for e in j["events"] if e["ev"] == "step"),
                                    "nudges": sum(1 for e in j["events"] if e["ev"] == "nudge")})
                    except Exception:
                        pass
                return self._send(200, out)
            m = re.fullmatch(r"/api/runs/(\d{8}_\d{6})(/img)?", self.path)
            if m:
                p = RUNS / m.group(1) / ("start.jpg" if m.group(2) else "run.json")
                if not p.is_file():
                    return self._send(404, {"error": "no such run"})
                return self._send(200, p.read_bytes(), "image/jpeg" if m.group(2) else "application/json")
            if self.path == "/label":
                return self._send(200, (GUI / "label.html").read_bytes(), "text/html; charset=utf-8")
            if self.path.startswith("/api/label/"):
                return self._label_get()
            # static files: fonts/ and logos only, no path traversal
            p = (GUI / self.path.lstrip("/")).resolve()
            if p.suffix in STATIC and p.is_file() and GUI in p.parents:
                return self._send(200, p.read_bytes(), STATIC[p.suffix])
            self._send(404, {"error": "not found"})

        def _label_get(self):
            import labels
            from urllib.parse import parse_qs
            q = parse_qs(self.raw_q)
            stem = (q.get("stem") or [""])[0]
            if stem and stem not in labels.photos():
                return self._send(404, {"error": "unknown photo"})
            if self.path == "/api/label/list":
                return self._send(200, [{"stem": s, "done": labels.is_done(s)} for s in labels.photos()])
            if self.path == "/api/label/get":
                return self._send(200, labels.load(stem))
            if self.path == "/api/label/img":
                img = cv2.imread(str(labels.SNAPS / f"{stem}.png"))
                return self._send(200, cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 90])[1].tobytes(), "image/jpeg")
            self._send(404, {"error": "not found"})

        def do_POST(self):
            n = int(self.headers.get("Content-Length") or 0)
            body = json.loads(self.rfile.read(n) or b"{}")
            if self.path.split("?")[0] == "/api/label/save":
                import labels
                if body.get("stem") not in labels.photos():
                    return self._send(200, {"ok": False, "error": "unknown photo"})
                labels.save(body["stem"], {"boxes": body.get("boxes", []), "done": bool(body.get("done"))})
                return self._send(200, {"ok": True})
            if self.path.split("?")[0] == "/api/label/trash":
                import labels
                stem = body.get("stem")
                if stem not in labels.photos():
                    return self._send(200, {"ok": False, "error": "unknown photo"})
                trash = labels.SNAPS / "trash"          # moved, not deleted: put it back from here if needed
                trash.mkdir(exist_ok=True)
                (labels.SNAPS / f"{stem}.png").rename(trash / f"{stem}.png")
                lab = labels.LABELS / f"{stem}.json"
                if lab.exists():
                    lab.rename(trash / f"{stem}.json")
                return self._send(200, {"ok": True})
            if self.path.split("?")[0] == "/api/label/export":
                import labels
                out = {"wrist": "yolo_wrist", "ext": "yolo_ext", "orbbec": "yolo_orb"}.get(labels.SET, "yolo_parts")
                return self._send(200, {"ok": True, "n": labels.export(ROOT / "data" / out)})
            try:
                self._send(200, app.handle(self.path, body))
            except Exception as e:
                self._send(200, {"ok": False, "error": str(e)})

    srv = ThreadingHTTPServer(("127.0.0.1", port), H)   # local only
    app.log(f"GUI on http://localhost:{port}  (DRY RUN)")
    srv.serve_forever()


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--port", type=int, default=8800)
    ap.add_argument("--model", help="YOLO .pt model (default: dark-blob detector)")
    a = ap.parse_args()
    serve(App(a.model), a.port)
