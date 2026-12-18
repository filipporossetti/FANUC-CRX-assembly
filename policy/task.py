"""The assembly task: ring onto the base, then the hexagon (screw) onto the ring.

plan(scene, dets) turns the scene seen in the last photo into a list of steps. Each step is a
small dict the GUI can show; run_step() executes one step with the robot Commander.

Geometry, all heights from robot/config.yaml `task:` (measured on the parts, mm):
  table_z            tool point (the pad tips) level with the table surface
  parts.<name>.height   part height on the table
  parts.<name>.grip     height above the part bottom where the pad tips go
  seat.<name>           where the bottom of the placed part ends up, above the table
  jaw_r0             gripper R at which the jaws close along the robot +X axis
  angle_offset.<name>   extra rotation so the jaws close on the right faces of the part
  ring_on_base       ring angle relative to the base flat when seated (deg)
Angles from orient.py are in robot degrees, with the part's symmetry period.
"""
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "robot"))
from fanuc_cmd import LINEAR, OPEN, CLOSE  # noqa: E402

SEQUENCE = {
    # every step ends with the gripper just above where it works next: that is where step-by-step stops
    "separate": ["hover_ring", "grasp_ring", "lower_ring", "hover_hex", "grasp_hex", "screw", "photo_check_assembled"],
    "base_ring": ["hover_hex", "grasp_hex", "screw", "photo_check_assembled"],
    "assembled": [],
}
LABEL = {
    "above_ring": ("Go above the ring, jaws open and aligned", "Sopra l'anello, pinza aperta e allineata"),
    "hover_ring": ("Go straight to just above the ring, jaws open", "Vai dritto appena sopra l'anello, pinza aperta"),
    "hover_hex": ("Go straight to just above the hexagon, jaws open", "Vai dritto appena sopra l'esagono, pinza aperta"),
    "hover_base": ("Hold the ring just above the base: check, nudge if needed", "Tieni l'anello appena sopra la base: controlla, correggi"),
    "hover_base_ring": ("Hold the hexagon just above the ring: check, nudge if needed", "Tieni l'esagono appena sopra l'anello: controlla, correggi"),
    "grasp_ring": ("Grip the ring and carry it just above the base", "Prendi l'anello e portalo appena sopra la base"),
    "above_base": ("Carry the ring above the base, aligned", "Porta l'anello sopra la base, allineato"),
    "lower_ring": ("Lower the ring onto the base, release, lift", "Appoggia l'anello sulla base, rilascia, risali"),
    "above_hex": ("Go above the hexagon, jaws open and aligned", "Sopra l'esagono, pinza aperta e allineata"),
    "grasp_hex": ("Grip the hexagon and carry it just above the ring", "Prendi l'esagono e portalo appena sopra l'anello"),
    "above_base_ring": ("Carry the hexagon above the ring", "Porta l'esagono sopra l'anello"),
    "lower_hex": ("Lower the hexagon onto the ring", "Appoggia l'esagono sull'anello"),
    "pick_ring": ("Pick the ring", "Prendi l'anello"),
    "place_ring": ("Put the ring on the base", "Metti l'anello sulla base"),
    "photo_check_base_ring": ("Photo: check ring on base", "Foto: controlla anello sulla base"),
    "pick_hex": ("Pick the hexagon", "Prendi l'esagono"),
    "place_hex": ("Put the hexagon on the ring", "Metti l'esagono sull'anello"),
    "screw": ("Lower the hexagon onto the ring and screw it in", "Appoggia l'esagono sull'anello e avvitalo"),
    "photo_check_assembled": ("Photo: check assembled", "Foto: controlla assemblato"),
}


def missing_config(cfg):
    """Names of the task values still to be measured (null in config.yaml)."""
    t = cfg.get("task") or {}
    miss = [k for k in ("table_z", "jaw_r0") if t.get(k) is None]
    for p in ("ring", "hex"):
        for k in ("height", "grip"):
            if (t.get("parts", {}).get(p) or {}).get(k) is None:
                miss.append(f"parts.{p}.{k}")
    for s in ("ring", "hex"):
        if (t.get("seat") or {}).get(s) is None:
            miss.append(f"seat.{s}")
    return miss


def plan(scene, dets):
    """scene: scene.interpret() result as stored in the GUI ({scene, parts: {name: det index}})."""
    if not scene or scene.get("scene") in (None, "unclear"):
        return {"ok": False, "error": "Unclear scene: check the table and take a new photo.", "steps": []}
    names = SEQUENCE[scene["scene"]]
    if not names:
        return {"ok": True, "steps": [], "message": "Already assembled: nothing to do."}
    return {"ok": True, "scene": scene["scene"],
            "steps": [{"id": n, "en": LABEL[n][0], "it": LABEL[n][1], "state": "todo"} for n in names]}


def _norm(a):
    return (a + 180) % 360 - 180


PLACEHOLDERS = {"jaw_r0": 0.0, "parts": {"ring": {"height": 20, "grip": 10}, "hex": {"height": 20, "grip": 10}},
                "seat": {"ring": 25, "hex": 45}}


def with_placeholders(cfg):
    """Copy of cfg where unmeasured task values get rough placeholders (dry run preview only)."""
    import copy
    c = copy.deepcopy(cfg)
    t = c["task"]
    t["jaw_r0"] = PLACEHOLDERS["jaw_r0"] if t.get("jaw_r0") is None else t["jaw_r0"]
    for p, v in PLACEHOLDERS["parts"].items():
        for k, x in v.items():
            if t["parts"][p].get(k) is None:
                t["parts"][p][k] = x
    for k, x in PLACEHOLDERS["seat"].items():
        if t["seat"].get(k) is None:
            t["seat"][k] = x
    return c


def grip_r(cfg, angle, period, name, near):
    """Gripper R for a part angle: jaws on the right faces, the symmetric copy nearest to `near`."""
    t = cfg["task"]
    r = t["jaw_r0"] + (angle or 0) + (t.get("angle_offset") or {}).get(name, 0)
    best = min((r + k * period for k in range(-6, 7)), key=lambda v: abs(_norm(v - near)))
    return _norm(best)


class Runner:
    """Executes the plan step by step. Keeps what it learned (where the base is, how the ring was gripped)."""

    def __init__(self, cmd, snap_fn, log, cfg=None):
        self.cmd, self.snap_fn, self.log = cmd, snap_fn, log
        self.cfg = cfg or cmd.cfg
        self.parts = {}        # name -> det (x, y, angle, period)
        self.held = None       # (name, R used to grip)
        self.off = {}          # target name -> [dx, dy, dr] nudged by the operator while hovering
        self.focus = None      # target the gripper is currently aligned on (for nudges)
        self.look_fn = None    # wrist camera straight above a part: (name, x, y) -> {x, y, angle, period} or None
        self.looked = set()
        self.refine_fn = None  # Orbbec on the wrist, robot stopped: (key, x, y) -> {x, y, angle, period} or None

    def _look(self, key):
        """Refine a part's position with the wrist camera (once per part)."""
        use = (self.cfg.get("look") or {}).get("use") or []
        name = "base" if key in ("base", "base_ring") else key
        if not self.look_fn or name not in use or key in self.looked or key not in self.parts:
            return
        d = self.parts[key]
        r = self.look_fn(key, d["x"], d["y"])
        self.looked.add(key)
        if r:
            self.parts[key] = {**d, **r}

    def _recentre(self, key, place=None):
        """Robot stopped just above part `key` (or above it holding `place`): measure the part again with the
        wrist camera and move straight over it if it is off. Repeats until it is within tolerance."""
        rc = (self.cfg.get("orbcam") or {}).get("refine") or {}
        if not self.refine_fn or not rc.get("on", True) or key not in self.parts:
            return
        tol, tol_r, big = rc.get("tol_mm", 0.7), rc.get("tol_deg", 2.0), rc.get("max_mm", 20)
        for i in range(rc.get("tries", 3)):
            d = self.parts[key]
            m = self.refine_fn(key, d["x"], d["y"])
            if not m:
                self.log(f"recentre {key}: not seen by the camera, keeping the position")
                return
            dx, dy = m["x"] - d["x"], m["y"] - d["y"]
            da = 0.0
            if m.get("angle") is not None and d.get("angle") is not None:
                per = m.get("period") or d.get("period") or 360
                da = (m["angle"] - d["angle"] + per / 2) % per - per / 2
            dist = (dx * dx + dy * dy) ** 0.5
            if dist > big:
                self.log(f"recentre {key}: camera says {dist:.1f} mm away, too far to trust: keeping the position")
                return
            if dist < tol and abs(da) < tol_r:
                self.log(f"recentre {key}: centred (off by {dist:.1f} mm, {da:+.1f} deg)")
                return
            new = {**d, "x": m["x"], "y": m["y"]}
            if m.get("angle") is not None:
                new["angle"] = d["angle"] + da if d.get("angle") is not None else m["angle"]
                new["period"] = m.get("period", d.get("period"))
            self.parts[key] = new
            p, _ = self.cmd.current()
            if place:
                tg, r, _ = self._place_target(place)
            else:
                tg, r, _ = self._pick_target(key)
            q = self.cmd._vertical(tg["x"], tg["y"], p[2], r)
            self.cmd.check_pose(q)
            self.log(f"recentre {key} ({i + 1}): moving {dx:+.1f} {dy:+.1f} mm, {da:+.1f} deg")
            self.cmd.send(LINEAR, q)
        self.log(f"recentre {key}: still not within {tol} mm after {rc.get('tries', 3)} tries, check by eye")

    def _apply(self, key, x, y, r):
        dx, dy, dr = self.off.get(key, (0.0, 0.0, 0.0, 0.0))[:3]
        return x + dx, y + dy, _norm(r + dr)

    def nudge(self, dx, dy, dr, dz=0.0):
        """Operator correction while hovering: move now and remember it for the rest of this target."""
        if not self.focus:
            raise RuntimeError("nothing to align on right now")
        o = self.off.setdefault(self.focus, [0.0, 0.0, 0.0, 0.0])
        o[0] += dx; o[1] += dy; o[2] += dr; o[3] += dz
        p, _ = self.cmd.current()
        q = list(p); q[0] += dx; q[1] += dy; q[2] += dz; q[5] = _norm(q[5] + dr)
        self.cmd.check_pose(q)
        self.cmd.send(LINEAR, q)
        self.log(f"nudge {self.focus}: total offset dx={o[0]:+.1f} dy={o[1]:+.1f} dz={o[3]:+.1f} dR={o[2]:+.1f}")
        # keep every correction on disk: repeated offsets in the same direction are a calibration error to fix
        try:
            import csv, time
            f = Path(__file__).resolve().parents[1] / "data" / "nudges.csv"
            d = self.parts.get(self.focus) or {}
            new = not f.exists()
            with open(f, "a", newline="") as fh:
                w = csv.writer(fh)
                if new:
                    w.writerow(["time", "target", "x", "y", "u", "v", "angle", "dx", "dy", "dz", "dr"])
                w.writerow([time.strftime("%Y-%m-%d %H:%M:%S"), self.focus, round(d.get("x", 0), 1), round(d.get("y", 0), 1),
                            round(d.get("u", 0), 1), round(d.get("v", 0), 1), round(d.get("angle") or 0, 1),
                            o[0], o[1], o[3], o[2]])
        except Exception as e:
            self.log(f"(could not save the nudge: {e})")

    def peek(self, sid):
        """Where step `sid` will send the jaws' centre (no robot move): {x, y, r, part, what} or None."""
        keep = (self.focus, self.held, {k: list(v) for k, v in self.off.items()})
        try:
            if sid.startswith("hover_"):
                name = sid.split("_", 1)[1]
                d, r, _ = self._pick_target(name)
                return {"x": d["x"], "y": d["y"], "r": r, "part": name, "what": "pick"}
            if sid.startswith("grasp_"):
                name = sid.split("_", 1)[1]
                if not self.held:
                    _, r0, _ = self._pick_target(name)
                    self.held = (name, r0)
                tg, r, _ = self._place_target(name)
                return {"x": tg["x"], "y": tg["y"], "r": r, "part": "base" if name == "ring" else "base_ring", "what": "place"}
            if sid in ("lower_ring", "screw"):
                name = "ring" if sid == "lower_ring" else "hex"
                if not self.held:
                    return None
                tg, r, _ = self._place_target(name)
                return {"x": tg["x"], "y": tg["y"], "r": r, "part": "base" if name == "ring" else "base_ring", "what": "place"}
        except Exception:
            return None
        finally:
            self.focus, self.held = keep[0], keep[1]
            self.off.clear(); self.off.update(keep[2])
        return None

    def load_scene(self, last):
        sc = last["scene"]
        self.parts = {name: last["dets"][i] for name, i in sc["parts"].items()}

    def _r_now(self):
        return self.cmd.current()[0][5]

    def _pick_target(self, name):
        cfg, t = self.cfg, self.cfg["task"]
        d = dict(self.parts[name])
        r = grip_r(cfg, d.get("angle"), d.get("period", 360), name, t.get("r_home", 0))
        d["x"], d["y"], r = self._apply(name, d["x"], d["y"], r)
        self.focus = name
        return d, r, t["table_z"] + t["parts"][name]["grip"]

    def _place_target(self, name):
        t = self.cfg["task"]
        target = self.parts["base"] if name == "ring" else self.parts.get("base_ring") or self.parts["base"]
        if not self.held or self.held[0] != name:
            raise RuntimeError(f"the gripper is not holding the {name}")
        _, r_grip = self.held
        if name == "ring":
            ring = self.parts["ring"]
            turn = (target.get("angle") or 0) + t.get("ring_on_base", 0) - (ring.get("angle") or 0)
            r = _norm(r_grip + turn)
            r = min((_norm(r + k * 180) for k in (-1, 0, 1)), key=lambda v: abs(_norm(v - r_grip)))
        else:
            r = r_grip
        key = "base" if name == "ring" else "base_ring"
        if key == "base_ring" and "base_ring" not in self.off and "base" in self.off:
            # the ring was put where the operator corrected the base to: the hexagon goes on that same axis
            bx, by = self.off["base"][:2]
            self.off["base_ring"] = [bx, by, 0.0, 0.0]
            self.log(f"hexagon target: using the base correction dx={bx:+.1f} dy={by:+.1f}")
        target = dict(target)
        # fixed correction of where parts go onto the base, from the operator nudges (robot/config.yaml)
        po = t.get("place_offset") or [0, 0]
        target["x"], target["y"] = target["x"] + po[0], target["y"] + po[1]
        target["x"], target["y"], r = self._apply(key, target["x"], target["y"], r)
        self.focus = key
        return target, r, t["table_z"] + t["seat"][name] + t["parts"][name]["grip"]

    def run_step(self, sid):
        c, cfg = self.cmd, self.cfg
        t = cfg["task"]
        z0 = t["table_z"]
        up = cfg["approach_mm"]
        if sid in ("above_ring", "above_hex"):
            name = sid.split("_")[1]
            d, r, z = self._pick_target(name)
            self.log(f"{sid}: X={d['x']:.1f} Y={d['y']:.1f} part angle={d.get('angle')} -> R={r:.1f}, {up} mm above the grip")
            c.check_pose(c._vertical(d["x"], d["y"], z, r))
            c._work_ready()
            c.send(OPEN)
            c.send(LINEAR, c._vertical(d["x"], d["y"], z + up, r))
            return
        if sid in ("hover_ring", "hover_hex"):
            # straight from where the gripper is to just above the part (pad tips 5 mm above its top)
            name = sid.split("_")[1]
            # two cameras: look straight down at the part, and at where it goes, before touching anything
            self._look(name)
            self._look("base_ring" if "base_ring" in self.parts else "base")
            d, r, z = self._pick_target(name)
            zh = max(z0 + t["parts"][name]["height"] + t.get("pad_half", 10) + 5, z)
            self.log(f"{sid}: X={d['x']:.1f} Y={d['y']:.1f} part angle={d.get('angle')} -> R={r:.1f}, Z={zh:.1f}")
            c.check_pose(c._vertical(d["x"], d["y"], z, r))
            c._work_ready()
            c.send(OPEN)
            p, _ = c.current() if not c.dry_run else ([d["x"], d["y"], zh + 100] + [0, 0, 0], None)
            if p[2] < zh + 20:          # low (e.g. next to a part): rise first, so the move cannot sweep across it
                c.send(LINEAR, [p[0], p[1], zh + 40] + list(p[3:]))
            c.send(LINEAR, c._vertical(d["x"], d["y"], zh, r))
            self._recentre(name)
            return
        if sid in ("grasp_ring", "grasp_hex"):
            # down, grip, then straight to just above where the part goes (no stop in between)
            name = sid.split("_")[1]
            d, r, z = self._pick_target(name)
            # same grip as where it stopped: never spin by a whole period (60 deg on the hexagon) on the way down
            per = d.get("period") or 360
            r_now = c.current()[0][5] if not c.dry_run else r
            r = min((_norm(r + k * per) for k in range(-6, 7)), key=lambda v: abs(_norm(v - r_now)))
            self.log(f"{sid}: down to Z={z:.1f}, close")
            c.send(LINEAR, c._vertical(d["x"], d["y"], z, r))
            c.send(CLOSE)
            self.held = (name, r)
            tg, r2, zp = self._place_target(name)
            # held part's bottom 5 mm above where its top will end up
            zh = z0 + t["seat"][name] + t["parts"][name]["height"] + 5 + t["parts"][name]["grip"]
            travel = zh + 15
            c.check_pose(c._vertical(tg["x"], tg["y"], zp, r2))
            self.log(f"{sid}: lift and carry to X={tg['x']:.1f} Y={tg['y']:.1f} R={r2:.1f}, Z={zh:.1f}")
            c.send(LINEAR, c._vertical(d["x"], d["y"], travel, r))
            c.send(LINEAR, c._vertical(tg["x"], tg["y"], zh, r2))
            self._recentre("base" if name == "ring" else ("base_ring" if "base_ring" in self.parts else "base"), place=name)
            return
        if sid in ("hover_base", "hover_base_ring"):
            name = "ring" if sid == "hover_base" else "hex"
            tg, r, z = self._place_target(name)
            # held part's bottom 5 mm above where its top will end up
            zh = z0 + t["seat"][name] + t["parts"][name]["height"] + 5 + t["parts"][name]["grip"]
            self.log(f"{sid}: down to Z={zh:.1f} (held {name} just above its seat)")
            c.send(LINEAR, c._vertical(tg["x"], tg["y"], zh, r))
            self._recentre("base" if name == "ring" else ("base_ring" if "base_ring" in self.parts else "base"), place=name)
            return
        if sid in ("above_base", "above_base_ring"):
            name = "ring" if sid == "above_base" else "hex"
            tg, r, z = self._place_target(name)
            self.log(f"{sid}: X={tg['x']:.1f} Y={tg['y']:.1f} R={r:.1f}, {up} mm above")
            c.check_pose(c._vertical(tg["x"], tg["y"], z, r))
            c.send(LINEAR, c._vertical(tg["x"], tg["y"], z + up, r))
            return
        if sid in ("lower_ring", "lower_hex"):
            name = sid.split("_")[1]
            tg, r, z = self._place_target(name)
            # the hexagon stops a few mm above its estimated rest; the screw step lets it drop onto the thread
            clear = t.get("place_clearance", 3) if name == "ring" else t.get("screw", {}).get("drop_mm", 3)
            self.log(f"{sid}: down to Z={z + clear:.1f}" + (", release, up" if name == "ring" else ", keep holding"))
            c.send(LINEAR, c._vertical(tg["x"], tg["y"], z + clear, r))
            if name == "ring":
                c.send(OPEN)
                c.send(LINEAR, c._vertical(tg["x"], tg["y"], z + up, r))
                self.held = None
            return
        if sid in ("pick_ring", "pick_hex"):
            name = sid.split("_")[1]
            d = self.parts[name]
            r = grip_r(cfg, d.get("angle"), d.get("period", 360), name, cfg["task"].get("r_home", 0))
            z = z0 + t["parts"][name]["grip"]
            self.log(f"{sid}: X={d['x']:.1f} Y={d['y']:.1f} angle={d.get('angle')} -> R={r:.1f}, grip Z={z:.1f}")
            c.pick_at(d["x"], d["y"], z, r)
            self.held = (name, r)
        elif sid in ("place_ring", "place_hex"):
            name = sid.split("_")[1]
            target = self.parts["base"] if name == "ring" else self.parts.get("base_ring") or self.parts["base"]
            if not self.held or self.held[0] != name:
                raise RuntimeError(f"{sid}: the gripper is not holding the {name}")
            _, r_grip = self.held
            if name == "ring":
                # turn the ring from the angle it was picked at to the base's angle (+ fixed relation)
                ring = self.parts["ring"]
                turn = (target.get("angle") or 0) + t.get("ring_on_base", 0) - (ring.get("angle") or 0)
                r = _norm(r_grip + turn)
                # the ring repeats every 180 deg: use the closest equivalent turn
                r = min((_norm(r + k * 180) for k in (-1, 0, 1)), key=lambda v: abs(_norm(v - r_grip)))
            else:
                r = r_grip      # hexagon: any of its 6 faces fits, the screw step does the turning
            z = z0 + t["seat"][name] + t["parts"][name]["grip"]
            self.log(f"{sid}: onto X={target['x']:.1f} Y={target['y']:.1f}, R={r:.1f}, release Z={z:.1f}")
            c.place_at(target["x"], target["y"], z, r, keep_closed=(name == "hex"))
            if name == "ring":
                self.held = None
        elif sid == "screw":
            s = t.get("screw") or {}
            # lower the held hexagon to a few mm above its estimated rest on the thread
            tg, r, z = self._place_target("hex")
            ins = float(s.get("insert_mm") or 0)
            # insert_mm > 0: push the held hexagon that far below its rest height, into the thread entry
            clear = -ins if ins > 0 else s.get("drop_mm", 3)
            self.log(f"screw: lower the hexagon to Z={z + clear:.1f}" + (f" ({ins:.0f} mm into the thread, held)" if ins > 0 else ""))
            c.send(LINEAR, c._vertical(tg["x"], tg["y"], z + clear, r))
            step = s.get("step_deg", 60)
            if s.get("pitch"):
                import math
                per = s["pitch"] * abs(step) / 360.0               # follow the thread down (either turn direction)
                down = s.get("total_down", 10) - ins
                # the pad tips must stay above the ring top, or the jaws hit the ring
                hx = t["parts"]["hex"]
                tips_now = t["seat"]["hex"] + hx["grip"] - t.get("pad_half", 10) - ins
                room = tips_now - s.get("ring_top", 30) - s.get("tip_clear", 1)
                if room < down:
                    self.log(f"screw: only {max(room, 0):.1f} of {down} mm possible before the pads reach the ring top")
                    down = max(room, 0)
                n = max(1, round(down / per)) if down > 0 else 1
                if down <= 0:
                    per = 0.0
            else:
                per, n = 0.0, s.get("steps", 3)                     # pitch unknown: turn in place
            catch = int(s.get("catch_steps", 0))
            per *= s.get("follow", 1.0)        # go down a bit slower than the thread: never push on it
            if s.get("down_per_step") and down > 0:
                per = float(s["down_per_step"])  # fixed descent per turn step (operator 2026-12-17: 3 mm)
            if per > 0:
                # the catch turns stay at the same height: add enough turns after them to cover the whole depth
                n = catch + math.ceil(down / per)
            self.log(f"screw: {n} turns of {step} deg in all: {catch} at the same height to catch the thread, then down {per:.2f} mm each")
            # let go so the hexagon drops onto the thread by itself and finds its real height, then grip again
            if ins <= 0:
                c.send(OPEN)
                c.send(CLOSE)
            c.screw(step, n, per, catch)
            self.held = None
        elif sid.startswith("photo_check_"):
            want = sid.replace("photo_check_", "")
            last = self.snap_fn()
            got = (last or {}).get("scene", {}).get("scene")
            if got != want:
                raise RuntimeError(f"after the step the camera sees '{got}', expected '{want}'. Stopped.")
            self.load_scene(last)
            self.log(f"check ok: {want}")
        else:
            raise ValueError(sid)
