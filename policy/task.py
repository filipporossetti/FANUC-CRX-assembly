"""The assembly task: ring onto the base, then the hexagon (screw) onto the ring.

plan(scene, dets) turns the scene seen in the last photo into a list of steps. Each step is a
small dict the GUI can show; run_step() executes one step with the robot Commander.

Geometry, all heights from robot/config.yaml `task:` (measured on the parts, mm):
  table_z            tool point (middle of the pads) level with the table surface
  parts.<name>.height   part height on the table
  parts.<name>.grip     height above the part's bottom where the middle of the pads goes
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
    "separate": ["above_ring", "grasp_ring", "above_base", "lower_ring", "photo_check_base_ring",
                 "above_hex", "grasp_hex", "above_base_ring", "lower_hex", "screw", "photo_check_assembled"],
    "base_ring": ["above_hex", "grasp_hex", "above_base_ring", "lower_hex", "screw", "photo_check_assembled"],
    "assembled": [],
}
LABEL = {
    "above_ring": ("Go above the ring, jaws open and aligned", "Sopra l'anello, pinza aperta e allineata"),
    "grasp_ring": ("Go down and grip the ring", "Scendi e prendi l'anello"),
    "above_base": ("Carry the ring above the base, aligned", "Porta l'anello sopra la base, allineato"),
    "lower_ring": ("Lower the ring onto the base and release", "Appoggia l'anello sulla base e rilascia"),
    "above_hex": ("Go above the hexagon, jaws open and aligned", "Sopra l'esagono, pinza aperta e allineata"),
    "grasp_hex": ("Go down and grip the hexagon", "Scendi e prendi l'esagono"),
    "above_base_ring": ("Carry the hexagon above the ring", "Porta l'esagono sopra l'anello"),
    "lower_hex": ("Lower the hexagon onto the ring", "Appoggia l'esagono sull'anello"),
    "pick_ring": ("Pick the ring", "Prendi l'anello"),
    "place_ring": ("Put the ring on the base", "Metti l'anello sulla base"),
    "photo_check_base_ring": ("Photo: check ring on base", "Foto: controlla anello sulla base"),
    "pick_hex": ("Pick the hexagon", "Prendi l'esagono"),
    "place_hex": ("Put the hexagon on the ring", "Metti l'esagono sull'anello"),
    "screw": ("Screw the hexagon in", "Avvita l'esagono"),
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

    def load_scene(self, last):
        sc = last["scene"]
        self.parts = {name: last["dets"][i] for name, i in sc["parts"].items()}

    def _r_now(self):
        return self.cmd.current()[0][5]

    def _pick_target(self, name):
        cfg, t = self.cfg, self.cfg["task"]
        d = self.parts[name]
        r = grip_r(cfg, d.get("angle"), d.get("period", 360), name, t.get("r_home", 0))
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
        if sid in ("grasp_ring", "grasp_hex"):
            name = sid.split("_")[1]
            d, r, z = self._pick_target(name)
            self.log(f"{sid}: down to Z={z:.1f}, close, up")
            c.send(LINEAR, c._vertical(d["x"], d["y"], z, r))
            c.send(CLOSE)
            c.send(LINEAR, c._vertical(d["x"], d["y"], z + up, r))
            self.held = (name, r)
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
            clear = t.get("place_clearance", 3)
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
            c.screw(s.get("step_deg", 60), s.get("steps", 3), s.get("down_mm", 0))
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
