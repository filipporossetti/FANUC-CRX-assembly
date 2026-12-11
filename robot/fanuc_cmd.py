"""Command the robot from the PC through the generic PC_SERVER program.

FANUC controllers only move when a program runs on them, and this one has no
remote-motion option (RMI/Stream Motion are not installed). So the controller
runs one small generic program, PC_SERVER, written once on the tablet. It knows
nothing about the task: it waits for a command code and executes it.

Protocol (numeric registers, all checked free and unused):
    R[31]  command   PC writes it last, robot sets 0 when done
           1 = joint move to pose   2 = linear move to pose
           3 = gripper open         4 = gripper close
           5 = snap (Find 1 at the snap position: robot moves there first)
    R[32..37]  pose X Y Z W P R, World (User Frame 0), tool 1, mm / deg

Safety on this side: every pose is checked against the work box in
config.yaml before anything is written; a new command is refused while the
previous one is still running. Motion speed is fixed in PC_SERVER
(J 20 %, L 100 mm/s) and scaled again by the tablet override.
"""

import re
import sys
import threading
import time
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from fanuc_send import read_regs, write_reg  # noqa: E402
from fanuc_snap import Robot  # noqa: E402

R_CMD = 31
R_POSE = [32, 33, 34, 35, 36, 37]
JOINT, LINEAR, OPEN, CLOSE, SNAP = 1, 2, 3, 4, 5
NAMES = {JOINT: "joint move", LINEAR: "linear move", OPEN: "gripper open", CLOSE: "gripper close", SNAP: "snap"}


class Busy(RuntimeError):
    pass


class Commander:
    def __init__(self, cfg, robot=None, dry_run=True, log=print):
        self.cfg = cfg
        self.robot = robot or Robot(cfg)
        self.dry_run = dry_run
        self.log = log
        self.cancel = threading.Event()   # set it to stop a sequence after the current step

    def check_pose(self, pose):
        x, y, z = pose[:3]
        for v, key, name in ((x, "work_x", "X"), (y, "work_y", "Y"), (z, "work_z", "Z")):
            lo, hi = self.cfg[key]
            if not lo <= v <= hi:
                raise ValueError(f"{name}={v:.1f} is outside the work box {key}={self.cfg[key]}")

    def state(self):
        regs = read_regs(self.robot)
        return int(regs.get(R_CMD, 0))

    def send(self, code, pose=None, wait=True):
        if pose is not None:
            pose = [float(v) for v in pose]
            self.check_pose(pose)
        if self.cancel.is_set():
            raise RuntimeError("Sequence cancelled.")
        desc = NAMES[code] + (f" to X={pose[0]:.1f} Y={pose[1]:.1f} Z={pose[2]:.1f}" if pose else "")
        if self.dry_run:
            self.log(f"[dry run] {desc}")
            return
        if self.state() != 0:
            raise Busy("The robot is still busy with the last command, or PC_SERVER is not running.")
        if pose is not None:
            for reg, v in zip(R_POSE, pose):
                write_reg(self.robot, reg, round(v, 3))
        write_reg(self.robot, R_CMD, code, real=False)  # last: the robot starts on this
        self.log(f"sent: {desc}")
        if wait:
            self.wait_done()

    def wait_done(self, poll=0.3):
        t0 = time.time()
        while time.time() - t0 < self.cfg.get("cmd_timeout_s", 60):
            time.sleep(poll)
            if self.cancel.is_set():
                raise RuntimeError("Sequence cancelled while waiting for the robot.")
            if self.state() == 0:
                self.log(f"  done ({time.time() - t0:.1f}s)")
                return
        raise TimeoutError("No answer from the robot. Is PC_SERVER running (AUTO, cycle started)? "
                           "Check the tablet for an alarm.")

    def stop(self):
        """Stop now: HOLD (the robot decelerates on its path and stops), then
        ABORT ALL (PC_SERVER ends, so the move cannot be resumed by mistake).

        Works because HOLD, PAUSE and ABORT were taken off the controller's list of
        commands refused over HTTP ([HTTPKCL]CMDS[3,9,10], changed 2026-12-12; the
        original list is in robot/backup/httpkcl_original.va). RUN, MOVE, CONTNUE,
        STEP, EDIT... stay refused, so the network can stop the robot but not start it.

        This is a software stop, not an emergency stop: for that use the E-stop.
        Returns True if the controller accepted both commands.
        """
        self.cancel.set()
        if self.dry_run:
            self.log("[dry run] STOP: hold + abort all")
            return True
        ok = True
        for kcl in ("hold", "abort%20all"):
            try:
                txt = self.robot.get(f"/KCL/{kcl}").text
                if re.search(r"protected|HOST-238|cannot issue", txt, re.I):
                    ok = False
            except Exception as e:
                self.log(f"STOP: {kcl} failed: {e}")
                ok = False
        self.log("STOP: robot held and PC_SERVER aborted. Restart PC_SERVER on the tablet to continue."
                 if ok else "STOP could NOT be confirmed. Use the E-stop.")
        return ok

    @staticmethod
    def _parse(stamp):
        import datetime
        return datetime.datetime.strptime(stamp.title(), "%d-%b-%y %H:%M:%S")

    def _robot_clock(self):
        """Controller time, from the alarm log header (its clock differs from the PC's)."""
        try:
            log = re.sub(r"<[^>]*>", "", self.robot.get("/md/errall.ls").text)
            m = re.search(r"ERRALL\.LS.*?(\d{2}-[A-Z]{3}-\d{2} \d{2}:\d{2}:\d{2})", log)
            return self._parse(m.group(1)) if m else None
        except Exception:
            return None

    def clear_cmd(self):
        """Clear a pending command (R[31]=0). It does not move the robot: PC_SERVER
        only acts on a non-zero R[31], and resets it itself when a move ends."""
        if self.dry_run:
            self.log("[dry run] clear R[31]")
            return
        if self.state() != 0:
            write_reg(self.robot, R_CMD, 0, real=False)
            self.log("cleared the pending command (R[31]=0)")

    # -- higher level ------------------------------------------------------
    def current(self):
        """World pose (X Y Z W P R) and J6 turn number, read from the controller."""
        txt = re.sub(r"<[^>]*>", "", self.robot.get("/md/curpos.dg").text)
        world = txt.split("CURRENT WORLD")[1]
        pose = [float(re.search(k + r":\s*(-?[\d.]+)", world).group(1)) for k in "XYZWPR"]
        cfg = re.search(r"CFG:\s*[^,]*,\s*(-?\d+),\s*(-?\d+),\s*(-?\d+)", world)
        return pose, ([int(cfg.group(i)) for i in (1, 2, 3)] if cfg else [0, 0, 0])

    def goto_snap(self):
        """Joint move to the photo pose. Safe from anywhere: first a straight lift if the
        gripper is near the table, and refuse if J6 is on another turn (it would hit
        its limit, MOTN-017)."""
        if not self.dry_run:
            pose, turns = self.current()
            bad = [f"J{j} (turn {t})" for j, t in zip((4, 5, 6), turns) if t != 0]
            if bad:
                raise RuntimeError(", ".join(bad) + ": jog it (JOINT mode) back between -180 and "
                                   "+180 deg, then try again. Otherwise the move hits a limit (MOTN-017).")
            if pose[2] < self.cfg.get("safe_z", 200):
                self.send(LINEAR, pose[:2] + [float(self.cfg.get("safe_z", 200))] + pose[3:])
        self.send(JOINT, self.cfg["snap_pose"])

    def snap(self):
        self.send(SNAP)

    def pick(self, x, y):
        """Open, above the part, down, close, back up. Orientation and height from config."""
        z, up = self.cfg["pick_z"], self.cfg["pick_z"] + self.cfg["approach_mm"]
        w, p, r = self.cfg["pick_wpr"]
        above, down = [x, y, up, w, p, r], [x, y, z, w, p, r]
        self.check_pose(above)
        self.check_pose(down)   # check everything before the first command
        self.send(OPEN)
        self.send(JOINT, above)
        self.send(LINEAR, down)
        self.send(CLOSE)
        self.send(LINEAR, above)


def load(dry_run=True, log=print):
    cfg = yaml.safe_load(open(HERE / "config.yaml"))
    return Commander(cfg, dry_run=dry_run, log=log)


if __name__ == "__main__":
    c = load(dry_run=True)
    c.goto_snap()
    c.snap()
    c.pick(140.0, -560.0)
