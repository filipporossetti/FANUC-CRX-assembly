"""Send a pick target to the robot by writing numeric registers.

THIS WRITES TO THE ROBOT. Nothing here moves the robot by itself: the TP
program PHYS_YOLO waits for R[31]=1, then reads R[32] (X) and R[33] (Y).

Registers (checked free on 2026-12-11: R[27]..R[40] empty and unused):
    R[31]  target ready flag   PC sets 1, robot clears to 0
    R[32]  target X (mm, User Frame 0)
    R[33]  target Y (mm, User Frame 0)

Write method: the controller's built-in KAREL web helper ComSet, the same
service the web pendant uses:
    GET /KAREL/ComSet?sValue=<v>&sIndx=<n>&sRealFlag=<1 real|-1 int>&sFc=2
Not verified on this controller yet. Verify once with `--test`, which writes
R[40] and reads it back from /md/numreg.va.
"""

import argparse
import re
import sys
import time
from pathlib import Path

import yaml

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
from fanuc_snap import Robot  # noqa: E402

R_READY, R_X, R_Y = 31, 32, 33
SAFE_REGS = {31, 32, 33, 40}  # only these may be written


def read_reg(robot, n):
    txt = re.sub(r"<[^>]*>", "", robot.get("/md/numreg.va").text)
    m = re.search(rf"\[{n}\]\s*=\s*(-?[\d.]+)", txt)
    return float(m.group(1)) if m else None


def write_reg(robot, n, value, real=True):
    if n not in SAFE_REGS:
        raise ValueError(f"R[{n}] is not in the allowed list {sorted(SAFE_REGS)}")
    robot.get(f"/KAREL/ComSet?sValue={value}&sIndx={n}&sRealFlag={1 if real else -1}&sFc=2")


def send_target(robot, x, y, limits):
    """Write X, Y, then the ready flag last, so the robot never reads half a target."""
    (xmin, xmax), (ymin, ymax) = limits
    if not (xmin <= x <= xmax and ymin <= y <= ymax):
        raise ValueError(f"target X={x:.1f} Y={y:.1f} is outside the plate limits {limits}")
    write_reg(robot, R_X, round(x, 2))
    write_reg(robot, R_Y, round(y, 2))
    write_reg(robot, R_READY, 1, real=False)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--test", action="store_true", help="write R[40]=12.34 and read it back")
    args = ap.parse_args()
    robot = Robot(yaml.safe_load(open(HERE / "config.yaml")))
    if args.test:
        before = read_reg(robot, 40)
        write_reg(robot, 40, 12.34)
        time.sleep(0.5)
        after = read_reg(robot, 40)
        print(f"R[40] before={before} after={after} -> {'OK' if after == 12.34 else 'NOT WRITTEN'}")


if __name__ == "__main__":
    main()
