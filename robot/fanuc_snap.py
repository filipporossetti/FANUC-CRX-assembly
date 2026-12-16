"""Read-only image grabber for the FANUC iRVision camera (R-30iB Mini Plus, CRX-10iA).

It never sends commands to the robot. It only makes HTTP GET requests to the
controller's web server: the iRVision "Runtime Display" page, and the image file
that page shows (served under /td/).

How it works (same requests the Runtime Display web page makes):
  1. GET /SOFTPART/SFVTRN?request=refresh&value=<H>x<W>&webpage=vrfrmn
     The answer holds the last RUN_FIND time stamp (last_ustick), the vision
     process name, how many parts were found and the image file name, e.g.
     loadImage('CV_IG1.BMP', 1024, 1272).
  2. GET /td/<file> returns that image as an 8-bit grey BMP.
The image only changes when the robot runs a vision process (RUN_FIND in a TP
program, or Find 1 on the tablet). A new last_ustick means a new picture.

Usage:
    python robot/fanuc_snap.py --status                # show the last snap info
    python robot/fanuc_snap.py --once out.png           # save the last image
    python robot/fanuc_snap.py --out data/frames/run1   # save every new snap
"""

import argparse
import io
import re
import sys
import time
from pathlib import Path

import requests
import yaml
from PIL import Image

HERE = Path(__file__).resolve().parent


def load_cfg(path):
    with open(path) as f:
        return yaml.safe_load(f)


class Robot:
    def __init__(self, cfg):
        self.base = f"http://{cfg['robot_ip']}"
        self.timeout = cfg.get("timeout_s", 5)
        self.image_path = cfg.get("image_path")
        # The controller scales the runtime image to the size asked for (full or half). Half
        # (636 x 512) downloads in ~1.6 s instead of ~4.6 s: the controller sends ~280 kB/s.
        self.img_hw = tuple(cfg.get("image_hw", (512, 640)))  # e.g. /td/<file>, confirmed with --discover
        self.s = requests.Session()
        # A Mac with two adapters on the robot subnet can pick the wrong one.
        # Bind to the adapter's local address when one is configured.
        local_ip = cfg.get("local_ip")
        if local_ip:
            from requests.adapters import HTTPAdapter

            class _Bound(HTTPAdapter):
                def init_poolmanager(self, *a, **kw):
                    kw["source_address"] = (local_ip, 0)
                    return super().init_poolmanager(*a, **kw)

            self.s.mount("http://", _Bound())

    def get(self, path):
        # GET only: this class deliberately has no method that writes to the robot.
        r = self.s.get(self.base + path, timeout=self.timeout)
        r.raise_for_status()
        return r

    def status(self, height=None, width=None):
        """Last snap info from the Runtime Display: ustick, process, found, image file and size."""
        height, width = height or self.img_hw[0], width or self.img_hw[1]
        txt = self.get(f"/SOFTPART/SFVTRN?request=refresh&value={height}x{width}&webpage=vrfrmn").text
        info = {}
        ticks = re.findall(r"last_ustick = (-?\d+);", txt)
        info["ustick"] = int(ticks[-1]) if ticks else None
        m = re.search(r"loadImage\('([^']*)',\s*(\d+),\s*(\d+)\)", txt)
        if m:
            info["file"], info["height"], info["width"] = m.group(1), int(m.group(2)), int(m.group(3))
        m = re.search(r"txtProcName'\)\.refresh\('([^']*)'", txt)
        info["process"] = m.group(1) if m else None
        m = re.search(r"\['Found','(\d+)'\]", txt)
        info["found"] = int(m.group(1)) if m else None
        m = re.search(r"txtTime'\)\.refresh\('([^']*)'", txt)
        info["time"] = m.group(1) if m else None
        return info

    def image(self, info):
        """Download the image named in a status() answer. Returns a PIL image (grey)."""
        if not info.get("file"):
            raise RuntimeError("No runtime image yet: run a vision process on the robot first.")
        r = self.s.get(f"{self.base}/td/{info['file']}?nocache=1&id={int(time.time() * 1000)}",
                       timeout=max(self.timeout, 30))
        r.raise_for_status()
        return Image.open(io.BytesIO(r.content)).convert("L")

    def wait_new_snap(self, last_ustick, poll=0.5, timeout=None):
        """Block until the robot runs a new vision process, return its status()."""
        t0 = time.time()
        while True:
            info = self.status()
            if info.get("ustick") and info["ustick"] != last_ustick:
                return info
            if timeout and time.time() - t0 > timeout:
                return None
            time.sleep(poll)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-c", "--config", default=str(HERE / "config.yaml"))
    ap.add_argument("--status", action="store_true", help="print the last snap info")
    ap.add_argument("--once", metavar="FILE", help="save the last image to FILE")
    ap.add_argument("--out", help="folder where every new snap is saved")
    ap.add_argument("--max", type=int, default=0, help="stop after N new frames (0 = until Ctrl-C)")
    args = ap.parse_args()

    robot = Robot(load_cfg(args.config))

    if args.status:
        print(robot.status())
        return
    if args.once:
        info = robot.status()
        robot.image(info).save(args.once)
        print(f"saved {args.once}  {info}")
        return
    if not args.out:
        sys.exit("use --status, --once FILE or --out DIR")

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    n = len(list(out.glob("*.png")))
    last = robot.status().get("ustick")
    print(f"Waiting for new snaps, saving to {out} (Ctrl-C to stop)")
    try:
        while True:
            info = robot.wait_new_snap(last)
            last = info["ustick"]
            n += 1
            robot.image(info).save(out / f"{n:05d}.png")
            print(f"  saved {n:05d}.png  ({info.get('process')}, found={info.get('found')})")
            if args.max and n >= args.max:
                break
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
