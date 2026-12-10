"""Read-only image grabber for the FANUC iRVision camera (R-30iB Mini Plus, CRX-10iA).

It never sends commands to the robot. It only makes HTTP GET requests to the
controller's web server: the iRVision "Runtime Display" page, and the image file
that page shows (served under /td/).

The robot has to take the picture itself, either with SNAP / SNAP+FIND on the
tablet or inside a TP program. This script downloads the latest image it finds
and saves it with a numbered name (00001.jpg, 00002.jpg, ...), which is the
frame layout Atlas expects.

Usage:
    python robot/fanuc_snap.py --discover              # list candidate image URLs
    python robot/fanuc_snap.py --out data/frames/run1   # save new images as they appear
"""

import argparse
import hashlib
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
        self.image_path = cfg.get("image_path")  # e.g. /td/<file>, confirmed with --discover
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

    def discover(self):
        """Read the Runtime Display pages and list anything that looks like an image path."""
        pages = ["/frh/vision/vrfrmn.stm", "/frh/vision/vrstat.stm",
                 "/frh/vision/vrtabl.stm", "/frh/vision/vrimgp.htm"]
        found = set()
        for p in pages:
            try:
                txt = self.get(p).text
            except requests.RequestException as e:
                print(f"  {p}: {e}")
                continue
            for m in re.findall(r"[\w/\.\-]+\.(?:png|bmp|jpg|jpeg)", txt, re.I):
                found.add(m)
        return sorted(found)

    def latest_image(self):
        if not self.image_path:
            raise SystemExit("image_path is not set in robot/config.yaml. Run with --discover first.")
        r = self.get(self.image_path + f"?nocache=1&id={int(time.time() * 1000)}")
        return r.content


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("-c", "--config", default=str(HERE / "config.yaml"))
    ap.add_argument("--discover", action="store_true")
    ap.add_argument("--out", help="folder where frames are saved")
    ap.add_argument("--interval", type=float, default=1.0, help="seconds between checks")
    ap.add_argument("--max", type=int, default=0, help="stop after N new frames (0 = run until Ctrl-C)")
    args = ap.parse_args()

    robot = Robot(load_cfg(args.config))

    if args.discover:
        cands = robot.discover()
        print("Candidate image paths:" if cands else "No image path found. Take a SNAP on the tablet first, then retry.")
        for c in cands:
            print("  ", c)
        return

    if not args.out:
        sys.exit("--out is required (or use --discover)")
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    n = len(list(out.glob("*.jpg")))
    last = None
    print(f"Saving new camera images to {out} (Ctrl-C to stop)")
    try:
        while True:
            data = robot.latest_image()
            h = hashlib.sha1(data).hexdigest()
            if h != last:  # only keep images that changed (a new SNAP)
                last = h
                n += 1
                Image.open(io.BytesIO(data)).convert("RGB").save(out / f"{n:05d}.jpg", quality=95)
                print(f"  saved {n:05d}.jpg")
                if args.max and n >= args.max:
                    break
            time.sleep(args.interval)
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
