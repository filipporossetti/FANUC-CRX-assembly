"""Grab one colour + depth frame from the Orbbec Gemini 305 and save them (data/orbbec/).

macOS: the SDK opens the camera over USB directly, which needs administrator rights:
    sudo -E .venv/bin/python tools/orbbec_grab.py
Prints the camera model, firmware, stream modes and the colour intrinsics.
"""
import json
import time
from pathlib import Path

import cv2
import numpy as np
import pyorbbecsdk as ob

OUT = Path(__file__).resolve().parents[1] / "data" / "orbbec"
OUT.mkdir(parents=True, exist_ok=True)


def main():
    ctx = ob.Context()
    dl = ctx.query_devices()
    if dl.get_count() == 0:
        raise SystemExit("No Orbbec camera found: is it plugged in?")
    dev = dl.get_device_by_index(0)
    inf = dev.get_device_info()
    print("camera:", inf.get_name(), "serial", inf.get_serial_number(), "firmware", inf.get_firmware_version())

    pipe = ob.Pipeline(dev)
    cfg = ob.Config()
    for st in (ob.OBSensorType.COLOR_SENSOR, ob.OBSensorType.DEPTH_SENSOR):
        prof = pipe.get_stream_profile_list(st)
        print(st, "modes:", [f"{p.get_width()}x{p.get_height()}@{p.get_fps()} {p.get_format()}"
                             for p in (prof.get_stream_profile_by_index(i) for i in range(min(prof.get_count(), 12)))])
        cfg.enable_stream(prof.get_default_video_stream_profile())
    try:
        cfg.set_align_mode(ob.OBAlignMode.SW_MODE)        # depth aligned to the colour image
    except Exception as e:
        print("(no depth-to-colour alignment:", e, ")")
    pipe.start(cfg)
    col = dep = None
    t0 = time.time()
    while time.time() - t0 < 8 and (col is None or dep is None):
        fs = pipe.wait_for_frames(1000)
        if fs is None:
            continue
        c, d = fs.get_color_frame(), fs.get_depth_frame()
        if c is not None:
            buf = np.asanyarray(c.get_data())
            fmt = c.get_format()
            if fmt == ob.OBFormat.MJPG:
                col = cv2.imdecode(buf, cv2.IMREAD_COLOR)
            elif fmt == ob.OBFormat.RGB:
                col = cv2.cvtColor(buf.reshape(c.get_height(), c.get_width(), 3), cv2.COLOR_RGB2BGR)
            elif fmt in (ob.OBFormat.YUYV, ob.OBFormat.YUY2):
                col = cv2.cvtColor(buf.reshape(c.get_height(), c.get_width(), 2), cv2.COLOR_YUV2BGR_YUY2)
            else:
                print("colour format", fmt)
        if d is not None:
            dep = np.frombuffer(d.get_data(), np.uint16).reshape(d.get_height(), d.get_width()) * d.get_depth_scale()
    try:
        cp = pipe.get_camera_param()
        ci = cp.rgb_intrinsic
        intr = {"fx": ci.fx, "fy": ci.fy, "cx": ci.cx, "cy": ci.cy, "w": ci.width, "h": ci.height}
        print("colour intrinsics:", intr)
        (OUT / "intrinsics.json").write_text(json.dumps(intr, indent=1))
    except Exception as e:
        print("(no intrinsics:", e, ")")
    pipe.stop()
    if col is not None:
        cv2.imwrite(str(OUT / "colour.png"), col)
        print("colour", col.shape, "->", OUT / "colour.png")
    if dep is not None:
        np.save(OUT / "depth_mm.npy", dep.astype(np.float32))
        v = dep[dep > 0]
        print("depth", dep.shape, "mm: min", round(float(v.min()), 1) if v.size else None,
              "median", round(float(np.median(v)), 1) if v.size else None, "valid", round(v.size / dep.size, 2))
        vis = cv2.applyColorMap(cv2.convertScaleAbs(dep, alpha=255 / max(1.0, float(np.percentile(v, 99)) if v.size else 1)), cv2.COLORMAP_TURBO)
        cv2.imwrite(str(OUT / "depth.png"), vis)


if __name__ == "__main__":
    main()
