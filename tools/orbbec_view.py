"""Live view of the Orbbec Gemini 305: colour on the left, depth on the right.

macOS needs administrator rights for the camera:
    sudo -E .venv/bin/python tools/orbbec_view.py
Keys: q / Esc close · s save a frame (data/orbbec/) · move the mouse over the image to read the distance in mm.
"""
import time
from pathlib import Path

import cv2
import numpy as np
import pyorbbecsdk as ob

OUT = Path(__file__).resolve().parents[1] / "data" / "orbbec"
OUT.mkdir(parents=True, exist_ok=True)
mouse = [None]


def to_bgr(c):
    buf = np.asanyarray(c.get_data())
    fmt = c.get_format()
    if fmt == ob.OBFormat.MJPG:
        return cv2.imdecode(buf, cv2.IMREAD_COLOR)
    if fmt == ob.OBFormat.RGB:
        return cv2.cvtColor(buf.reshape(c.get_height(), c.get_width(), 3), cv2.COLOR_RGB2BGR)
    if fmt in (ob.OBFormat.YUYV, ob.OBFormat.YUY2):
        return cv2.cvtColor(buf.reshape(c.get_height(), c.get_width(), 2), cv2.COLOR_YUV2BGR_YUY2)
    if fmt == ob.OBFormat.BGR:
        return buf.reshape(c.get_height(), c.get_width(), 3).copy()
    return None


def main():
    pipe = ob.Pipeline()
    cfg = ob.Config()
    for st in (ob.OBSensorType.COLOR_SENSOR, ob.OBSensorType.DEPTH_SENSOR):
        cfg.enable_stream(pipe.get_stream_profile_list(st).get_default_video_stream_profile())
    try:
        cfg.set_align_mode(ob.OBAlignMode.SW_MODE)       # depth pixel = colour pixel
    except Exception:
        pass
    pipe.start(cfg)
    win = "Orbbec Gemini 305 - colour | depth   (q close, s save)"
    cv2.namedWindow(win, cv2.WINDOW_NORMAL)
    cv2.setMouseCallback(win, lambda ev, x, y, fl, p: mouse.__setitem__(0, (x, y)))
    col = dep = None
    while True:
        fs = pipe.wait_for_frames(200)
        if fs is not None:
            c, d = fs.get_color_frame(), fs.get_depth_frame()
            if c is not None:
                b = to_bgr(c)
                col = b if b is not None else col
            if d is not None:
                dep = np.frombuffer(d.get_data(), np.uint16).reshape(d.get_height(), d.get_width()) * d.get_depth_scale()
        if col is None or dep is None:
            if cv2.waitKey(10) & 0xFF in (ord("q"), 27):
                break
            continue
        h, w = col.shape[:2]
        dv = cv2.resize(dep.astype(np.float32), (w, h), interpolation=cv2.INTER_NEAREST)
        valid = dv[dv > 0]
        top = float(np.percentile(valid, 98)) if valid.size else 1000.0
        vis = cv2.applyColorMap(cv2.convertScaleAbs(dv, alpha=255.0 / max(top, 1.0)), cv2.COLORMAP_TURBO)
        vis[dv == 0] = 0
        both = np.hstack([col, vis])
        m = mouse[0]
        if m is not None:
            x, y = m[0] % w, m[1]
            if 0 <= y < h:
                z = dv[y, x]
                for img_x in (x, x + w):
                    cv2.drawMarker(both, (img_x, y), (255, 255, 255), cv2.MARKER_CROSS, 22, 2)
                cv2.putText(both, f"{z:.0f} mm" if z > 0 else "no depth", (x + 14, max(24, y - 12)),
                            cv2.FONT_HERSHEY_SIMPLEX, 0.8, (255, 255, 255), 2)
        cv2.putText(both, f"centre: {dv[h // 2, w // 2]:.0f} mm", (12, h - 14), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (0, 255, 255), 2)
        cv2.imshow(win, both)
        k = cv2.waitKey(1) & 0xFF
        if k in (ord("q"), 27):
            break
        if k == ord("s"):
            stem = time.strftime("%Y%m%d_%H%M%S")
            cv2.imwrite(str(OUT / f"{stem}_colour.png"), col)
            np.save(OUT / f"{stem}_depth_mm.npy", dv.astype(np.float32))
            print("saved", stem, flush=True)
    pipe.stop()
    cv2.destroyAllWindows()


if __name__ == "__main__":
    main()
