"""Camera helper for the Orbbec Gemini 305 on the wrist: owns the camera, serves the latest frames to the GUI.

macOS needs administrator rights for the camera, so start it once with:
    sudo -E .venv/bin/python tools/orbbec_server.py
It listens on this Mac only (127.0.0.1:8805):
    /colour.jpg   latest colour frame (JPEG)
    /depth.png    latest depth, aligned to the colour pixels, 16-bit PNG in millimetres (0 = no reading)
    /info         colour intrinsics (fx, fy, cx, cy, w, h), frame age, fps
Close OrbbecViewer first: only one program can use the camera.
"""
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import cv2
import numpy as np
import pyorbbecsdk as ob

PORT = 8805
state = {"col": None, "dep": None, "t": 0.0, "n": 0, "intr": None, "fps": 0.0, "err": None}
lk = threading.Lock()


def to_bgr(c):
    buf = np.asanyarray(c.get_data())
    fmt, w, h = c.get_format(), c.get_width(), c.get_height()
    if fmt == ob.OBFormat.MJPG:
        return cv2.imdecode(buf, cv2.IMREAD_COLOR)
    if fmt == ob.OBFormat.RGB:
        return cv2.cvtColor(buf.reshape(h, w, 3), cv2.COLOR_RGB2BGR)
    if fmt == ob.OBFormat.BGR:
        return buf.reshape(h, w, 3).copy()
    if fmt in (ob.OBFormat.YUYV, ob.OBFormat.YUY2):
        return cv2.cvtColor(buf.reshape(h, w, 2), cv2.COLOR_YUV2BGR_YUY2)
    return None


def best_colour(pipe):
    """Highest colour resolution at >= 10 fps in a format we can decode."""
    pl = pipe.get_stream_profile_list(ob.OBSensorType.COLOR_SENSOR)
    ok = (ob.OBFormat.MJPG, ob.OBFormat.RGB, ob.OBFormat.BGR, ob.OBFormat.YUYV, ob.OBFormat.YUY2)
    best = None
    for i in range(pl.get_count()):
        p = pl.get_stream_profile_by_index(i).as_video_stream_profile()
        if p.get_format() not in ok or p.get_fps() < 10:
            continue
        key = (p.get_width() * p.get_height(), p.get_fps() <= 15, p.get_format() == ob.OBFormat.MJPG)
        if best is None or key > best[0]:
            best = (key, p)
    return best[1] if best else pl.get_default_video_stream_profile()


def camera_loop():
    while True:
        pipe = None
        try:
            pipe = ob.Pipeline()
            cfg = ob.Config()
            cp = best_colour(pipe)
            cfg.enable_stream(cp)
            cfg.enable_stream(pipe.get_stream_profile_list(ob.OBSensorType.DEPTH_SENSOR).get_default_video_stream_profile())
            cfg.set_align_mode(ob.OBAlignMode.SW_MODE)          # depth pixel = colour pixel
            try:
                pipe.enable_frame_sync()                          # colour and depth from the same moment
            except Exception:
                pass
            pipe.start(cfg)
            ci = pipe.get_camera_param().rgb_intrinsic
            intr = {"fx": ci.fx, "fy": ci.fy, "cx": ci.cx, "cy": ci.cy, "w": ci.width, "h": ci.height}
            print(f"camera on: colour {cp.get_width()}x{cp.get_height()} @{cp.get_fps()} {cp.get_format()}, intrinsics {intr}", flush=True)
            last, frames = time.time(), 0
            while True:
                fs = pipe.wait_for_frames(1000)
                if fs is None:
                    continue
                c, d = fs.get_color_frame(), fs.get_depth_frame()
                if c is None or d is None:
                    continue
                col = to_bgr(c)
                if col is None:
                    continue
                dep = np.frombuffer(d.get_data(), np.uint16).reshape(d.get_height(), d.get_width())
                dep = (dep.astype(np.float32) * d.get_depth_scale()).clip(0, 65535).astype(np.uint16)
                if dep.shape[:2] != col.shape[:2]:
                    dep = cv2.resize(dep, (col.shape[1], col.shape[0]), interpolation=cv2.INTER_NEAREST)
                frames += 1
                now = time.time()
                with lk:
                    state.update(col=col, dep=dep, t=now, intr=intr, err=None)
                    state["n"] += 1
                    if now - last > 2:
                        state["fps"] = frames / (now - last)
                        last, frames = now, 0
        except Exception as e:
            state["err"] = str(e)
            print("camera error:", e, "- retrying in 2 s", flush=True)
            try:
                if pipe is not None:
                    pipe.stop()
            except Exception:
                pass
            time.sleep(2)


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _send(self, code, body, ctype):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        with lk:
            col, dep, t, intr = state["col"], state["dep"], state["t"], state["intr"]
            info = {"intr": intr, "age": time.time() - t if t else None, "fps": round(state["fps"], 1),
                    "n": state["n"], "err": state["err"]}
        p = self.path.split("?")[0]
        if p == "/info":
            return self._send(200, json.dumps(info).encode(), "application/json")
        if col is None:
            return self._send(503, b"no frame yet", "text/plain")
        if p == "/colour.jpg":
            return self._send(200, cv2.imencode(".jpg", col, [cv2.IMWRITE_JPEG_QUALITY, 92])[1].tobytes(), "image/jpeg")
        if p == "/pair.npz":        # colour (JPEG bytes) + depth of the same moment, in one answer
            import io
            buf = io.BytesIO()
            np.savez(buf, jpg=np.frombuffer(cv2.imencode(".jpg", col, [cv2.IMWRITE_JPEG_QUALITY, 92])[1].tobytes(), np.uint8),
                     dep=dep, t=np.array([t]))
            return self._send(200, buf.getvalue(), "application/octet-stream")
        if p == "/depth.png":
            return self._send(200, cv2.imencode(".png", dep)[1].tobytes(), "image/png")
        self._send(404, b"not found", "text/plain")


if __name__ == "__main__":
    threading.Thread(target=camera_loop, daemon=True).start()
    print(f"Orbbec helper on http://127.0.0.1:{PORT}  (Ctrl+C to stop)", flush=True)
    ThreadingHTTPServer(("127.0.0.1", PORT), H).serve_forever()
