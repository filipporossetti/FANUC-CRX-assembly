"""External camera live in the browser: http://localhost:8801  (frame with centre cross and sharpness).
/save stores a full-resolution frame in data/extcam/. One process owns the camera; the GUI can read
the latest frame from /frame.jpg."""
import sys, time, threading
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
import cv2

IDX = int(sys.argv[1]) if len(sys.argv) > 1 else 0
OUT = Path(__file__).resolve().parents[1] / "data" / "extcam"
OUT.mkdir(parents=True, exist_ok=True)
lock = threading.Lock()
latest = {"raw": None, "jpg": None, "info": ""}


def open_cam():
    cap = cv2.VideoCapture(IDX, cv2.CAP_AVFOUNDATION)
    cap.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    return cap


def grab():
    cap = open_cam()
    t0, n, fps, fails = time.time(), 0, 0.0, 0
    while True:
        ok, f = cap.read()
        if not ok:
            fails += 1
            if fails > 40:              # unplugged: keep trying to reopen it
                with lock:
                    latest.update(jpg=None, info="camera not connected")
                cap.release()
                time.sleep(1)
                cap = open_cam()
                fails = 0
            time.sleep(0.05)
            continue
        fails = 0
        n += 1
        if time.time() - t0 > 1:
            fps, n, t0 = n / (time.time() - t0), 0, time.time()
        g = cv2.cvtColor(f, cv2.COLOR_BGR2GRAY)
        h, w = g.shape
        sharp = cv2.Laplacian(g[h // 4:3 * h // 4, w // 4:3 * w // 4], cv2.CV_64F).var()
        v = f.copy()
        cv2.line(v, (w // 2 - 40, h // 2), (w // 2 + 40, h // 2), (0, 0, 255), 2)
        cv2.line(v, (w // 2, h // 2 - 40), (w // 2, h // 2 + 40), (0, 0, 255), 2)
        info = f"{w}x{h}  {fps:.0f} fps  sharpness {sharp:.0f}"
        cv2.putText(v, info, (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.4, (0, 255, 0), 3)
        v = cv2.resize(v, (1280, 720))
        jpg = cv2.imencode(".jpg", v, [cv2.IMWRITE_JPEG_QUALITY, 80])[1].tobytes()
        with lock:
            latest.update(raw=f, jpg=jpg, info=info)


PAGE = b"""<!doctype html><html><head><title>External camera</title>
<style>body{margin:0;background:#111;color:#ddd;font:16px sans-serif}img{width:100%;display:block}
button{font-size:18px;padding:10px 18px;margin:10px}</style></head><body>
<button onclick="fetch('/save').then(r=>r.text()).then(t=>document.getElementById('m').textContent=t)">Save frame</button>
<span id=m></span><img src="/stream"></body></html>"""


class H(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def do_GET(self):
        if self.path == "/":
            self.send_response(200); self.send_header("Content-Type", "text/html"); self.end_headers()
            self.wfile.write(PAGE)
        elif self.path == "/stream":
            self.send_response(200)
            self.send_header("Content-Type", "multipart/x-mixed-replace; boundary=f")
            self.end_headers()
            try:
                while True:
                    with lock:
                        j = latest["jpg"]
                    if j:
                        self.wfile.write(b"--f\r\nContent-Type: image/jpeg\r\nContent-Length: %d\r\n\r\n" % len(j) + j + b"\r\n")
                    time.sleep(1 / 20)
            except (BrokenPipeError, ConnectionResetError):
                pass
        elif self.path == "/frame.jpg":
            with lock:
                f = latest["raw"]
            if f is None:
                self.send_response(503); self.end_headers(); return
            j = cv2.imencode(".jpg", f, [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes()
            self.send_response(200); self.send_header("Content-Type", "image/jpeg"); self.end_headers()
            self.wfile.write(j)
        elif self.path == "/save":
            with lock:
                f = latest["raw"]
            p = OUT / time.strftime("frame_%Y%m%d_%H%M%S.png")
            if f is not None:
                cv2.imwrite(str(p), f)
            self.send_response(200); self.end_headers()
            self.wfile.write(f"saved {p.name}".encode())
        else:
            self.send_response(404); self.end_headers()


threading.Thread(target=grab, daemon=True).start()
print("External camera on http://localhost:8801", flush=True)
ThreadingHTTPServer(("127.0.0.1", 8801), H).serve_forever()
