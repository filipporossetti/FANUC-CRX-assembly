"""Live view of the external camera (press q or Esc to close, s to save a frame to data/extcam/).
Shows a centre cross and a sharpness number (higher = sharper) to help aim and focus."""
import sys, time
from pathlib import Path
import cv2

idx = int(sys.argv[1]) if len(sys.argv) > 1 else 0
out = Path(__file__).resolve().parents[1] / "data" / "extcam"
out.mkdir(parents=True, exist_ok=True)
def open_cam():
    c = cv2.VideoCapture(idx, cv2.CAP_AVFOUNDATION)
    c.set(cv2.CAP_PROP_FRAME_WIDTH, 1920)
    c.set(cv2.CAP_PROP_FRAME_HEIGHT, 1080)
    return c


cap = open_cam()
fails = 0
win = "External camera (q: close, s: save)"
cv2.namedWindow(win, cv2.WINDOW_NORMAL)
cv2.resizeWindow(win, 1280, 720)
t0, n, fps = time.time(), 0, 0.0
while True:
    ok, f = cap.read()
    if not ok:
        fails += 1
        if fails > 40:            # camera unplugged or stuck: macOS only sees a re-plugged camera
            cap.release()         # in a new process, so quit with code 3 and let the launcher restart us
            cv2.destroyAllWindows()
            sys.exit(3)
        cv2.waitKey(50)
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
    cv2.putText(v, f"{w}x{h}  {fps:.0f} fps  sharpness {sharp:.0f}", (20, 50), cv2.FONT_HERSHEY_SIMPLEX, 1.4, (0, 255, 0), 3)
    cv2.imshow(win, v)
    k = cv2.waitKey(1) & 0xFF
    if k in (ord("q"), 27):
        break
    if k == ord("s"):
        p = out / time.strftime("frame_%Y%m%d_%H%M%S.png")
        cv2.imwrite(str(p), f)
        print("saved", p, flush=True)
cap.release()
cv2.destroyAllWindows()
