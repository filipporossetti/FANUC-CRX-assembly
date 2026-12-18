# 5. Troubleshooting and handover notes

[← 4. Calibration](04_calibration.md) · [Back to the README](../README.md)

## 5.1 Something does not work

### The camera

| Symptom | Cause | Fix |
|---|---|---|
| GUI log: *Orbbec helper not answering* | the camera helper is not running | `curl -s http://127.0.0.1:8805/info`. Mac: `sudo launchctl bootstrap system /Library/LaunchDaemons/eu.made.orbbec.plist`, or reinstall with `sudo sh tools/install_camera_service.sh`; log in `/tmp/orbbec_server.log` |
| `/info` answers but `"err"` is not null / `fps` 0 | camera unplugged, or another program has it | close OrbbecViewer and `tools/orbbec_view.py`; replug the USB cable; the helper retries every 2 s by itself |
| *No Orbbec camera found* | not plugged in, bad cable, USB 2 port | another cable / USB 3 port; check the camera appears in OrbbecViewer |
| macOS: *Permission denied* / no device without sudo | macOS needs root for USB cameras with this SDK | start camera programs with `sudo -E .venv/bin/python ...` (the service already runs as root) |
| Linux: works only with sudo | udev rules missing | [Install, step 4](02_install.md#4-orbbec-camera-driver) |
| OrbbecViewer: *device busy* | the helper owns the camera | stop the helper first ([Install, step 8](02_install.md#8-start-the-camera-helper)) |
| Picture fine, but chip *Camera moving: go home to see the parts* | the gripper is not vertical, or no `handeye.json` yet | **Go home**; calibrate ([Calibration](04_calibration.md)) |
| A `Log/OrbbecSDK.log.txt` file appears in the project folder | the Orbbec SDK writes its own log where it is started | harmless, ignored by git |

### The robot link

| Symptom | Cause | Fix |
|---|---|---|
| Chip **Not reachable** | cable, IP address, `local_ip` | `ping 10.250.3.25`; adapter set to `10.250.3.20/24`; `local_ip` in `robot/config.yaml` = this computer's address or empty |
| *The robot is still busy with the last command, or PC_SERVER is not running* | `R[31]` is not 0 | start PC_SERVER; if it is running and idle, press **Reset** (clears `R[31]`) |
| Commands time out | PC_SERVER paused or stopped with an alarm | read the alarm in *Where it is*; tablet: RESET, ABORT, run PC_SERVER from the start, GUI **Reset** |
| **Stop** says *the robot did not confirm the stop* | the controller refused HOLD/ABORT over HTTP | use the E-stop; on a new controller allow HOLD/PAUSE/ABORT over HTTP ([Install, step 9](02_install.md#9-the-robot-program-pc_server)) |
| *X=... is outside the work box* | the target is outside `work_x` / `work_y` / `work_z` | the part is outside the work area, or the calibration is wrong; do **not** widen the box to make it go |
| MOTN-017 / MOTN-018 | joint limit / unreachable | RESET, turn J6 back by hand, take a new photo |

### Detection and the task

| Symptom | Cause | Fix |
|---|---|---|
| Scene **unclear** | a part is missing, touching another, out of view, or an unknown object confuses it | move the parts apart, remove other objects, take a new photo |
| A part is found in the wrong place by a few mm | calibration, or wrong part height in `orbcam.heights` | redo the camera calibration; check heights with calipers |
| The task refuses: *Measure first ...* | a `task:` value is `null` | measure it ([Calibration 4.2](04_calibration.md#42-measured-values-in-robotconfigyaml)) |
| *PC_SERVER needs command 6* | `joint_cmd` is false | add command 6 ([`robot/PC_SERVER_cmd6.md`](../robot/PC_SERVER_cmd6.md)) and set `joint_cmd: true` |
| *after the step the camera sees 'X', expected 'Y'. Stopped.* | the photo check after a step failed | look at the table; fix by hand; take a new photo and start again |
| YOLO finds nothing, parts still found | the model does not know this camera; the depth-only fallback took over | works, but re-train on Orbbec pictures for better class and angle (5.3) |
| GUI does not start: `FileNotFoundError ... calib_wide.json` | `data/` was not copied | [Install, step 6](02_install.md#6-copy-the-data-folder) |
| GUI does not start: `Address already in use` | another GUI is already running on 8800 | use that one, or `--port 8801` |

### Collision

The cobot stops by itself on contact (SYST-320). Then follow the red card in the GUI: tablet **RESET** →
**ABORT** PC_SERVER (do not resume) → lift the robot by hand → start PC_SERVER from the beginning → GUI **Reset**.
If the camera was hit, check the calibration before going on.

---

## 5.2 File map

| File | What it does |
|---|---|
| `gui/app.py` | GUI web server: status, actions, detection, camera calibration, task runner, run history, labelling API |
| `gui/index.html` | the page (English + Italian texts at the top of its script) |
| `gui/orbcam.py` | Orbbec client, hand-eye maths (`HandEye`), table plane (`table_plane`), depth part finder (`find_parts`) |
| `gui/static/robot3d.js` + `crx10ia/*.stl` | 3D robot in *Where it is* |
| `gui/label.html`, `policy/labels.py` | labelling page `http://localhost:8800/label` for YOLO training |
| `gui/runs.html` | run history page `http://localhost:8800/runs` |
| `robot/config.yaml` | **every setting and measured value** |
| `robot/fanuc_cmd.py` | commands: moves, gripper, home, stop, pick/place, screw; work-box check |
| `robot/fanuc_snap.py` | read-only HTTP to the controller (position, iRVision images) |
| `robot/fanuc_send.py` | writes numeric registers (`/KAREL/ComSet`) |
| `robot/PC_SERVER.md`, `PC_SERVER_cmd6.md` | the TP program on the controller |
| `robot/backup/httpkcl_original.va` | controller's original list of HTTP-refused commands |
| `policy/detect.py` | YOLO wrapper (`parts()`) and the old blob detector |
| `policy/orient.py` | part rotation from its straight edges |
| `policy/scene.py` | which of the 3 scenes the detections make |
| `policy/task.py` | the assembly steps and their geometry |
| `policy/train_parts.py` | trains YOLO (`yolo11s.pt` start weights) |
| `tools/orbbec_server.py` | camera helper (port 8805) |
| `tools/install_camera_service.sh` | macOS: helper as a system service |
| `tools/orbbec_grab.py`, `orbbec_view.py`, `orbbec_viewer.sh` | camera test, live viewer, OrbbecViewer shortcut |
| `tools/extcam_*`, `wrist_calibrate.py`, `look_calibrate.py` | old USB cameras (history) |
| `policy/run_detection.py`, `claude_vlm.py`, `llm_shim/`, `third_party/Atlas` | first version: offline tracking with Atlas (history) |
| `yolo11n.pt`, `yolo11s.pt` | YOLO start weights for training |

Data written while working (all under `data/`, not in git):

| Path | What |
|---|---|
| `data/camera/handeye.json` | camera calibration (`calib_frames.json` next to it: the measured frames) |
| `data/orbbec/` | single frames saved by `tools/orbbec_grab.py` / `orbbec_view.py` (owned by root on the Mac, because those run with sudo) |
| `data/orbsnaps/` | photos from **Take a photo** (colour, depth `.npy`, robot pose `.json`) |
| `data/looks/` | close-up frames taken while re-centring over a part |
| `data/runs/<date_time>/` | task runs (`run.json`, `start.jpg`) and YOLO training runs |
| `data/nudges.csv` | every operator nudge |
| `data/corrections.json` | saved corrections (old camera) |

---

## 5.3 Re-training the part detector (YOLO)

The model used now, `data/models/wrist.pt`, was trained on pictures of the **previous** USB wrist camera. On the
Orbbec it still finds parts, and where it does not, the depth-only finder takes over. For best results train on
Orbbec pictures:

1. Collect pictures: **Take a photo** many times with the parts in different places and rotations (saved in
   `data/orbsnaps/`), including all three scenes (apart, base + ring, assembled) and some distractors.
2. Label: the labelling page reads the folder chosen by `MADE_LABELS` in `policy/labels.py` (`wrist` =
   `data/wristcam/`). To label Orbbec pictures, copy them into that folder (or add a set there), start the GUI and
   open `http://localhost:8800/label`. Draw a box per part with its class; *Export* writes a YOLO dataset to
   `data/yolo_wrist/`.
3. Train (Mac, Apple GPU): `.venv/bin/python policy/train_parts.py wrist` → `data/models/wrist.pt`
   (120 epochs, 1280 px). On Linux/Windows change `device="mps"` in `policy/train_parts.py` to `0` (NVIDIA GPU) or `"cpu"`.
4. Start the GUI with the new model: `--model data/models/wrist.pt`.

---

## 5.4 Open points for the next person

- **Finish the Orbbec hand-eye calibration** (in progress on 2026-12-18) and check it with a few picks; then look at
  `data/nudges.csv` after some runs for a constant offset.
- **Re-train YOLO on Orbbec pictures** (5.3).
- `requirements.txt` lists only the basic packages; the install also needs `ultralytics scipy pyorbbecsdk2`
  ([Install, step 3](02_install.md#3-python-environment-and-packages)).
- The GUI still loads the old iRVision calibration (`data/calib_wide/calib_wide.json`) at start, and **clicking a
  point on the picture** converts it with that old calibration: with the Orbbec, choose detected parts, not clicked
  points.
- The **Last photo** button and PC_SERVER command 5 (snap) belong to the iRVision camera, which was removed.
- `policy/train_parts.py` is written for the Mac GPU (`device="mps"`).
- Settings from the older cameras (`snap_pose`, `parallax`, `look`, `extcam.view_joints`, ...) are still in
  `robot/config.yaml` for history; with `extcam.mode: orbbec` they are not used.

## 5.5 History of the project (why some old files exist)

1. **First version**: the FANUC iRVision camera took pictures at a fixed *snap* pose; `robot/fanuc_snap.py`
   downloaded them and **Atlas** ([github.com/ch3ryllam/Atlas](https://github.com/ch3ryllam/Atlas), a GPU-only offline
   object tracker, as the `third_party/Atlas` submodule) was run on them by `policy/run_detection.py`. Atlas' language
   model step was redirected from OpenAI to the local Claude Code CLI (`policy/claude_vlm.py`, `policy/llm_shim/`).
2. **PC_SERVER and the GUI**: the computer started commanding the robot through registers; YOLO replaced Atlas.
3. **USB cameras**: a fixed camera above the table, then a USB camera on the wrist, calibrated on the table's holes.
4. **Now (2026-12-18)**: the **Orbbec Gemini 305** 3D camera on the wrist; positions come from depth and the table
   plane, so part height and camera tilt no longer cause errors.

[← 4. Calibration](04_calibration.md) · [Back to the README](../README.md)
