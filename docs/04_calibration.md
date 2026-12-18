# 4. Calibration

[← 3. Using the GUI](03_using_the_gui.md) · Next: [5. Troubleshooting and handover →](05_troubleshooting.md)

The robot can only pick what the camera sees if the computer knows, in millimetres, where every pixel is on the
table. Three kinds of numbers make that possible:

| What | Where it comes from | Stored in | Redo when |
|---|---|---|---|
| **Camera optics** (focal length, image centre) | the camera itself, at start | read live from the helper (`/info`) | never |
| **Camera on the wrist** (hand-eye) | GUI button **Camera calibration** | `data/camera/handeye.json` | the camera was moved, remounted or bumped; new gripper or tool frame |
| **Measured heights and poses** | measured by hand with the robot and calipers | `robot/config.yaml` | the table, the parts or the gripper change |

> **Status on 2026-12-18.** The Orbbec Gemini 305 was mounted on the wrist that day (tilted mount, full camera pose
> calibrated) and its hand-eye calibration was being done. Until `data/camera/handeye.json` exists the GUI logs
> *"Orbbec camera not calibrated yet"* and does not compute part positions.

---

## 4.1 Camera calibration (hand-eye), step by step

**What it finds:** the exact position and angle of the camera relative to the gripper's tool point, as a 4×4
transform. With it, a pixel plus the depth plus the robot pose gives robot X/Y/Z.

**How:** the parts stay still on the table and the robot moves around its pose in small steps. Each part is
followed from frame to frame. Because the parts do not move, there is only one camera position on the wrist that
explains where they appear in every frame, and where the table plane appears. That position is fitted by least
squares.

### Before you press the button

- [ ] **Live** mode, PC_SERVER **running**, tablet override low (10–30 %), nothing else near the robot.
- [ ] One or more **parts on the table, apart**, fully in the picture and **not at the picture's edge**.
      Two or three parts in different places give a better result than one.
- [ ] The parts **must not move** during the calibration (they are not touched, but do not bump the table).
- [ ] Robot at **home** (press **Go home**): gripper **vertical** (W = 180°, P = 0°) and at least **20 cm above
      the table**. The GUI refuses otherwise.

### Run it

1. Press **Camera calibration** and confirm: *"the robot will shift about 3 cm and turn about 45° around the part
   under the gripper. Keep clear of the robot."*
2. The robot makes about **50 small moves** around home: ±30 mm in X and Y, up to 40 mm up, ±45° around the vertical
   axis, and two diagonal combinations, coming back to the start after each. Moves are at most 10 mm or 15° at a
   time so the parts can be followed. It takes a few minutes.
3. Watch the **Log**: `calibration: following 3 part(s) in the picture`, then `calibration 6/<total>: 3 part(s) seen`, ...
4. At the end the robot returns to the start pose and the log shows the result, in this form:

   ```
   camera calibrated on <N> views: error mean <a> mm, max <b> mm; camera tilted <t> deg,
   at [<x>, <y>, <z>] mm from the tool point. Parts at X=<..> Y=<..>; X=<..> Y=<..>
   ```

5. The result is saved in `data/camera/handeye.json` (path set by `orbcam.handeye` in `robot/config.yaml`) and used
   immediately, no restart needed. The frames measured so far are also kept in `data/camera/calib_frames.json`,
   so if the robot stops halfway (an alarm, a lost connection) the GUI still fits on what it measured.

```mermaid
flowchart LR
    A["home, parts still,<br/>gripper vertical"] --> B["move a little<br/>(≤ 10 mm / 15°)"]
    B --> C["frame: colour + depth<br/>+ robot pose"]
    C --> D["table plane + top of each part<br/>(followed from the last frame)"]
    D --> E{"all moves done?"}
    E -- no --> B
    E -- yes --> F["fit camera → tool<br/>(least squares)"]
    F --> G["handeye.json<br/>mean error in the log"]
```

### Is it good?

| Mean error in the log | Meaning |
|---|---|
| below **1 mm** | good |
| 1 – 2 mm | usable; try again with more parts spread over the picture |
| above **2 mm** | the log prints *WARNING: the calibration looks poor*. A part moved, the light changed, or a part was at the edge. Redo |

**Check it on the robot:** go home, **Take a photo**, choose a ring, then (Live, low speed, step by step) run the
task's first step **hover_ring**: the jaws should stop centred over the ring. Repeated nudges in the **same
direction** run after run mean a calibration error: every nudge is logged in `data/nudges.csv` to check this.

### If it fails

| Message | Fix |
|---|---|
| *Switch off Dry run first: the calibration moves the robot* | switch to Live |
| *No Orbbec camera: is the camera service running?* | start the helper ([Install, step 8](02_install.md#8-start-the-camera-helper)) |
| *Put the gripper vertical (W 180, P 0) first, e.g. Go home* | press Go home |
| *Too low: start from home (gripper at least 20 cm above the table)* | press Go home |
| *No part seen on the table* | put parts in view, not at the picture edge, not touching each other |
| *Only N good views: keep the parts in view and retry* | the parts left the picture or were lost: put them nearer the centre |

**Under the hood** (`HandEye.fit()` in `gui/orbcam.py`): unknowns are the camera-to-tool transform (6 numbers) and
the top point of each part (3 numbers each). Each frame adds: the part tops seen through their pixel rays on the
measured table plane, and the condition that the table plane is horizontal at `task.table_z`. Eight starting
orientations are tried and the best fit is kept (robust `soft_l1` loss, so one bad frame does not spoil it).

---

## 4.2 Measured values in `robot/config.yaml`

These are measured once by hand. Most lines have the date and how it was measured in a comment. If a value in the
`task:` section is `null`, the task refuses to run in Live and says which value is missing.

| Value | What it is | How to measure |
|---|---|---|
| `task.table_z` | tool Z when the pad tips touch the table (−166.9) | gripper vertical and closed, jog down until the pad tips touch the table; repeat in ~5 places, take the mean of Z (tablet, World, tool 1) |
| `task.parts.<part>.height` | part height (ring 20, hex 28.6) | calipers |
| `task.parts.<part>.grip` | height of the pad tips above the part bottom when gripping | choose so the pads hold enough of the part and stay clear of what is below |
| `task.seat.<part>` | height of the placed part's bottom above the table | calipers on the assembled stack |
| `task.jaw_r0` | tool R at which the jaws close along robot +X | jog R until the jaws close parallel to the table's X edge; fine-tune with the median of operator R nudges |
| `task.screw` | screwing: step angle, descent per turn, catch turns, limits | from the thread pitch (6.7 mm) and trials; see comments |
| `orbcam.home_pose` | home: camera sees the whole table, gripper vertical | jog to such a pose, check the picture shows the whole table, copy X Y Z W P R from the tablet |
| `orbcam.heights` | part heights used for the camera maths | calipers (same as above, plus base 29.6, assembled 39.4) |
| `orbcam.refine` | close-up re-centring: tolerance, tries, max correction | tuning |
| `pad_offset` | jaw centre vs tool point | fitted from runs; `r_cal: null` with the Orbbec |
| `work_x`, `work_y`, `work_z` | **safety box**: targets outside are refused | table area plus margin; `work_z` low limit keeps the pad tips ≥ 7 mm above the table |

After you change `robot/config.yaml`, **restart the GUI** (Ctrl+C in its terminal, start it again): it reads the
file at start.

---

## 4.3 Older calibrations (history)

The project used two other cameras before the Orbbec. Their calibration files and scripts are kept but are not used
with `extcam.mode: orbbec`:

| Camera | Script | Result |
|---|---|---|
| FANUC iRVision camera at a fixed snap pose | `robot/calib.py` (touch the part centre with the gripper, fit a homography) | `robot/calib.json`, `data/calib_wide/calib_wide.json` (still loaded at GUI start) |
| USB camera fixed above the table | `tools/extcam_calibrate_fit.py` (table holes matched to the 16 × 9 hole grid) | `data/extcam/calib_ext.json` |
| USB camera on the wrist | `tools/wrist_calibrate.py`, `tools/look_calibrate.py` (table holes) | `data/calib_wrist.json`, `data/calib_look.json` |

[← 3. Using the GUI](03_using_the_gui.md) · Next: [5. Troubleshooting and handover →](05_troubleshooting.md)
