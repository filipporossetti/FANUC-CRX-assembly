# 1. How it works

[← Back to the README](../README.md) · Next: [2. Install →](02_install.md)

This page explains the system from the outside in: the hardware, the programs, and then what happens step by step
when you take a photo and run the assembly task.

---

## 1.1 The hardware

| Piece | Model | Connected to |
|---|---|---|
| Robot arm | FANUC CRX-10iA (collaborative, 6 joints) | its controller |
| Controller | FANUC R-30iB Mini Plus, with the tablet teach pendant | the computer by Ethernet, port **CD38A**, IP `10.250.3.25` |
| Gripper | Schunk EGP-C, two parallel jaws | the controller (opened and closed by the robot program) |
| Camera | **Orbbec Gemini 305** 3D camera (colour + depth), mounted on the wrist, looking down | the computer by **USB** |
| Computer | The lab Mac (Apple Silicon). Linux or Windows also work, see [Install](02_install.md) | robot (Ethernet) and camera (USB) |
| Parts | a **base** (29.6 mm high), a **ring** (20 mm) and a **hexagon** nut (28.6 mm) that screws onto the ring | on the perforated table |

![What the wrist camera sees from home: the table with its grid of holes, the hexagon, the base and the ring](img/camera_colour.jpg)

*The colour picture from the wrist camera at the home pose. Top left to bottom right: the hexagon, the base
(with its threaded hole) and the ring. The white thing at the bottom is the gripper.*

![The same moment in the depth view: colours show the height above the table](img/camera_depth.jpg)

*The same moment seen by the depth sensor, coloured by height above the table (dark blue = table, warm = raised).
The three parts stand out; the gripper (red, bottom) is much closer to the camera.*

---

## 1.2 The programs

There are **three programs**. Two run on the computer, one on the robot controller.

```mermaid
flowchart TB
    subgraph PC["Computer (lab Mac)"]
        direction TB
        H["<b>Camera helper</b><br/>tools/orbbec_server.py<br/>owns the camera, keeps the latest<br/>colour + depth frame<br/>http://127.0.0.1:8805"]
        G["<b>GUI server</b><br/>gui/app.py<br/>detection, calibration, task logic,<br/>sends robot commands<br/>http://localhost:8800"]
        B["<b>Web browser</b><br/>the page you click on<br/>(gui/index.html)"]
        H -- "/pair.npz every 0.15 s" --> G
        B <-- "/api/status, /api/... (every second)" --> G
    end
    subgraph RC["FANUC controller"]
        P["<b>PC_SERVER</b><br/>small generic TP program,<br/>waits for a command in R[31]"]
    end
    CAM["Orbbec Gemini 305"] -- USB --> H
    G -- "Ethernet: HTTP" --> P
    P --> ARM["Arm + gripper"]
```

1. **Camera helper** (`tools/orbbec_server.py`). The Orbbec SDK opens the camera over USB. On macOS that needs
   administrator rights, so this small program runs as root (it is installed as a system service and starts with
   the Mac). It keeps the latest colour frame and the latest depth frame, **aligned pixel by pixel**, and serves
   them on `http://127.0.0.1:8805` (`/colour.jpg`, `/depth.png`, `/pair.npz`, `/info`). Only one program can use
   the camera at a time: that is why the GUI does not open the camera itself.

2. **GUI server** (`gui/app.py`). A Python web server on `http://localhost:8800`. It reads the frames from the
   helper, finds the parts, turns pixels into robot millimetres, plans the assembly and sends the robot commands.
   It listens **only on this computer** (127.0.0.1), on purpose: nobody else on the network can move the robot.
   To use it from another device see [Using the GUI from another device](03_using_the_gui.md#35-using-the-gui-from-another-device).

3. **PC_SERVER** on the controller (`robot/PC_SERVER.md`). FANUC robots only move while a program runs on the
   controller, and this controller has no remote-motion option. So one small, generic program was written once on
   the tablet. It knows nothing about parts or tasks: it waits for a command number, executes it, and waits again.
   All the intelligence is on the computer.

---

## 1.3 How the computer talks to the robot

The computer only uses the controller's built-in web server (HTTP over the Ethernet cable):

| What | How | File |
|---|---|---|
| Read the position, joints, alarms | `GET /md/curpos.dg`, `/md/erract.ls` | `robot/fanuc_snap.py` (read-only class) |
| Read whether PC_SERVER runs | `GET /KCL/show%20tasks` | `gui/app.py` |
| Write a number register | `GET /KAREL/ComSet?sValue=..&sIndx=..` | `robot/fanuc_send.py` |
| Stop | `GET /KCL/hold` then `/KCL/abort%20all` | `robot/fanuc_cmd.py` |

A command is a set of **numeric registers** that PC_SERVER watches:

| Register | Meaning |
|---|---|
| `R[31]` | the command: 1 joint move to pose · 2 linear move to pose · 3 gripper open · 4 gripper close · 5 snap (old iRVision camera) · 6 joint move given as joint angles |
| `R[32..37]` | the target: X Y Z (mm) W P R (deg) in World frame, tool 1; or the 6 joint angles for command 6 |

```mermaid
sequenceDiagram
    participant G as GUI (gui/app.py)
    participant C as Controller registers
    participant P as PC_SERVER
    G->>G: check the target is inside the work box
    G->>C: read R[31] — must be 0 (robot idle)
    G->>C: write R[32..37] = target
    G->>C: write R[31] = command (written last)
    P->>C: sees R[31] ≠ 0
    P->>P: moves the arm (J 20 % or L 100 mm/s, FINE)
    P->>C: R[31] = 0 (done)
    G->>C: polls R[31] until it is 0
    Note over G,P: If the move fails (unreachable, contact stop) PC_SERVER stops with an alarm and the GUI times out.
```

The GUI writes the command code **last**, so PC_SERVER never starts on a half-written target. A new command is
refused while the previous one is still running.

---

## 1.4 From pixels to robot millimetres

The camera moves with the arm, so a pixel means a different place on the table every time the robot moves.
Three things together turn a pixel into robot X/Y:

1. **The camera's own optics** (intrinsics: focal length and centre). The camera reports these itself (`/info`).
2. **Where the camera sits on the wrist** (the *hand-eye* calibration): a 4×4 transform from camera to tool,
   saved in `data/camera/handeye.json` (the path is set by `orbcam.handeye` in `robot/config.yaml`). It is measured once with the **Camera calibration** button
   (see [Calibration](04_calibration.md)).
3. **Where the robot is** when the frame was taken: read from the controller. The GUI only uses frames taken while
   the arm stood still (position read before and after the frame must match).

```mermaid
flowchart LR
    A["pixel (u, v)<br/>centre of the part's top"] --> B["ray from the camera<br/>(intrinsics)"]
    B --> C["meets the table plane,<br/>raised by the part height"]
    C --> D["camera → tool<br/>(hand-eye, handeye.json)"]
    D --> E["tool → world<br/>(robot pose X Y Z W P R)"]
    E --> F["robot X, Y in mm"]
```

**Why the table plane and not just the depth of one pixel?** A single depth reading is noisy. The table is fitted
as a plane on thousands of pixels (RANSAC, `table_plane()` in `gui/orbcam.py`), which is very steady. The part's
centre is found on its top surface in the depth image, and its known height (from `orbcam.heights` in
`robot/config.yaml`) says how far above the plane that top is.

---

## 1.5 Finding the parts

When the robot is at a pose with the gripper vertical (W ≈ 180°, P ≈ 0°) and the camera is calibrated, the GUI
analyses a frame every 2 seconds (while no other action is running). You can also press **Take a photo**.

```mermaid
flowchart TB
    F["colour + depth of the same moment,<br/>robot standing still"] --> Y{"YOLO model<br/>(--model, e.g. data/models/wrist.pt)"}
    Y -- "boxes + class<br/>(base, ring, hex, base_ring, assembled)" --> D["centre of each part's top surface<br/>from the depth inside the box"]
    Y -- "nothing found" --> DO["depth only: raised blobs on the table<br/>classified by height and shape"]
    D --> R["rotation from the straight edges<br/>(hexagon sides, ring/base flats) — policy/orient.py"]
    DO --> R
    R --> XY["robot X, Y, angle (section 1.4)"]
    XY --> S["scene check — policy/scene.py"]
    S --> PL["plan the steps — policy/task.py"]
```

**The scene check.** There is exactly one base, one ring and one hexagon, so only three situations make sense:

| Scene | What the camera sees | Next job |
|---|---|---|
| `separate` | base + ring + hexagon, apart | ring onto the base, then the hexagon |
| `base_ring` | base with the ring on it + hexagon | screw the hexagon on |
| `assembled` | one assembled part | nothing to do |
| `unclear` | anything else | the robot does not start: check the table |

The scene check can overrule YOLO (for example YOLO says "base + ring" but the only consistent scene says it is
the base), and it marks extra objects as *ignored* (distractors).

---

## 1.6 The assembly task, step by step

For the `separate` scene the plan is:

```mermaid
flowchart TB
    s1["1 · hover_ring<br/>go straight to just above the ring, jaws open"] --> s2
    s2["2 · grasp_ring<br/>down, close, lift, carry just above the base"] --> s3
    s3["3 · lower_ring<br/>lower onto the base, open, lift"] --> s4
    s4["4 · hover_hex<br/>just above the hexagon, jaws open"] --> s5
    s5["5 · grasp_hex<br/>down, close, carry just above the ring"] --> s6
    s6["6 · screw<br/>lower, let go so it sits on the thread, grip again,<br/>turn 60° at a time while going down"] --> s7
    s7["7 · photo_check_assembled<br/>go home, photo: the camera must see 'assembled'"]
```

Details that matter:

- **Gripper angle.** The jaws must close on flat faces. The part's angle (from 1.5) and `task.jaw_r0` (the R at
  which the jaws close along robot +X) give the tool R for the grip (`grip_r()` in `policy/task.py`).
- **Heights.** All Z values come from measured numbers in `robot/config.yaml`, section `task:`: `table_z` (tool
  point level with the table), each part's `height` and `grip` height, and the `seat` height where a placed part
  ends up. If one of them is `null`, the task refuses to run.
- **Refine.** When the gripper stops just above a part, the camera measures that part again from close by and the
  target is corrected (`orbcam.refine` in the config: up to 3 tries, at most 20 mm correction, otherwise the
  planned position is kept).
- **Step by step.** By default the task waits for **Next step** before every step. While it waits you can
  **nudge** the target (±1/2/5 mm, ±2/4/10°): the correction is kept for the rest of that part.
- **Screwing.** `task.screw` sets the step angle (−60°), how far it goes down per turn, the number of turns at the
  same height to catch the thread, and a safety stop so the jaw tips never reach the ring top.
- **Check.** The last step goes home and takes a photo; if the camera does not see `assembled`, the task stops
  with an error.
- **History.** Every run is saved in `data/runs/<date_time>/` (start photo, detections, every step target, nudges,
  log) and can be viewed on `http://localhost:8800/runs`.

---

## 1.7 Where everything is configured

Everything that is measured or tuned lives in **`robot/config.yaml`**, with a comment and a date on most lines.
The sections, from top to bottom:

| Section | What |
|---|---|
| `robot_ip`, `local_ip`, `timeout_s` | network |
| `work_x`, `work_y`, `work_z` | the safety box: every target outside is refused |
| `pick_wpr`, `pick_z`, `approach_mm`, `pad_offset` | gripper geometry |
| `joint_cmd`, `work_joints`, `vertical_wp` | PC_SERVER command 6 and the vertical work pose |
| `task:` | measured heights of the table and the parts, screwing parameters |
| `extcam:` | which camera is used (`mode: orbbec`) |
| `orbcam:` | 3D camera: helper URL, calibration file, **home pose**, part heights, refine settings |
| `snap_pose`, `parallax`, `look:` | the old cameras (iRVision, USB). Kept for history, not used with `mode: orbbec` |

[← Back to the README](../README.md) · Next: [2. Install →](02_install.md)
