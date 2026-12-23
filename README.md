<p align="center">
  <img src="docs/img/banner.jpg" alt="FANUC-CRX-assembly: a FANUC CRX cobot that finds three loose parts, picks them up and screws them together, guided by a 3D camera on its wrist">
</p>

<p align="center">
  <img alt="Python" src="https://img.shields.io/badge/Python-3.10%E2%80%933.13-3776AB?logo=python&logoColor=white">
  <img alt="YOLO11" src="https://img.shields.io/badge/vision-YOLO11-111111">
  <img alt="OpenCV" src="https://img.shields.io/badge/OpenCV-5-5C3EE8?logo=opencv&logoColor=white">
  <img alt="Robot" src="https://img.shields.io/badge/robot-FANUC%20CRX--10iA-F2C200">
  <img alt="Camera" src="https://img.shields.io/badge/3D%20camera-Orbbec%20Gemini%20305-0A7CFF">
  <img alt="Platforms" src="https://img.shields.io/badge/runs%20on-macOS%20%7C%20Linux%20%7C%20Windows-555555">
</p>

<p align="center">
  <a href="#what-it-does">What it does</a> ·
  <a href="#how-it-sees">How it sees</a> ·
  <a href="#highlights">Highlights</a> ·
  <a href="#the-control-room">The GUI</a> ·
  <a href="#quick-start">Quick start</a> ·
  <a href="#the-handover-guide">Full guide</a>
</p>

---

## What it does

Put a **base**, a **ring** and a **hexagon** anywhere on the table. The robot photographs the table with the 3D camera
on its wrist, recognises the three parts, works out where they are in millimetres, and assembles them: it sets the
ring on the base, then picks up the hexagon and **screws it onto the ring's thread**. A final photo checks the
result.

![One real run: three loose parts in, one assembly out](docs/img/before_after.jpg)

There are no fixtures, no taught positions for the parts and no markers. Everything the robot knows about the
parts comes from the camera, and everything it does is planned, shown and logged in a web page that any operator
can use.

## How it sees

![Photo, detection, depth, robot coordinates](docs/img/pipeline.jpg)

1. **Photo.** From its home pose the wrist camera sees the whole table: colour and depth at the same moment.
2. **Find the parts.** A YOLO11 model trained on photos of this table finds the base, the ring and the hexagon. A
   scene check makes sure the picture makes sense (three parts apart, or the ring already on the base, or done)
   and ignores anything else on the table.
3. **Depth.** The table plane is fitted from the depth, so the system knows how high each part stands and how
   the camera is tilted.
4. **Where, in mm.** Each part's centre is projected through the **calibrated camera** onto the table plane,
   raised by the part's height, and turned into robot coordinates. The angle of its flat sides sets the rotation
   of the jaws.

## Highlights

<table>
<tr>
<td width="50%" valign="top">

**Sub-millimetre camera calibration.** The camera's position on the wrist was fitted from **53 views** of the
table: **172 holes** seen **8,223 times**, together with the lens distortion. Mean fit error **0.15 mm** (0.18 px).
The animation shows where the calibration predicts each hole, in every view.

</td>
<td width="50%">

![Calibration: predicted table holes in every view](docs/img/calibration.gif)

</td>
</tr>
<tr>
<td width="50%" valign="top">

**A detector trained on this table.** The YOLO11 model was trained on photos of this table, labelled in the
project's own labelling page. It finds the three parts in any layout and rotation, and leaves alone what is not
one of them (a gear, a cable, a tape roll).

</td>
<td width="50%">

![The detector on nine different layouts](docs/img/detections.jpg)

</td>
</tr>
</table>

**A second look before every grasp.** When the gripper stops above a part, the camera looks again from 10 cm
higher, fits the part's outline and corrects the jaw rotation before going down:

![Close-ups during a run](docs/img/closeups.jpg)

**Screwing with a parallel gripper.** The gripper cannot spin, so the robot lets go of the hexagon on the thread,
grips it again and turns it 60° at a time while it goes down by the thread pitch.

**Safe by design.**
- The GUI always starts in **Dry run**: everything is planned and shown, nothing moves.
- Every target is checked against a **safety box**: the jaw tips can never come within 7 mm of the table.
- **Stop**, Esc or Space brake the robot on its path.
- The GUI only accepts connections from the computer it runs on, so nobody on the network can move the robot.

**The operator stays in charge.**
- In **step-by-step** mode the robot waits before every step.
- **Nudges** (X, Y, R, Z) fix a position by hand, and every nudge is logged.
- The average correction of the last runs can be saved and applied to the next ones.
- Every run is saved with its photo, detections, targets and log, and can be browsed at `/runs`.

**Nothing extra on the robot.** The computer talks to the stock FANUC controller over its built-in web server. On
the robot side there is a single small TP program, **PC_SERVER**, that waits for a command in a register and
executes it.

## The control room

![The GUI at the end of a run on 18 December 2026](docs/img/gui_live.jpg)

*The GUI at the end of a run on 18 December 2026 (step 6 of 7 done: the hexagon is screwed on). The camera
picture is on the left, the task and its steps are in the middle, and Stop, gripper and moves are on the right.
It is a single web page with no installation: Italian and English, light theme with a high-contrast option.*

## Under the hood

```mermaid
flowchart LR
    subgraph PC["Your computer"]
        CAM["Camera helper<br/>tools/orbbec_server.py"]
        GUI["GUI server<br/>gui/app.py"]
        V["Vision<br/>YOLO11 · depth · calibration"]
        T["Task planner<br/>policy/task.py"]
        B["Browser<br/>localhost:8800"]
    end
    O["Orbbec Gemini 305<br/>on the wrist"] -- USB --> CAM
    CAM -- "colour + depth" --> GUI
    GUI <--> V
    GUI <--> T
    B <--> GUI
    GUI -- "HTTP: registers R[31..37]" --> R["FANUC R-30iB Mini Plus<br/>PC_SERVER"]
    R --> C["CRX-10iA + Schunk EGP-C"]
```

| Layer | What it uses |
|---|---|
| Robot | FANUC CRX-10iA, R-30iB Mini Plus, Schunk EGP-C gripper; one TP program (PC_SERVER) |
| Camera | Orbbec Gemini 305 3D camera (`pyorbbecsdk2`), colour 1280 × 800 and aligned depth |
| Vision | Ultralytics YOLO11, OpenCV, NumPy, SciPy (least-squares calibration) |
| GUI | Python standard-library web server and one plain HTML/JS page: nothing to build |
| Platforms | macOS, Linux, Windows; other devices connect through an SSH tunnel |

**In numbers.** From the first commit to an assembled part in **9 days** (10 to 18 December 2026): 112 commits,
about 5,000 lines of Python and an 1,100-line GUI page. Over that time the system went through four camera
set-ups, from the controller's iRVision camera to the Orbbec 3D camera (see [history](#14-open-points-and-project-history)).

## Quick start

```bash
git clone --recurse-submodules https://github.com/filipporossetti/FANUC-CRX-assembly.git && cd FANUC-CRX-assembly
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt ultralytics scipy pyorbbecsdk2
sudo -E .venv/bin/python tools/orbbec_server.py &            # camera helper (macOS needs sudo; see 4.8)
.venv/bin/python gui/app.py --model data/models/orb.pt       # open http://localhost:8800
```

This is only the short version. Driver set-up, the network to the robot, PC_SERVER, Windows and Linux, and the
first-start checklist are all in [section 4](#4-install-everything-from-scratch).

## Author

Designed and built by [@filipporossetti](https://github.com/filipporossetti): robot interface, vision,
calibration, task planning and GUI.

---

# The handover guide

Everything below is the full guide for whoever works on this project next. It assumes you start with **nothing but
this repository, the robot and the camera**: a fresh computer (macOS, Linux or Windows) on which you install
everything yourself. It has two parts:

- **[Part 1: General setup](#part-1-general-setup)**: the hardware, how the software works, installing everything,
  the GUI, using it from other devices, and the camera calibration. This is the base for any task.
- **[Part 2: The task already implemented](#part-2-the-task-already-implemented-assembling-base-ring-and-hexagon)**:
  the robot already knows one task, **assembling three parts** (it puts the ring on the base, then screws the
  hexagon onto the ring). What it does and how to perform it, step by step.

At the end: [troubleshooting, file map, open points and history](#reference).

## Contents

**Part 1: General setup**
1. [Safety](#1-safety)
2. [The hardware](#2-the-hardware)
3. [How the software works](#3-how-the-software-works)
4. [Install everything from scratch](#4-install-everything-from-scratch)
5. [The GUI](#5-the-gui)
6. [Using the GUI from other devices](#6-using-the-gui-from-other-devices)
7. [Camera calibration and measured values](#7-camera-calibration-and-measured-values)

**Part 2: The task already implemented**

8. [What the task does](#8-what-the-task-does)
9. [How to perform the task, step by step](#9-how-to-perform-the-task-step-by-step)
10. [Task settings](#10-task-settings)
11. [Improving the part detection (re-training YOLO)](#11-improving-the-part-detection-re-training-yolo)

**Reference**

12. [Troubleshooting](#12-troubleshooting)
13. [File map](#13-file-map)
14. [Open points and project history](#14-open-points-and-project-history)

---

# Part 1: General setup

## 1. Safety

- The GUI starts in **Dry run**: nothing is sent to the robot, the commands are only written in the log.
- In **Live** the robot moves. Somebody stays at the robot with a hand on **Pause or the E-stop**.
- The **Stop** button in the GUI (or Esc / Space) is a software stop over the network. It is **not** an emergency stop.
- Every target is checked against a work box (`work_x`, `work_y`, `work_z` in `robot/config.yaml`) before it is
  sent. Never widen the box to make a move "go through".
- Speeds are fixed inside the robot program (joint 20 %, linear 100 mm/s) and scaled again by the tablet override:
  the computer cannot make the robot go faster than that. Start with a low override (10–30 %).

## 2. The hardware

| Piece | Model | Connected to |
|---|---|---|
| Robot arm | FANUC CRX-10iA (collaborative, 6 joints) | its controller |
| Controller | FANUC R-30iB Mini Plus, with the tablet teach pendant | your computer by Ethernet, controller port **CD38A**, robot IP `10.250.3.25` |
| Gripper | Schunk EGP-C, two parallel jaws | the controller (opened and closed by the robot program) |
| Camera | **Orbbec Gemini 305** 3D camera (colour + depth), on the wrist, looking down | your computer by **USB 3** |
| Computer | yours: macOS (Apple Silicon), Linux or Windows | robot (Ethernet; a USB-Ethernet adapter is fine) and camera (USB) |
| Table | perforated plate in front of the robot | |

The camera gives two pictures at once, aligned pixel by pixel: a normal **colour** picture and a **depth** picture,
where each pixel is a distance. Below, the colour picture from home, and the depth coloured by height above the
table (dark blue = table, warm = raised; the gripper, much closer to the camera, is red):

<p>
  <img src="docs/img/camera_colour.jpg" width="49%" alt="The colour picture from home">
  <img src="docs/img/camera_depth.jpg" width="49%" alt="The depth view: colours show the height above the table">
</p>

## 3. How the software works

### 3.1 The three programs

Two run on your computer, one on the robot controller.

```mermaid
flowchart TB
    subgraph PC["Your computer"]
        direction TB
        H["<b>Camera helper</b><br/>tools/orbbec_server.py<br/>owns the camera, keeps the latest<br/>colour + depth frame<br/>http://127.0.0.1:8805"]
        G["<b>GUI server</b><br/>gui/app.py<br/>vision, calibration, task logic,<br/>sends robot commands<br/>http://localhost:8800"]
        B["<b>Web browser</b><br/>the page you click on<br/>(gui/index.html)"]
        H -- "colour + depth every 0.15 s" --> G
        B <-- "status and buttons" --> G
    end
    subgraph RC["FANUC controller"]
        P["<b>PC_SERVER</b><br/>small generic TP program,<br/>waits for a command in R[31]"]
    end
    CAM["Orbbec Gemini 305"] -- USB --> H
    G -- "Ethernet: HTTP" --> P
    P --> ARM["Arm + gripper"]
```

1. **Camera helper** (`tools/orbbec_server.py`). The Orbbec SDK opens the camera over USB (on macOS that needs
   administrator rights, so it runs with `sudo`). It keeps the latest colour and depth frame and serves them on
   `http://127.0.0.1:8805` (`/colour.jpg`, `/depth.png`, `/pair.npz`, `/info`). Only one program can use the
   camera at a time: that is why the GUI does not open the camera itself. You install it as a service so it starts
   with the computer ([step 4.8](#48-start-the-camera-helper)).
2. **GUI server** (`gui/app.py`). A Python web server on `http://localhost:8800`. It reads the frames from the
   helper, finds objects, turns pixels into robot millimetres, runs tasks and sends the robot commands. It listens
   **only on the computer it runs on** (127.0.0.1), on purpose: nobody else on the network can open it and move the
   robot. For other devices see [section 6](#6-using-the-gui-from-other-devices).
3. **PC_SERVER** on the controller (`robot/PC_SERVER.md`). FANUC robots only move while a program runs on the
   controller, and this controller has no remote-motion option. So one small, generic program was written on the
   tablet: it waits for a command number, executes it, waits again. It knows nothing about parts or tasks; all the
   intelligence is on the computer. It is stored on the controller, so it is already there
   ([step 4.9](#49-the-robot-program-pc_server)).

### 3.2 How the computer talks to the robot

Only through the controller's built-in web server (HTTP over the Ethernet cable):

| What | How | File |
|---|---|---|
| Read the position, joints, alarms | `GET /md/curpos.dg`, `/md/erract.ls` | `robot/fanuc_snap.py` (read-only) |
| Read whether PC_SERVER runs | `GET /KCL/show%20tasks` | `gui/app.py` |
| Write a number register | `GET /KAREL/ComSet?sValue=..&sIndx=..` | `robot/fanuc_send.py` |
| Stop | `GET /KCL/hold` then `/KCL/abort%20all` | `robot/fanuc_cmd.py` |

A command is a set of **numeric registers** that PC_SERVER watches:

| Register | Meaning |
|---|---|
| `R[31]` | the command: 1 joint move to pose · 2 linear move to pose · 3 gripper open · 4 gripper close · 5 snap (old iRVision camera, not used) · 6 joint move given as joint angles |
| `R[32..37]` | the target: X Y Z (mm) W P R (deg) in World frame, tool 1; or the 6 joint angles for command 6 |

```mermaid
sequenceDiagram
    participant G as GUI (gui/app.py)
    participant C as Controller registers
    participant P as PC_SERVER
    G->>G: check the target is inside the work box
    G->>C: read R[31], must be 0 (robot idle)
    G->>C: write R[32..37] = target
    G->>C: write R[31] = command (written last)
    P->>C: sees R[31] not 0
    P->>P: moves the arm (J 20 % or L 100 mm/s, FINE)
    P->>C: R[31] = 0 (done)
    G->>C: polls R[31] until it is 0
    Note over G,P: If a move fails (unreachable, contact stop) PC_SERVER stops with an alarm and the GUI times out.
```

The command code is written **last**, so PC_SERVER never starts on a half-written target, and a new command is
refused while the previous one is still running. Any new task is built from these same commands (move, open,
close): see `robot/fanuc_cmd.py`.

### 3.3 From pixels to robot millimetres

The camera moves with the arm, so a pixel means a different place on the table every time the robot moves.
Three things together turn a pixel into robot X/Y/Z:

1. **The camera's optics** (focal length, image centre): reported by the camera itself (`/info`).
2. **Where the camera sits on the wrist** (the *hand-eye* calibration): a 4×4 transform from camera to tool, in
   `data/camera/handeye.json` ([section 7](#7-camera-calibration-and-measured-values)).
3. **Where the robot is** when the frame was taken, read from the controller. Only frames taken while the arm
   stands still are used.

```mermaid
flowchart LR
    A["pixel (u, v)<br/>centre of the object's top"] --> B["ray from the camera<br/>(optics)"]
    B --> C["meets the table plane,<br/>raised by the object height"]
    C --> D["camera to tool<br/>(handeye.json)"]
    D --> E["tool to world<br/>(robot pose X Y Z W P R)"]
    E --> F["robot X, Y in mm"]
```

A single depth reading is noisy, so the table is fitted as a **plane** on thousands of depth pixels (RANSAC,
`table_plane()` in `gui/orbcam.py`), which is very steady. The object's position is then the pixel's ray meeting
that plane, raised by the object's known height. Positions are computed when the gripper is **vertical**
(W ≈ 180°, P ≈ 0°), as at the home pose.

### 3.4 Where everything is configured

Everything measured or tuned is in **`robot/config.yaml`**, most lines with a comment and a date:

| Section | What |
|---|---|
| `robot_ip`, `local_ip`, `timeout_s` | network |
| `work_x`, `work_y`, `work_z` | the safety box |
| `pick_wpr`, `pick_z`, `approach_mm`, `pad_offset` | gripper geometry |
| `joint_cmd`, `work_joints`, `vertical_wp` | PC_SERVER command 6 and the vertical work pose |
| `extcam:` | which camera is used (`mode: orbbec`) |
| `orbcam:` | 3D camera: helper URL, calibration file, **home pose**, object heights, re-centring |
| `task:` | the assembly task's measured values ([section 10](#10-task-settings)) |
| `snap_pose`, `parallax`, `look:` | older cameras: kept for history, not used with `mode: orbbec` |

The GUI reads this file at start: **restart the GUI after you change it**.

## 4. Install everything from scratch

You start with: the **robot** in the lab (PC_SERVER is stored on its controller), the **Orbbec Gemini 305** on its
wrist, and **this repository**. Install everything below on **your own computer**, in order.

| Step | macOS | Linux (Ubuntu 22.04 / 24.04) | Windows 10 / 11 |
|---|---|---|---|
| [4.1 Git and Python](#41-git-and-python) | Xcode tools + Homebrew | `apt` | python.org + Git for Windows |
| [4.2 Get the code](#42-get-the-code) | same | same | same |
| [4.3 Python packages](#43-python-environment-and-packages) | `.venv/bin/...` | `.venv/bin/...` | `.venv\Scripts\...` |
| [4.4 Camera driver](#44-orbbec-camera-driver) | none, needs `sudo` | udev rules | none (+ optional script) |
| [4.5 Camera viewer](#45-orbbec-viewer) | OrbbecViewer macOS | OrbbecViewer Linux | OrbbecViewer Windows |
| [4.6 Data files](#46-the-data-files) | in the repo | in the repo | in the repo |
| [4.7 Network](#47-network-to-the-robot) | fixed IP | fixed IP | fixed IP |
| [4.8 Camera helper](#48-start-the-camera-helper) | launchd script | systemd unit | Task Scheduler |
| [4.9 Robot program](#49-the-robot-program-pc_server) | check on the tablet | | |
| [4.10 First start](#410-first-start-and-checklist) | | | |

**Versions known to work** (December 2026, macOS on Apple Silicon):

| Package | Version |
|---|---|
| Python | 3.13.9 |
| pyorbbecsdk2 (Orbbec SDK for Python) | 2.1.3 |
| OrbbecViewer | 2.10.6 |
| ultralytics (YOLO) | 8.4.233 |
| torch / torchvision | 2.15.0 / 0.29.2 |
| opencv-python, opencv-python-headless | 5.1.0.95 |
| numpy / scipy | 2.5.5 / 1.18.1 |
| requests / PyYAML / pillow | 2.34.2 / 6.0.4 / 13.0.0 |

### 4.1 Git and Python

You need **Git** and **Python 3.10 to 3.13** (the Orbbec package has ready-made builds for 3.8 to 3.14 on all
three systems; 3.13 is the tested one).

**macOS (Apple Silicon):**
```bash
xcode-select --install          # Apple command line tools (includes git)
/bin/bash -c "$(curl -fsSL https://raw.githubusercontent.com/Homebrew/install/HEAD/install.sh)"   # Homebrew
brew install python@3.13
python3.13 --version            # -> Python 3.13.x
```

**Linux (Ubuntu / Debian):**
```bash
sudo apt update
sudo apt install -y git python3 python3-venv python3-pip libgl1 libusb-1.0-0
python3 --version               # 3.10 or newer
```
(`libgl1` is needed by OpenCV, `libusb-1.0-0` by the Orbbec SDK.)

**Windows 10 / 11:**
1. Install **Python 3.13 (64-bit)** from <https://www.python.org/downloads/windows/> and tick
   **"Add python.exe to PATH"** in the installer.
2. Install **Git for Windows** from <https://git-scm.com/download/win> (default options).
3. In **PowerShell** check: `py -3.13 --version` and `git --version`.

### 4.2 Get the code

```bash
git clone --recurse-submodules https://github.com/filipporossetti/FANUC-CRX-assembly.git
cd FANUC-CRX-assembly
```

`--recurse-submodules` also downloads `third_party/Atlas` (an old offline tracker, see
[history](#14-open-points-and-project-history)); the GUI does not need it. The commands below assume the folder is
`~/FANUC-CRX-assembly` (macOS/Linux) or `C:\Users\<you>\FANUC-CRX-assembly` (Windows).

### 4.3 Python environment and packages

Create a **virtual environment named `.venv` inside the project folder** (the scripts and the camera service
expect exactly that name). `requirements.txt` has only the basic packages: also install **ultralytics** (YOLO),
**scipy** (calibration fit) and **pyorbbecsdk2** (camera SDK).

**macOS / Linux:**
```bash
cd ~/FANUC-CRX-assembly
python3.13 -m venv .venv          # Linux: python3 -m venv .venv
.venv/bin/pip install --upgrade pip
.venv/bin/pip install -r requirements.txt ultralytics scipy pyorbbecsdk2
.venv/bin/python -c "import cv2, numpy, scipy, yaml, requests, PIL, ultralytics, pyorbbecsdk; print('all good')"
```

**Windows (PowerShell):**
```powershell
cd $HOME\FANUC-CRX-assembly
py -3.13 -m venv .venv
.venv\Scripts\python -m pip install --upgrade pip
.venv\Scripts\pip install -r requirements.txt ultralytics scipy pyorbbecsdk2
.venv\Scripts\python -c "import cv2, numpy, scipy, yaml, requests, PIL, ultralytics, pyorbbecsdk; print('all good')"
```

Notes: the pip package is called `pyorbbecsdk2` but you `import pyorbbecsdk`. `ultralytics` pulls in PyTorch
(about 1 GB), so the first install takes a while.

### 4.4 Orbbec camera driver

The Orbbec SDK that talks to the camera is **inside `pyorbbecsdk2`** (step 4.3): there is no separate driver to
download. What differs per system is the **USB permission**.

**Plug the camera into a USB 3 port** (USB-C on a Mac, a blue USB-A port on a PC) with its own cable. On USB 2
colour and depth may not both run at full rate.

**macOS: administrator rights.** The SDK opens the camera directly over USB, which only root may do, so camera
programs start with `sudo -E`:
```bash
sudo -E .venv/bin/python tools/orbbec_grab.py
```
It prints the camera name, serial and firmware, the colour/depth modes, the colour intrinsics, and
`colour (800, 1280, 3) -> .../data/orbbec/colour.png`. *No Orbbec camera found* = check cable and port.

**Linux: install the udev rules once**, then no sudo is needed:
```bash
curl -LO https://raw.githubusercontent.com/orbbec/OrbbecSDK_v2/main/scripts/env_setup/99-obsensor-libusb.rules
sudo cp 99-obsensor-libusb.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
# unplug and plug the camera again, then:
.venv/bin/python tools/orbbec_grab.py
```
(The same rules are installed by `install_udev_rules.sh` in
[OrbbecSDK_v2/scripts/env_setup](https://github.com/orbbec/OrbbecSDK_v2/tree/main/scripts/env_setup).)

**Windows: works out of the box** (the camera appears in Device Manager). Test with
`.venv\Scripts\python tools\orbbec_grab.py`. Recommended by Orbbec: register the frame metadata (timestamps used
to sync colour and depth). Download `obsensor_metadata_win10.ps1` from
[OrbbecSDK_v2/scripts/env_setup](https://github.com/orbbec/OrbbecSDK_v2/tree/main/scripts/env_setup), then in an
**administrator** PowerShell, with the camera plugged in:
```powershell
Set-ExecutionPolicy -ExecutionPolicy RemoteSigned -Scope CurrentUser
.\obsensor_metadata_win10.ps1 -op install_all
```
Repeat it whenever a **new** camera is connected.

### 4.5 Orbbec Viewer

**OrbbecViewer** is Orbbec's program to look at the camera, change its settings and **update its firmware**. The
GUI does not need it, but it is the quickest check that the camera works.

1. Open <https://github.com/orbbec/OrbbecSDK_v2/releases> and pick the latest release (tested: **v2.10.6**).
2. Under *Assets* download the **OrbbecViewer** file for your system:

   | System | File (v2.10.6) |
   |---|---|
   | macOS (Apple Silicon) | `OrbbecViewer_v2.10.6_..._macOS_arm64.tar.gz` |
   | Linux PC | `OrbbecViewer_v2.10.6_..._linux_x86_64.tar.gz` |
   | Linux ARM (Jetson, Raspberry Pi) | `OrbbecViewer_v2.10.6_..._linux_arm64.tar.gz` |
   | Windows | `OrbbecViewer_v2.10.6_..._win_x64.zip` |

3. Unpack and start it.

   **macOS:**
   ```bash
   mkdir -p ~/Applications/OrbbecViewer_dl
   tar -xzf ~/Downloads/OrbbecViewer_v2.10.6_*_macOS_arm64.tar.gz -C ~/Applications/OrbbecViewer_dl
   xattr -dr com.apple.quarantine ~/Applications/OrbbecViewer_dl    # otherwise macOS blocks it
   sh tools/orbbec_viewer.sh                                        # asks for your password (sudo)
   ```
   `tools/orbbec_viewer.sh` expects exactly
   `~/Applications/OrbbecViewer_dl/OrbbecViewer_v2.10.6_202609291808_d336e26_macOS_arm64/`. With another
   version, `cd` into the unpacked folder and run `sudo ./OrbbecViewer`.

   **Linux:**
   ```bash
   mkdir -p ~/OrbbecViewer && tar -xzf OrbbecViewer_v2.10.6_*_linux_x86_64.tar.gz -C ~/OrbbecViewer
   cd ~/OrbbecViewer/OrbbecViewer_v2.10.6_*/ && ./OrbbecViewer
   ```

   **Windows:** right click the zip → *Extract All*, double-click `OrbbecViewer.exe`.

4. Switch on the **Color** and **Depth** streams: you should see the table.

> **Only one program can use the camera.** Stop the camera helper (step 4.8) before you open OrbbecViewer, and
> start it again when you close the viewer.

This repo also has a small viewer: colour and depth side by side, distance in mm under the mouse:
```bash
sudo -E .venv/bin/python tools/orbbec_view.py      # Linux/Windows: without "sudo -E". Keys: q close, s save
```

### 4.6 The data files

`data/` holds photos, datasets and training runs (about 1 GB) and is **not in git**, except the few files a fresh
install needs. They come with the clone:

| File | What | If it is missing |
|---|---|---|
| `data/calib_wide/calib_wide.json` | old camera calibration, loaded at GUI start | the GUI does not start |
| `data/camera/handeye.json` | **camera calibration** (camera position on the wrist) | the GUI cannot compute positions ([section 7](#7-camera-calibration-and-measured-values)) |
| `data/models/orb.pt` | YOLO model for the task's parts, trained on Orbbec photos (`--model`) | parts are found from depth only |
| `data/corrections_orb.json` | saved average corrections for the Orbbec camera | no corrections applied (starts empty) |
| `data/labels_orb/`, `data/labels_wrist/` | YOLO labels of the training photos | only needed to re-train |

Everything else under `data/` (`runs/`, `orbsnaps/`, `nudges.csv`, ...) is created by the GUI as you work.

### 4.7 Network to the robot

The controller is at **`10.250.3.25`** on its Ethernet port **CD38A**. Connect your computer to it with a cable
and give that adapter the **fixed address `10.250.3.20`**: it is the address written in `robot/config.yaml`
(`local_ip`), so nothing else needs changing.

| Setting | Value |
|---|---|
| IP address | `10.250.3.20` |
| Subnet mask | `255.255.255.0` (check on the tablet: *Menu → Setup → Host Comm → TCP/IP*, port CD38A) |
| Router / gateway, DNS | empty |

**macOS:** *System Settings → Network →* the Ethernet adapter → *Details → TCP/IP*: Configure IPv4 **Manually**,
address and mask, Router empty.

**Linux:**
```bash
nmcli device                       # find the adapter name, e.g. enx00e04c...
sudo nmcli con add type ethernet ifname <adapter> con-name robot ipv4.method manual ipv4.addresses 10.250.3.20/24
sudo nmcli con up robot
```

**Windows:** *Settings → Network & Internet → Ethernet →* the adapter → *IP assignment → Edit → Manual*, IPv4 on,
IP `10.250.3.20`, mask `255.255.255.0`, gateway empty.

**Test** (Windows: `curl.exe`):
```bash
ping 10.250.3.25
curl -s http://10.250.3.25/md/curpos.dg | head -20      # must show "CURRENT WORLD POSITION"
```

If you must use another address, set `local_ip` in `robot/config.yaml` to it (or leave it empty when the computer
has only one way to `10.250.3.x`). An address your computer does not have makes every robot request fail.

### 4.8 Start the camera helper

The GUI reads the camera only through `tools/orbbec_server.py`. Test it by hand first:
```bash
sudo -E .venv/bin/python tools/orbbec_server.py     # Linux/Windows: without "sudo -E"
# -> "camera on: colour 1280x800 @30 ..."; leave it running
```
In a second terminal:
```bash
curl -s http://127.0.0.1:8805/info
# -> {"intr": {"fx": 612.9, ... "w": 1280, "h": 800}, "age": 0.002, "fps": 30.0, ...}
```
<http://127.0.0.1:8805/colour.jpg> in a browser shows the latest picture. Stop the test with Ctrl+C, then install it
as a **service**, so it starts by itself with the computer and restarts if it stops.

**macOS (launchd, script included):**
```bash
sudo sh tools/install_camera_service.sh          # install and start
tail -f /tmp/orbbec_server.log                   # its log
sudo sh tools/install_camera_service.sh remove   # uninstall
# stop it (to free the camera for OrbbecViewer) and start it again:
sudo launchctl bootout system/eu.made.orbbec
sudo launchctl bootstrap system /Library/LaunchDaemons/eu.made.orbbec.plist
```
The script points the service at **this** folder's `.venv`: if you move the folder, run it again.

**Linux (systemd):** create `/etc/systemd/system/made-orbbec.service` (replace `/home/you/FANUC-CRX-assembly` and `you`):
```ini
[Unit]
Description=MADE cobot - Orbbec camera helper
After=network.target

[Service]
User=you
WorkingDirectory=/home/you/FANUC-CRX-assembly
ExecStart=/home/you/FANUC-CRX-assembly/.venv/bin/python tools/orbbec_server.py
Restart=always
RestartSec=2

[Install]
WantedBy=multi-user.target
```
```bash
sudo systemctl daemon-reload
sudo systemctl enable --now made-orbbec      # start now and at every boot
journalctl -u made-orbbec -f                 # its log
sudo systemctl stop made-orbbec              # free the camera for OrbbecViewer
```

**Windows:** simplest is a PowerShell window left open with
`cd $HOME\FANUC-CRX-assembly; .venv\Scripts\python tools\orbbec_server.py`. To start it automatically:
*Task Scheduler → Create Task*: trigger **At log on**; action **Start a program**,
program `C:\Users\<you>\FANUC-CRX-assembly\.venv\Scripts\pythonw.exe`, arguments `tools\orbbec_server.py`,
*Start in* `C:\Users\<you>\FANUC-CRX-assembly`; in *Settings* tick "If the task fails, restart every 1 minute".

### 4.9 The robot program PC_SERVER

PC_SERVER is stored **on the controller**, so normally it is already there. Check on the tablet: *Select* (program
list) shows **PC_SERVER**. Only on a new or reset controller, set it up again:

1. Create the TP program **PC_SERVER** and type it as listed in [`robot/PC_SERVER.md`](robot/PC_SERVER.md).
2. Add **command 6** as in [`robot/PC_SERVER_cmd6.md`](robot/PC_SERVER_cmd6.md); keep `joint_cmd: true` in
   `robot/config.yaml`.
3. It uses registers `R[30..37]`, `PR[30]`, `PR[31]`: check nothing else uses them.
4. For the GUI **Stop** button the controller must accept `HOLD`, `PAUSE` and `ABORT` over HTTP. On this robot they
   were removed from the list of refused commands (`$HTTPKCL.CMDS[3,9,10]`, 2026-12-12; the original list is in
   `robot/backup/httpkcl_original.va`). `RUN`, `MOVE`, `CONTINUE` stay refused: the network can stop the robot but
   cannot start a program.
5. Tool frame 1 = the gripper (tool point at the jaw tips), User frame 0 = World.

### 4.10 First start and checklist

```bash
cd ~/FANUC-CRX-assembly
.venv/bin/python gui/app.py --model data/models/orb.pt
# -> "GUI on http://localhost:8800  (DRY RUN)"
```
(Windows: `.venv\Scripts\python gui\app.py --model data\models\orb.pt`.) Open <http://localhost:8800>:

- [ ] header chip **Connected** (green): the robot answers over Ethernet
- [ ] live camera picture in the big panel: the helper works
- [ ] the log (button **Log**) says *Orbbec hand-eye calibration loaded (0.15 mm)*: the calibration is there
- [ ] **PC_SERVER** chip shows RUNNING once you start it on the tablet
- [ ] switch on **Dry run**; press **Go home**; the log shows `[dry run] home: X=... Y=... Z=...`

| Option | Meaning |
|---|---|
| `--model PATH` | YOLO model for the objects (`data/models/orb.pt`). Without it a simple dark-blob detector is used |
| `--port N` | another port (default 8800) |
| environment `NO_EXTCAM=1` | start without any camera (only to test the page and the robot link) |

**Differences between systems** (the code is the same):

| Topic | macOS | Linux | Windows |
|---|---|---|---|
| Camera programs need admin | yes, `sudo -E` | no, after the udev rules | no |
| Camera helper service | `tools/install_camera_service.sh` | systemd unit | Task Scheduler |
| YOLO training (`policy/train_parts.py`) | Apple GPU (`device="mps"`) | change to `device=0` (NVIDIA) or `"cpu"` | same as Linux |
| Paths in commands | `/` | `/` | `\` |

## 5. The GUI

### 5.1 Start it

1. **Robot**: controller on, tablet in **AUTO**, no alarms. Select **PC_SERVER**, *Go To Beginning* (FCTN →
   ABORT ALL first if another program is paused), **Run**. Override low (10–30 %) at first.
2. **Camera helper**: running as a service (step 4.8). Check: `curl -s http://127.0.0.1:8805/info` shows `"fps": 30`.
3. **GUI**: `.venv/bin/python gui/app.py --model data/models/orb.pt` and open <http://localhost:8800>
   (Chrome, Safari, Firefox, Edge). Keep that terminal open: closing it (or Ctrl+C) stops the GUI.

**IT | EN** switches the page to Italian (also `http://localhost:8800/?lang=it`); **Contrast** gives a
high-contrast version.

### 5.2 The screen

![The GUI, with every area numbered](docs/img/gui_annotated.png)

*The GUI at home, Live, after a photo: the assembly task (Part 2) is planned with its 7 steps. The red chip
"GUI server stopped" at the top left was only the page waiting for a slow status answer when the picture was taken.*

| # | Area | What it does |
|---|---|---|
| **1** | **Status chips** | **Connected / Not reachable**: the robot answers over Ethernet. **At home / Not at home**: the arm is at the home pose (camera straight down on the whole table). **PC_SERVER**: RUNNING / PAUSED / ABORTED. "GUI server stopped" = the page lost contact with `gui/app.py` (stopped or busy) |
| **2** | **Dry run / Live** | **Dry run** (at start): commands only go to the log. **Live**: commands move the robot; asks for confirmation; a red banner reminds you to keep a hand on Pause or the E-stop |
| **3** | **Camera picture** | live colour picture; the inset (bottom left) is the depth view: click it to swap the two. Found objects are outlined with their names. Yellow chip *Camera moving: go home to see the parts* = the gripper is not vertical, so positions are not computed |
| **4** | **Target** | zoom on the chosen object, its robot **X, Y** (mm) and **R** (deg), tags such as *In the work area*; the other objects in a table (click one to choose it) |
| **5** | **Task card** | the assembly task of Part 2: its steps, **Run the task**, **Next step**, nudge pad, **Step by step** checkbox ([section 9](#9-how-to-perform-the-task-step-by-step)) |
| **6** | **Stop** | stops now (also **Esc** / **Space**): HOLD then ABORT ALL, so the move cannot be resumed by mistake. Software stop, **not an emergency stop** |
| **7** | **Take a photo** | goes home if needed, finds the objects, saves the frame in `data/orbsnaps/` (a green banner confirms *Photo N saved*) |
| **8** | **Gripper** / **Move** | **Open**, **Close** the jaws; **Go home** (lifts straight up first if the gripper is low) |
| **9** | **Where it is** | 3D model of the robot, joint angles, turn counters, and the **active alarms in plain words with what to do** |
| **10** | **Runs** / **Last photo** / **Log** | run history (`/runs`) / last picture of the old iRVision camera (not used) / everything the GUI did and every command sent |

Below area 9 (scroll down) is **Reset**: after a stop, a collision or an error it ends the sequence in the GUI and
clears the pending command (`R[31] = 0`). It does not move the robot.

### 5.3 When the robot stops

After a stop, a collision or an alarm the right column shows **"It stopped. To start again:"**:

1. On the tablet press **RESET**.
2. **Abort** PC_SERVER (FCTN → ABORT ALL). Do not resume it, or it repeats the same move.
3. Move the robot up by hand (hand guiding), away from the object.
4. Start PC_SERVER from the beginning, then press **Reset** at the bottom of the GUI's right column.

| Alarm | Meaning | What to do |
|---|---|---|
| SYST-320 | the robot touched something and stopped | check nothing is stuck, RESET, run PC_SERVER again |
| MOTN-018 | position not reachable | move the target back or take a new photo |
| MOTN-017 | a joint would pass its limit | RESET, turn the wrist back by hand (J6), retry |
| MOTN-023 | near a singularity (wrist straight) | RESET, move the robot a little by hand |
| SRVO-001 / -002 | E-stop pressed | release it, RESET |
| SYST-325 / -348 | weight does not match the payload | re-identify the payload, apply to DCS |

If the camera was hit, check the calibration ([section 7](#7-camera-calibration-and-measured-values)) before going on.

## 6. Using the GUI from other devices

The GUI listens **only on the computer that runs it** (the one with the robot cable and the camera, here called the
**robot PC**). So `http://<robot-pc-ip>:8800` from another device **does not work**, on purpose: nobody on the
network can open it and move the robot. There are two ways to work from another device, without changing code.

### 6.1 Option A: make the other device the robot PC

Install everything on it ([section 4](#4-install-everything-from-scratch)), plug the **robot Ethernet cable** and
the **camera USB cable** into it, start the camera helper and the GUI there. Only one computer at a time can own
the camera and drive the robot: stop the helper on the old one or unplug the camera from it.

### 6.2 Option B: view the robot PC's GUI through an SSH tunnel

The robot PC keeps running the helper and the GUI; your laptop or tablet only shows the page. The tunnel is
encrypted and needs a login on the robot PC.

```mermaid
flowchart LR
    L["Your laptop<br/>browser: http://localhost:8800"] -- "SSH tunnel<br/>(encrypted, needs a login)" --> M["Robot PC<br/>gui/app.py on 127.0.0.1:8800"]
    M -- Ethernet --> R["Robot"]
    M -- USB --> C["Camera"]
```

**Once, on the robot PC: turn on its SSH server.**

| Robot PC | How |
|---|---|
| macOS | *System Settings → General → Sharing →* **Remote Login** on (allow your user) |
| Linux | `sudo apt install -y openssh-server && sudo systemctl enable --now ssh` |
| Windows | *Settings → System → Optional features → Add a feature →* **OpenSSH Server**; then in an admin PowerShell: `Start-Service sshd; Set-Service sshd -StartupType Automatic` |

Note its address on the lab network (not the robot cable): macOS *System Settings → Network → Details*, Linux
`ip addr`, Windows `ipconfig`. For example `192.168.1.50`.

**Each time, on your device:**

| Device | What to do (keep it open while you work) |
|---|---|
| macOS / Linux / Windows 10–11 | in a terminal / PowerShell: `ssh -N -L 8800:127.0.0.1:8800 <user>@<robot-pc-ip>` |
| iPad / Android tablet | an SSH app with *local port forwarding*: local port 8800 → `127.0.0.1:8800` on the robot PC |

Type the password, then open **<http://localhost:8800>** on your device: it is the robot PC's GUI, live picture
included. Ctrl+C ends the tunnel. If port 8800 is taken on your device, use `-L 9800:127.0.0.1:8800` and open
`http://localhost:9800`.

**Rules when more than one screen is open:**

- Everyone sees the same GUI: **one** robot, **one** Dry run / Live switch. Agree who drives. The GUI runs one
  action at a time (the others get *busy: ...*).
- **Somebody must stay at the robot** with a hand on Pause or the E-stop. A remote Stop button depends on the
  network and is not an emergency stop.
- Never leave a remote session in Live with nobody at the robot.

## 7. Camera calibration and measured values

| What | Where it comes from | Stored in | Redo when |
|---|---|---|---|
| **Camera optics** | the camera itself | read live (`/info`) | never |
| **Camera on the wrist** (hand-eye) | the calibration routine below | `data/camera/handeye.json` | the camera was moved, remounted or bumped; new gripper or tool frame |
| **Measured poses and heights** | measured by hand with the robot and calipers | `robot/config.yaml` | the table, the objects or the gripper change |

### 7.1 Status: the camera is calibrated

The calibration was done on **2026-12-18** with the camera in its current (tilted, about 15°) mount: **mean error
0.15 mm** on the table holes (max 0.59 mm, 0.18 px), from 53 views, 172 holes and 8,223 sightings. It is in the
repository (`data/camera/handeye.json`), so a fresh clone works without calibrating, **as long as the camera has
not been moved on the wrist**.

![Calibration: predicted table holes in every view](docs/img/calibration.gif)

*Each frame is one of the 53 calibration views. The green rings are where the calibration predicts the table holes
should be, given the robot's pose. They sit on the real holes in every view.*

### 7.2 How the calibration works

It has two stages:

1. **Collect the views (robot moves).** The parts stay still on the table and the robot moves around them in small
   steps, following each part from frame to frame. Each view is saved with its colour picture, depth and robot pose
   in `data/camera/calib/`. A first fit from the part centres (`HandEye.fit()` in `gui/orbcam.py`) gives a
   calibration good to about 1.4 mm.
2. **Refit on the table holes (no motion).** `tools/refit_handeye_holes.py` finds the table holes in every saved
   picture. Each hole is a fixed point on the table (at `task.table_z`), so the camera-to-tool pose, the lens
   distortion (k1, k2) and every hole's X and Y are fitted together, minimising the pixel error of every hole in
   every view (`scipy.optimize.least_squares`). That brings the error down to 0.15 mm.

The small `shift` in `handeye.json` (−1.1, +2.0 mm) was measured afterwards by putting the jaws over a table hole.
It corrects what is left between the camera and the jaws.

```mermaid
flowchart LR
    A["home, parts still,<br/>gripper vertical"] --> B["move a little<br/>(at most 10 mm / 15 deg)"]
    B --> C["save view: colour + depth<br/>+ robot pose"]
    C --> E{"all moves done?"}
    E -- no --> B
    E -- yes --> F["first fit on part centres<br/>(~1.4 mm)"]
    F --> G["refit on table holes<br/>+ lens distortion (0.15 mm)"]
    G --> H["data/camera/handeye.json"]
```

### 7.3 How to redo it

The button was taken off the GUI once the calibration was good. The routine is still in the GUI server and is
started with one command.

**Before:**
- [ ] **Live**, PC_SERVER **running**, override low, nobody near the robot.
- [ ] Two or three dark parts (for example the task's base, ring and hexagon) **apart on the table**, fully in the
      picture and **not at its edge**. They **must not move** during the calibration.
- [ ] Robot at **home** (**Go home**): gripper **vertical** (W 180°, P 0°), at least **20 cm above the table**.
- [ ] Good, even light on the table: the holes must be clearly dark on the plate.

**Stage 1, collect the views** (in a second terminal on the robot PC, while the GUI runs):
```bash
curl -X POST http://localhost:8800/api/handeye -d '{}'
```
The robot makes about **50 small moves** around home (±30 mm in X and Y, up to 40 mm up, ±45° around the
vertical, two diagonal combinations; at most 10 mm or 15° at a time), a few minutes in all. The **Log** shows
`calibration: following 3 part(s)`, the progress, and at the end:
```
camera calibrated on <N> views: error mean <a> mm, max <b> mm; camera tilted <t> deg, at [<x>, <y>, <z>] mm from the tool point ...
```
The views are saved in `data/camera/calib/` and `data/camera/calib_frames.json`. If the robot stops halfway, the
GUI fits on what it has measured.

**Stage 2, refit on the table holes** (no robot motion):
```bash
.venv/bin/python tools/refit_handeye_holes.py
```
It writes `data/camera/handeye.json` (the stage-1 result is kept as `data/camera/handeye_parts.json`) and prints
the mean error. **Restart the GUI** to load it.

| Mean error | Meaning |
|---|---|
| below **0.5 mm** (stage 2) | good: **commit and push** `data/camera/handeye.json` so the next person gets it |
| above **2 mm** | the log says *WARNING: the calibration looks poor*: a part moved, the light changed, or a part was at the edge. Redo, do not commit |

| Message | Fix |
|---|---|
| *Switch off Dry run first* | switch to Live |
| *No Orbbec camera: is the camera service running?* | start the helper (4.8) |
| *Put the gripper vertical (W 180, P 0) first* / *Too low* | press Go home |
| *No part seen on the table* | parts in view, not at the edge, not touching |
| *Only N good views* | parts left the picture: put them nearer the centre |

**Check it:** after a photo the found X/Y of a part should match the robot's tool point placed by hand on the part's
centre (tablet, World, tool 1) within 1–2 mm. Repeated nudges in the same direction during tasks also point to a
calibration error: they are logged in `data/nudges.csv`.

### 7.4 General measured values in `robot/config.yaml`

| Value | What it is | How to measure |
|---|---|---|
| `orbcam.home_pose` | home: whole table in the picture, gripper vertical | jog there, check the picture, copy X Y Z W P R from the tablet |
| `task.table_z` | tool Z when the jaw tips touch the table (−166.9); also used by the calibration | gripper vertical and closed, jog down until the tips touch; ~5 places; mean of Z (tablet, World, tool 1) |
| `orbcam.heights` | object heights used to place them in 3D | calipers |
| `orbcam.refine` | re-centring over an object from close by: tolerance, tries, max correction | tuning |
| `work_x`, `work_y`, `work_z` | **safety box** | table area plus margin; `work_z` keeps the jaw tips ≥ 7 mm above the table |
| `pad_offset` | jaw centre vs tool point | fitted from runs |

---

# Part 2: The task already implemented: assembling base, ring and hexagon

## 8. What the task does

The robot assembles three parts lying apart on the table:

| Part | Height | Shape |
|---|---|---|
| **base** | 29.6 mm | round, with one flat side |
| **ring** | 20 mm | round, with two parallel flats; sits on the base and carries the thread |
| **hexagon** | 28.6 mm | nut; screws onto the ring's thread |

It **puts the ring on the base**, then **screws the hexagon onto the ring**, and checks the result with a photo.

### 8.1 Finding the parts

```mermaid
flowchart TB
    F["colour + depth of the same moment,<br/>robot standing still at home"] --> Y{"YOLO model<br/>(data/models/orb.pt)"}
    Y -- "boxes + class<br/>(base, ring, hex, base_ring, assembled)" --> D["centre of each part's top surface<br/>from the depth inside the box"]
    Y -- "nothing found" --> DO["depth only: raised blobs on the table,<br/>classified by height and shape"]
    D --> R["rotation from the straight edges<br/>(hexagon sides, ring/base flats): policy/orient.py"]
    DO --> R
    R --> XY["robot X, Y, angle (section 3.3)"]
    XY --> S["scene check: policy/scene.py"]
    S --> PL["plan the steps: policy/task.py"]
```

There is exactly one base, one ring and one hexagon, so only three situations make sense:

| Scene | What the camera sees | Next job |
|---|---|---|
| `separate` | base + ring + hexagon, apart | ring onto the base, then the hexagon |
| `base_ring` | base with the ring on it + hexagon | screw the hexagon on |
| `assembled` | one assembled part | nothing to do |
| `unclear` | anything else | the robot does not start: check the table |

The scene check can overrule YOLO, and marks extra objects as *ignored* (distractors).

### 8.2 The steps

For the `separate` scene (for `base_ring` it starts at step 4):

```mermaid
flowchart TB
    s1["1 · hover_ring: just above the ring, jaws open"] --> s2
    s2["2 · grasp_ring: down, close, lift, carry just above the base"] --> s3
    s3["3 · lower_ring: lower onto the base, open, lift"] --> s4
    s4["4 · hover_hex: just above the hexagon, jaws open"] --> s5
    s5["5 · grasp_hex: down, close, carry just above the ring"] --> s6
    s6["6 · screw: lower, let go onto the thread, grip again,<br/>turn 60 degrees at a time while going down"] --> s7
    s7["7 · photo_check_assembled: go home, photo must say 'assembled'"]
```

- **Gripper angle.** The jaws must close on flat faces: the part's angle plus `task.jaw_r0` (the tool R at which the
  jaws close along robot +X) give the tool R (`grip_r()` in `policy/task.py`).
- **Heights.** All Z values come from measured numbers in `robot/config.yaml`, section `task:`
  ([section 10](#10-task-settings)). If one is `null`, the task refuses to run in Live.
- **Re-centring.** When the gripper stops above a part, the camera looks again from 10 cm higher (whole part in
  view), fits the part's outline and corrects the **jaw rotation**. The position stays the one from the home photo,
  which is already accurate (`orbcam.refine`: `look_dz`, `use_xy: false`, `use_angle: true`, one look; corrections
  over 40 mm are not trusted). The close-ups are saved in `data/looks/`.

![Close-ups during a run](docs/img/closeups.jpg)
- **Screwing** (`task.screw`): step angle, descent per turn, turns at the same height to catch the thread, and a
  limit so the jaw tips never reach the ring top.
- **History.** Every run is saved in `data/runs/<date_time>/` (start photo, detections, targets, nudges, log) and
  shown on `http://localhost:8800/runs`.

## 9. How to perform the task, step by step

```mermaid
flowchart TB
    A["Parts on the table, apart,<br/>in the camera view"] --> B["PC_SERVER running,<br/>GUI in Dry run"]
    B --> C["Go home, Take a photo"]
    C --> D{"Task card says<br/>'3 parts apart · next: ring'?"}
    D -- no --> A
    D -- yes --> E["Dry run: Run the task,<br/>Next step through all steps,<br/>read the log"]
    E --> F["Switch to Live<br/>(hand on Pause / E-stop)"]
    F --> G["Run the task, step by step"]
    G --> H{"jaws centred on the part<br/>in the picture?"}
    H -- no --> I["nudge X / Y / R / Z"] --> H
    H -- yes --> J["Next step"]
    J --> K{"last step?"}
    K -- no --> H
    K -- yes --> L["photo check: 'Assembled · done'"]
```

1. **Prepare the robot and the GUI** ([section 5.1](#51-start-it)): PC_SERVER running, camera helper running, GUI
   open, **Dry run** on.
2. **Place the parts.** Put the **base, ring and hexagon** apart on the table (a few cm between them), all inside the
   picture at home, not at its edge. Remove other objects.
3. **Go home**, then **Take a photo**. The task card (area 5) should say **"7 steps, planned from the last photo"**
   and **Run the task: 3 parts apart · next: ring**; the parts are outlined on the picture.
   Anything else (for example *Unclear scene*): fix the table and take a new photo.
4. **Rehearse in Dry run.** Press **Run the task**, then **Next step** through all steps. Each step only writes
   `[dry run] ...` in the **Log**: check the X/Y/Z values look sensible.
5. **Switch to Live** and confirm. Keep a hand on Pause or the E-stop; override low.
6. **Run the task** with **Step by step** ticked (recommended). The robot does one step and waits. Before each
   **Next step**, look at the robot and at the picture: the jaws should be centred on the part's flat faces.
   If they are not, **nudge** the target with the pad (or the keyboard). The robot moves right away, and the
   correction is kept for the rest of that part. Step size: 1 mm · 2°, 2 mm · 4° or 5 mm · 10°.
7. **Watch the screwing** (step 6): a progress bar shows the turns; it stops by itself before the jaws reach the ring.
8. **Check.** The last step goes home and takes a photo: the task card must say **"Task finished ✓"** and the
   picture **"Assembled · done"**. If the photo sees something else, the task stops with an error: fix the parts by
   hand and start again from step 3.
9. **Reset for the next run.** Unscrew and separate the parts by hand, put them back apart, go to step 3.

Without **Step by step** the whole task runs without stopping (it asks for confirmation in Live). Use it only once
the task works reliably.

| Key | Action |
|---|---|
| **Esc** or **Space** | **STOP** |
| Arrows | nudge X / Y (↑ = Y+, toward the robot) |
| Page Up / Page Down | nudge Z up / down |
| Q / E | rotate R − / + |
| 1, 2, 5 | nudge step size |
| Enter | Next step |

**Pick one part by hand.** Choose a ring or a hexagon (in the list or on the picture) and press **Pick the ...**:
open, above, down, close, up; with *Go back afterwards* ticked it then goes home holding the part.

**If something goes wrong** during the task: **Stop** (or Esc), then [section 5.3](#53-when-the-robot-stops).

**Nudges** can be held down to repeat. **Saved corrections** (the card under the steps): *Save this run's corrections*
stores the average of this run's nudges per part, and they are applied at the start of every next run. With the
Orbbec they live in their own file, `data/corrections_orb.json` (the old `data/corrections.json` belongs to the
previous camera). *Clear* empties them.

## 10. Task settings

The `task:` section of `robot/config.yaml`. Measured once; each line has the date and method in a comment.

| Value | What it is | How to measure |
|---|---|---|
| `task.table_z` | tool Z when the jaw tips touch the table (−166.9) | see [7.4](#74-general-measured-values-in-robotconfigyaml) |
| `task.parts.<part>.height` | part height (ring 20, hex 28.6) | calipers |
| `task.parts.<part>.grip` | jaw tips height above the part bottom when gripping (ring 7, hex 21) | enough pad on the part, clear of what is below |
| `task.seat.<part>` | placed part's bottom above the table (ring 9.6, hex 23.4) | calipers on the stack |
| `task.jaw_r0` | tool R at which the jaws close along robot +X | jog R until the jaws close parallel to the table's X edge; fine-tune with the operator's R nudges |
| `task.r_home` | tool R of the vertical work pose | keeps J6 near the middle of its range |
| `task.place_clearance` | open this many mm above the seated position | |
| `task.screw` | screwing: step angle (−60°), thread pitch (6.7 mm), turns to catch the thread, descent per turn, limits | from the thread and trials; see the comments |
| `orbcam.heights` | heights of each part and of the stacks (base 29.6, base_ring 29.6, assembled 39.4) | calipers |

Restart the GUI after changing the file.

## 11. Improving the part detection (re-training YOLO)

`data/models/orb.pt` is the model in use. It is YOLO11s trained on **50 labelled Orbbec photos** of this table (42
for training, 8 for validation). On its validation photos it finds every part (precision 0.98, recall 0.97, mAP50
1.0). Retrain it when the parts, the table or the light change, or when it starts missing parts:

![The detector on nine different layouts](docs/img/detections.jpg)

1. **Collect**: **Take a photo** many times with the parts in different places and rotations, in all three scenes
   (apart, base + ring, assembled), and with some unrelated objects. Photos go to `data/orbsnaps/`.
2. **Label**: with the GUI running open <http://localhost:8800/label>. It shows the photos of `data/orbsnaps/`
   (the `orbbec` set, the default in `policy/labels.py`). Draw a box per part with its class
   (base, ring, hex, base_ring, assembled; do not label other objects). Labels are saved in `data/labels_orb/`
   (in git). *Export* writes a YOLO dataset to `data/yolo_orb/`.
3. **Train**: `.venv/bin/python policy/train_parts.py orb` → `data/models/orb.pt` (starts from `yolo11s.pt`,
   120 epochs). On Linux/Windows first change `device="mps"` in `policy/train_parts.py` to `0` (NVIDIA) or `"cpu"`
   (slow). Keep a copy of the old `orb.pt` to compare.
4. **Use**: restart the GUI with `--model data/models/orb.pt`, check it on a few photos and runs, then commit and
   push `data/models/orb.pt`.

The photos themselves (`data/orbsnaps/`) are not in git (they are large); only the labels are. To retrain from the
same photos, copy `data/orbsnaps/` from the robot PC.

---

# Reference

## 12. Troubleshooting

**Camera**

| Symptom | Fix |
|---|---|
| Log: *Orbbec helper not answering* | `curl -s http://127.0.0.1:8805/info`; start the helper (4.8); macOS log `/tmp/orbbec_server.log`, Linux `journalctl -u made-orbbec` |
| `/info` answers but `err` set / `fps` 0 | close OrbbecViewer and `orbbec_view.py`; replug the cable (the helper retries every 2 s) |
| *No Orbbec camera found* | other cable / USB 3 port; check in OrbbecViewer |
| macOS: no camera without sudo | normal: use `sudo -E` (the service already runs as root) |
| Linux: works only with sudo | udev rules (4.4) |
| OrbbecViewer: *device busy* | stop the helper first |
| *Camera moving: go home to see the parts* | Go home (gripper vertical); check `data/camera/handeye.json` exists |
| Log: *Orbbec camera not calibrated yet* | `data/camera/handeye.json` missing: `git pull`, or calibrate (7.3) |
| A `Log/` folder appears | the Orbbec SDK's own log; ignored by git |

**Robot link**

| Symptom | Fix |
|---|---|
| Chip **Not reachable** | `ping 10.250.3.25`; adapter at `10.250.3.20/24`; `local_ip` in the config = your address or empty |
| *The robot is still busy with the last command, or PC_SERVER is not running* | start PC_SERVER; if it is running and idle, press **Reset** |
| Commands time out | PC_SERVER paused/stopped by an alarm: read it in *Where it is*, then 5.3 |
| *The robot did not confirm the stop* | use the E-stop; on a new controller allow HOLD/PAUSE/ABORT over HTTP (4.9) |
| *X=... is outside the work box* | the target is outside the work area or the calibration is wrong; do **not** widen the box |

**Task**

| Symptom | Fix |
|---|---|
| Scene **unclear** | move parts apart, remove other objects, new photo |
| Parts off by a few mm | check the calibration (7.3); check `orbcam.heights` |
| *Measure first ...* | a `task:` value is `null`: measure it (section 10) |
| *PC_SERVER needs command 6* | add command 6 (4.9), `joint_cmd: true` |
| *after the step the camera sees 'X', expected 'Y'* | fix the table by hand, new photo, start again |
| YOLO finds nothing but parts still appear | depth-only fallback: works; re-train for better results (section 11) |
| GUI: `FileNotFoundError ... calib_wide.json` | `data/calib_wide/calib_wide.json` missing: `git pull` / re-clone |
| GUI: `Address already in use` | a GUI is already running; or `--port 8801` |

## 13. File map

| File | What it does |
|---|---|
| `gui/app.py` | GUI web server: status, actions, vision, camera calibration (`/api/handeye`), task runner, run history, labelling |
| `gui/index.html` | the page (English and Italian texts at the top of its script) |
| `gui/orbcam.py` | camera client, hand-eye maths (`HandEye`), table plane, depth object finder |
| `gui/static/robot3d.js`, `gui/static/crx10ia/*.stl` | 3D robot in *Where it is* |
| `gui/label.html`, `policy/labels.py` | labelling page `/label` |
| `gui/runs.html` | run history page `/runs` |
| `robot/config.yaml` | **every setting and measured value** |
| `robot/fanuc_cmd.py` | robot commands: moves, gripper, home, stop, pick/place, screw; work-box check |
| `robot/fanuc_snap.py` | read-only HTTP to the controller |
| `robot/fanuc_send.py` | writes numeric registers |
| `robot/PC_SERVER.md`, `robot/PC_SERVER_cmd6.md` | the program on the controller |
| `robot/backup/httpkcl_original.va` | controller's original list of HTTP-refused commands |
| `policy/detect.py` | YOLO wrapper and the old blob detector |
| `policy/orient.py` | part rotation from its straight edges |
| `policy/scene.py` | which of the 3 scenes the detections make (task) |
| `policy/task.py` | the assembly steps and their geometry (task) |
| `policy/train_parts.py` | YOLO training |
| `tools/orbbec_server.py` | camera helper (port 8805) |
| `tools/install_camera_service.sh` | macOS: helper as a system service |
| `tools/refit_handeye_holes.py` | camera calibration, stage 2: refit on the table holes (7.3) |
| `tools/orbbec_grab.py`, `orbbec_view.py`, `orbbec_viewer.sh` | camera test, live viewer, OrbbecViewer shortcut (macOS) |
| `tools/extcam_*`, `wrist_calibrate.py`, `look_calibrate.py`, `robot/calib.py` | older cameras (history) |
| `policy/run_detection.py`, `claude_vlm.py`, `llm_shim/`, `third_party/Atlas` | first version, offline tracking (history) |
| `yolo11n.pt`, `yolo11s.pt` | YOLO start weights for training |
| `docs/img/` | pictures in this README, made from the project's own photos, runs and calibration data |

Written while working (under `data/`, not in git): `orbsnaps/` (photos from **Take a photo**: colour, depth `.npy`,
pose `.json`), `looks/` (close-ups while re-centring), `runs/` (task runs and training runs), `nudges.csv`,
`camera/calib/` and `camera/calib_frames.json` (calibration frames), `orbbec/` (frames from the camera test tools).

## 14. Open points and project history

**Open points for the next person**

- **Run the task many times** and look at `data/nudges.csv` for a constant offset; add more labelled photos
  (section 11) where the detector hesitates.
- `requirements.txt` lists only the basic packages; also install `ultralytics scipy pyorbbecsdk2` (4.3).
- The GUI still loads the old iRVision calibration (`data/calib_wide/calib_wide.json`) at start, and **clicking a
  point on the picture** converts it with that old calibration: with the Orbbec, choose found objects, not clicked
  points.
- **Last photo** and PC_SERVER command 5 (snap) belong to the removed iRVision camera.
- `policy/train_parts.py` is written for the Mac GPU (`device="mps"`).
- Settings of the older cameras (`snap_pose`, `parallax`, `look`, `extcam.view_joints`, ...) are still in
  `robot/config.yaml`; with `extcam.mode: orbbec` they are not used.
- The older photo datasets (~400 MB) are not in git.

**History** (why some old files exist)

1. **First version**: the FANUC iRVision camera took pictures at a fixed snap pose; `robot/fanuc_snap.py`
   downloaded them and **Atlas** ([github.com/ch3ryllam/Atlas](https://github.com/ch3ryllam/Atlas), an offline object
   tracker that needs an NVIDIA GPU, as the `third_party/Atlas` submodule) was run on them by
   `policy/run_detection.py`. Its language-model step was redirected from OpenAI to the Claude Code CLI
   (`policy/claude_vlm.py`, `policy/llm_shim/`).
2. **PC_SERVER and the GUI**: the computer started commanding the robot through registers; YOLO replaced Atlas.
3. **USB cameras**: one fixed above the table, then one on the wrist, both calibrated on the table's holes.
4. **Now (December 2026)**: the **Orbbec Gemini 305** 3D camera on the wrist: positions come from depth and the
   table plane, so part height and camera tilt no longer cause errors.
