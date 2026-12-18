# made-cobot

A FANUC **CRX-10iA** cobot (R-30iB Mini Plus controller, Schunk EGP-C gripper) that **sees three parts on the
table with a 3D camera on its wrist and assembles them**: it puts the ring on the base, then screws the hexagon
onto the ring. You drive it from a web page (the GUI) on your own computer, which is connected to the robot by an
Ethernet cable and to the camera by USB.

![The camera on the wrist looks straight down on the table: the hexagon, the base and the ring](docs/img/camera_colour.jpg)

**This README is the whole guide.** It assumes you start with **nothing but this repository, the robot and the
camera**: a fresh computer (macOS, Linux or Windows) on which you install everything yourself. Read it top to
bottom the first time.

## Contents

1. [Safety](#1-safety)
2. [How it works](#2-how-it-works)
3. [Install everything from scratch](#3-install-everything-from-scratch)
4. [Using the GUI](#4-using-the-gui)
5. [Using the GUI from other devices](#5-using-the-gui-from-other-devices)
6. [Calibration](#6-calibration)
7. [Troubleshooting](#7-troubleshooting)
8. [Re-training the part detector (YOLO)](#8-re-training-the-part-detector-yolo)
9. [File map](#9-file-map)
10. [Open points and project history](#10-open-points-and-project-history)

---

## 1. Safety

- The GUI starts in **Dry run**: nothing is sent to the robot, the commands are only written in the log.
- In **Live** the robot moves. Somebody stays at the robot with a hand on **Pause or the E-stop**.
- The **Stop** button in the GUI (or Esc / Space) is a software stop over the network. It is **not** an emergency stop.
- Every target is checked against a work box (`work_x`, `work_y`, `work_z` in `robot/config.yaml`) before it is
  sent. Never widen the box to make a move "go through".
- Speeds are fixed inside the robot program (joint 20 %, linear 100 mm/s) and scaled again by the tablet override:
  the computer cannot make the robot go faster than that. Start with a low override (10–30 %).

---

## 2. How it works

### 2.1 The hardware

| Piece | Model | Connected to |
|---|---|---|
| Robot arm | FANUC CRX-10iA (collaborative, 6 joints) | its controller |
| Controller | FANUC R-30iB Mini Plus, with the tablet teach pendant | your computer by Ethernet, controller port **CD38A**, robot IP `10.250.3.25` |
| Gripper | Schunk EGP-C, two parallel jaws | the controller (opened and closed by the robot program) |
| Camera | **Orbbec Gemini 305** 3D camera (colour + depth), on the wrist, looking down | your computer by **USB 3** |
| Computer | yours: macOS (Apple Silicon), Linux or Windows | robot (Ethernet, a USB-Ethernet adapter is fine) and camera (USB) |
| Parts | a **base** (29.6 mm high), a **ring** (20 mm) and a **hexagon** nut (28.6 mm) that screws onto the ring | on the perforated table |

![The same moment in the depth view: colours show the height above the table](docs/img/camera_depth.jpg)

*Above: the picture at the top of this page as seen by the depth sensor, coloured by height above the table
(dark blue = table, warm = raised). The three parts stand out; the gripper (red, bottom) is much closer to the camera.*

### 2.2 The programs

There are **three programs**: two on your computer, one on the robot controller.

```mermaid
flowchart TB
    subgraph PC["Your computer"]
        direction TB
        H["<b>Camera helper</b><br/>tools/orbbec_server.py<br/>owns the camera, keeps the latest<br/>colour + depth frame<br/>http://127.0.0.1:8805"]
        G["<b>GUI server</b><br/>gui/app.py<br/>detection, calibration, task logic,<br/>sends robot commands<br/>http://localhost:8800"]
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
   administrator rights, so it runs with `sudo`). It keeps the latest colour frame and depth frame, **aligned pixel
   by pixel**, and serves them on `http://127.0.0.1:8805` (`/colour.jpg`, `/depth.png`, `/pair.npz`, `/info`).
   Only one program can use the camera at a time: that is why the GUI does not open the camera itself.
   You install it as a service so it starts with the computer ([step 3.8](#38-start-the-camera-helper)).
2. **GUI server** (`gui/app.py`). A Python web server on `http://localhost:8800`. It reads the frames from the
   helper, finds the parts, turns pixels into robot millimetres, plans the assembly and sends the robot commands.
   It listens **only on the computer it runs on** (127.0.0.1), on purpose: nobody else on the network can open it
   and move the robot. To use it from another device see [section 5](#5-using-the-gui-from-other-devices).
3. **PC_SERVER** on the controller (`robot/PC_SERVER.md`). FANUC robots only move while a program runs on the
   controller, and this controller has no remote-motion option. So one small, generic program was written on the
   tablet. It knows nothing about parts or tasks: it waits for a command number, executes it, waits again.
   All the intelligence is on the computer. It lives on the controller, so it is already there for you
   (check in [step 3.9](#39-the-robot-program-pc_server)).

### 2.3 How the computer talks to the robot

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
refused while the previous one is still running.

### 2.4 From pixels to robot millimetres

The camera moves with the arm, so a pixel means a different place on the table every time the robot moves.
Three things together turn a pixel into robot X/Y:

1. **The camera's optics** (focal length, image centre): reported by the camera itself (`/info`).
2. **Where the camera sits on the wrist** (the *hand-eye* calibration): a 4×4 transform from camera to tool,
   in `data/camera/handeye.json` (path set by `orbcam.handeye` in `robot/config.yaml`). It is measured with the
   **Camera calibration** button ([section 6](#6-calibration)).
3. **Where the robot is** when the frame was taken, read from the controller. Only frames taken while the arm
   stands still are used.

```mermaid
flowchart LR
    A["pixel (u, v)<br/>centre of the part's top"] --> B["ray from the camera<br/>(optics)"]
    B --> C["meets the table plane,<br/>raised by the part height"]
    C --> D["camera to tool<br/>(handeye.json)"]
    D --> E["tool to world<br/>(robot pose X Y Z W P R)"]
    E --> F["robot X, Y in mm"]
```

A single depth reading is noisy, so the table is fitted as a **plane** on thousands of depth pixels (RANSAC,
`table_plane()` in `gui/orbcam.py`), which is very steady. The part's centre is found on its top surface in the
depth image, and its measured height (`orbcam.heights` in the config) says how far above the plane that top is.

### 2.5 Finding the parts

When the gripper is vertical (W ≈ 180°, P ≈ 0°) and the camera is calibrated, the GUI analyses a frame every
2 seconds (when no other action runs). **Take a photo** does it on demand.

```mermaid
flowchart TB
    F["colour + depth of the same moment,<br/>robot standing still"] --> Y{"YOLO model<br/>(data/models/wrist.pt)"}
    Y -- "boxes + class<br/>(base, ring, hex, base_ring, assembled)" --> D["centre of each part's top surface<br/>from the depth inside the box"]
    Y -- "nothing found" --> DO["depth only: raised blobs on the table,<br/>classified by height and shape"]
    D --> R["rotation from the straight edges<br/>(hexagon sides, ring/base flats): policy/orient.py"]
    DO --> R
    R --> XY["robot X, Y, angle (2.4)"]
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

### 2.6 The assembly task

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

- **Gripper angle.** The jaws must close on flat faces: the part's angle plus `task.jaw_r0` (the tool R at which
  the jaws close along robot +X) give the tool R (`grip_r()` in `policy/task.py`).
- **Heights.** All Z values come from measured numbers in `robot/config.yaml`, section `task:` (table height,
  part heights, grip heights, seat heights). If one is `null`, the task refuses to run in Live.
- **Re-centring.** When the gripper stops just above a part, the camera measures it again from close by and the
  robot moves over it (`orbcam.refine`: up to 3 tries, corrections over 20 mm are not trusted).
- **Step by step** (default). The task waits for **Next step** before every step. While it waits you can
  **nudge** the target; the robot moves right away and the correction is kept for the rest of that part.
  Every nudge is also written to `data/nudges.csv`.
- **Screwing** (`task.screw`): step angle, descent per turn, turns at the same height to catch the thread, and a
  limit so the jaw tips never reach the ring top.
- **History.** Every run is saved in `data/runs/<date_time>/` (start photo, detections, targets, nudges, log)
  and shown on `http://localhost:8800/runs`.

### 2.7 Where everything is configured

Everything measured or tuned is in **`robot/config.yaml`**, most lines with a comment and a date:

| Section | What |
|---|---|
| `robot_ip`, `local_ip`, `timeout_s` | network |
| `work_x`, `work_y`, `work_z` | the safety box |
| `pick_wpr`, `pick_z`, `approach_mm`, `pad_offset` | gripper geometry |
| `joint_cmd`, `work_joints`, `vertical_wp` | PC_SERVER command 6 and the vertical work pose |
| `task:` | measured heights of the table and the parts, screwing parameters |
| `extcam:` | which camera is used (`mode: orbbec`) |
| `orbcam:` | 3D camera: helper URL, calibration file, **home pose**, part heights, re-centring |
| `snap_pose`, `parallax`, `look:` | older cameras: kept for history, not used with `mode: orbbec` |

The GUI reads this file at start: **restart the GUI after you change it**.

---

## 3. Install everything from scratch

You start with: the **robot** in the lab (PC_SERVER is stored on its controller), the **Orbbec Gemini 305** on
its wrist, and **this repository**. You install everything below on **your own computer**. Do the steps in order.

| Step | macOS | Linux (Ubuntu 22.04 / 24.04) | Windows 10 / 11 |
|---|---|---|---|
| [3.1 Git and Python](#31-git-and-python) | Xcode tools + Homebrew | `apt` | python.org + Git for Windows |
| [3.2 Get the code](#32-get-the-code) | same | same | same |
| [3.3 Python packages](#33-python-environment-and-packages) | `.venv/bin/...` | `.venv/bin/...` | `.venv\Scripts\...` |
| [3.4 Camera driver](#34-orbbec-camera-driver) | none, needs `sudo` | udev rules | none (+ optional script) |
| [3.5 Camera viewer](#35-orbbec-viewer) | OrbbecViewer macOS | OrbbecViewer Linux | OrbbecViewer Windows |
| [3.6 Data files](#36-the-data-files) | in the repo | in the repo | in the repo |
| [3.7 Network](#37-network-to-the-robot) | fixed IP | fixed IP | fixed IP |
| [3.8 Camera helper](#38-start-the-camera-helper) | launchd script | systemd unit | Task Scheduler |
| [3.9 Robot program](#39-the-robot-program-pc_server) | check on the tablet | | |
| [3.10 First start](#310-first-start-and-checklist) | | | |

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

### 3.1 Git and Python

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

### 3.2 Get the code

```bash
git clone --recurse-submodules https://github.com/filipporossetti/made-cobot.git
cd made-cobot
```

`--recurse-submodules` also downloads `third_party/Atlas` (an old offline tracker, see
[section 10](#10-open-points-and-project-history)). The GUI does not need it.

The commands below assume the folder is `~/made-cobot` (macOS/Linux) or `C:\Users\<you>\made-cobot` (Windows).

### 3.3 Python environment and packages

Create a **virtual environment named `.venv` inside the project folder** (the scripts and the camera service
expect exactly that name). `requirements.txt` has only the basic packages: also install **ultralytics** (YOLO),
**scipy** (calibration fit) and **pyorbbecsdk2** (camera SDK).

**macOS / Linux:**
```bash
cd ~/made-cobot
python3.13 -m venv .venv          # Linux: python3 -m venv .venv
.venv/bin/pip install --upgrade pip
.venv/bin/pip install -r requirements.txt ultralytics scipy pyorbbecsdk2
.venv/bin/python -c "import cv2, numpy, scipy, yaml, requests, PIL, ultralytics, pyorbbecsdk; print('all good')"
```

**Windows (PowerShell):**
```powershell
cd $HOME\made-cobot
py -3.13 -m venv .venv
.venv\Scripts\python -m pip install --upgrade pip
.venv\Scripts\pip install -r requirements.txt ultralytics scipy pyorbbecsdk2
.venv\Scripts\python -c "import cv2, numpy, scipy, yaml, requests, PIL, ultralytics, pyorbbecsdk; print('all good')"
```

Notes: the pip package is called `pyorbbecsdk2` but you `import pyorbbecsdk`. `ultralytics` pulls in PyTorch
(about 1 GB), so the first install takes a while.

### 3.4 Orbbec camera driver

The Orbbec SDK that talks to the camera is **inside `pyorbbecsdk2`** (step 3.3): there is no separate driver to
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

### 3.5 Orbbec Viewer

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

> **Only one program can use the camera.** Stop the camera helper (step 3.8) before you open OrbbecViewer, and
> start it again when you close the viewer.

This repo also has a small viewer: colour and depth side by side, distance in mm under the mouse:
```bash
sudo -E .venv/bin/python tools/orbbec_view.py      # Linux/Windows: without "sudo -E". Keys: q close, s save
```

### 3.6 The data files

`data/` holds photos, datasets and training runs (about 1 GB) and is **not in git**, except the few files a
fresh install needs. They come with the clone:

| File | What | If it is missing |
|---|---|---|
| `data/calib_wide/calib_wide.json` | old camera calibration, loaded at GUI start | the GUI does not start |
| `data/models/wrist.pt` | the YOLO model for the parts (`--model`) | parts are found from depth only |
| `data/camera/handeye.json` | camera calibration (camera position on the wrist) | the GUI asks you to calibrate ([section 6](#6-calibration)) |
| `data/labels_wrist/` | YOLO labels of the training photos | only needed to re-train |

Everything else under `data/` (`runs/`, `orbsnaps/`, `nudges.csv`, ...) is created by the GUI as you work.

> `handeye.json` belongs to the **camera mount**, not to the computer: it is valid on any computer as long as the
> camera has not been moved on the wrist. If it was moved or bumped, calibrate again.

### 3.7 Network to the robot

The controller is at **`10.250.3.25`** on its Ethernet port **CD38A**. Connect your computer to it with a cable
(a USB-Ethernet adapter is fine) and give that adapter the **fixed address `10.250.3.20`**: it is the address
written in `robot/config.yaml` (`local_ip`), so nothing else needs changing.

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

If you must use another address, change `local_ip` in `robot/config.yaml` to it (or leave `local_ip` empty when
the computer has only one way to `10.250.3.x`). `local_ip` forces the robot traffic out of that adapter; an
address your computer does not have makes every robot request fail.

### 3.8 Start the camera helper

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
<http://127.0.0.1:8805/colour.jpg> in a browser shows the latest picture. Stop the test with Ctrl+C, then install
it as a **service**, so it starts by itself with the computer and restarts if it stops.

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

**Linux (systemd):** create `/etc/systemd/system/made-orbbec.service` (replace `/home/you/made-cobot` and `you`):
```ini
[Unit]
Description=MADE cobot - Orbbec camera helper
After=network.target

[Service]
User=you
WorkingDirectory=/home/you/made-cobot
ExecStart=/home/you/made-cobot/.venv/bin/python tools/orbbec_server.py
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
`cd $HOME\made-cobot; .venv\Scripts\python tools\orbbec_server.py`. To start it automatically:
*Task Scheduler → Create Task*: trigger **At log on**; action **Start a program**,
program `C:\Users\<you>\made-cobot\.venv\Scripts\pythonw.exe`, arguments `tools\orbbec_server.py`,
*Start in* `C:\Users\<you>\made-cobot`; in *Settings* tick "If the task fails, restart every 1 minute".

### 3.9 The robot program PC_SERVER

PC_SERVER is stored **on the controller**, so normally it is already there. Check on the tablet: *Select* (program
list) shows **PC_SERVER**. Only on a new or reset controller, set it up again:

1. Create the TP program **PC_SERVER** and type it as listed in [`robot/PC_SERVER.md`](robot/PC_SERVER.md).
2. Add **command 6** as in [`robot/PC_SERVER_cmd6.md`](robot/PC_SERVER_cmd6.md); keep `joint_cmd: true` in
   `robot/config.yaml`.
3. It uses registers `R[30..37]`, `PR[30]`, `PR[31]`: check nothing else uses them.
4. For the GUI **Stop** button the controller must accept `HOLD`, `PAUSE` and `ABORT` over HTTP. On this robot
   they were removed from the list of refused commands (`$HTTPKCL.CMDS[3,9,10]`, 2026-12-12; the original list is
   in `robot/backup/httpkcl_original.va`). `RUN`, `MOVE`, `CONTINUE` stay refused: the network can stop the robot
   but cannot start a program.
5. Tool frame 1 = the gripper (tool point at the jaw tips), User frame 0 = World.

### 3.10 First start and checklist

```bash
cd ~/made-cobot
.venv/bin/python gui/app.py --model data/models/wrist.pt
# -> "GUI on http://localhost:8800  (DRY RUN)"
```
(Windows: `.venv\Scripts\python gui\app.py --model data\models\wrist.pt`.) Open <http://localhost:8800>:

- [ ] header chip **Connected** (green): the robot answers over Ethernet
- [ ] live camera picture in the big panel: the helper works
- [ ] **PC_SERVER** chip shows RUNNING once you start it on the tablet
- [ ] switch on **Dry run**; press **Go home**; the **Log** shows `[dry run] home: X=... Y=... Z=...`
- [ ] if the log says *Orbbec camera not calibrated yet*, do [section 6](#6-calibration)

| Option | Meaning |
|---|---|
| `--model PATH` | YOLO model (`data/models/wrist.pt`). Without it a simple dark-blob detector is used |
| `--port N` | another port (default 8800) |
| environment `NO_EXTCAM=1` | start without any camera (only to test the page and the robot link) |

**Differences between systems** (the code is the same):

| Topic | macOS | Linux | Windows |
|---|---|---|---|
| Camera programs need admin | yes, `sudo -E` | no, after the udev rules | no |
| Camera helper service | `tools/install_camera_service.sh` | systemd unit | Task Scheduler |
| YOLO training (`policy/train_parts.py`) | Apple GPU (`device="mps"`) | change to `device=0` (NVIDIA) or `"cpu"` | same as Linux |
| Paths in commands | `/` | `/` | `\` |

---

## 4. Using the GUI

### 4.1 Start it

1. **Robot**: controller on, tablet in **AUTO**, no alarms. Select **PC_SERVER**, *Go To Beginning* (FCTN →
   ABORT ALL first if another program is paused), **Run**. Override low (10–30 %) at first.
2. **Camera helper**: running as a service (step 3.8). Check: `curl -s http://127.0.0.1:8805/info` shows `"fps": 30`.
3. **GUI**: `.venv/bin/python gui/app.py --model data/models/wrist.pt` and open <http://localhost:8800>
   (Chrome, Safari, Firefox, Edge). Keep that terminal open: closing it (or Ctrl+C) stops the GUI.

**IT | EN** switches the page to Italian (also `http://localhost:8800/?lang=it`); **Contrast** gives a
high-contrast version.

### 4.2 The screen

![The GUI, with every area numbered](docs/img/gui_annotated.png)

*Taken during a camera calibration: the robot was moving, so most buttons are greyed out and the chips show
"GUI server stopped" (the page was waiting for the busy server) and "Not at home".*

| # | Area | What it does |
|---|---|---|
| **1** | **Status chips** | **Connected / Not reachable**: the robot answers over Ethernet. **At home / Not at home**: the arm is at the home pose (camera straight down on the whole table). **PC_SERVER**: RUNNING / PAUSED / ABORTED. "GUI server stopped" = the page lost contact with `gui/app.py` (stopped or busy) |
| **2** | **Dry run / Live** | **Dry run** (at start): commands only go to the log. **Live**: commands move the robot; asks for confirmation; a red banner reminds you to keep a hand on Pause or the E-stop |
| **3** | **Camera picture** | live colour picture; the inset (bottom left) is the depth view, click it to swap. Parts are outlined with their names, the next step's jaw positions are drawn. Yellow chip *Camera moving: go home to see the parts* = gripper not vertical or camera not calibrated |
| **4** | **Target** | zoom on the chosen part, its robot **X, Y** (mm) and **R** (deg), tags such as *In the work area*; the other parts in a table (click one to choose it) |
| **5** | **Assembly task** | scene, planned steps, **Run the task**, **Next step**, the nudge pad, saved corrections, **Step by step** checkbox |
| **6** | **Stop** | stops now (also **Esc** / **Space**): HOLD then ABORT ALL, so the move cannot be resumed by mistake. Software stop, **not an emergency stop** |
| **7** | **Take a photo** | goes home if needed, finds the parts, keeps the frame in `data/orbsnaps/`, plans the task |
| **8** | **Depth view** / **Camera calibration** | swap the big picture to the height map / calibrate the camera ([section 6](#6-calibration), the robot moves) |
| **9** | **Gripper** / **Move** | **Open**, **Close**; **Go home** (lifts straight up first if the gripper is low) |
| **10** | **Where it is** | 3D model of the robot, joint angles, turn counters, and the **active alarms explained in plain words with what to do** |
| **11** | **Runs** / **Last photo** / **Log** | run history (`/runs`) / last picture of the old iRVision camera (not used) / what the GUI did and every command sent |

Below area 10 (scroll down) is **Reset**: after a stop, a collision or an error it ends the sequence in the GUI
and clears the pending command (`R[31] = 0`). It does not move the robot.

### 4.3 A normal session: assembling the three parts

```mermaid
flowchart TB
    A["Parts on the table, apart,<br/>in the camera view"] --> B["PC_SERVER running,<br/>GUI in Dry run"]
    B --> C["Go home, Take a photo"]
    C --> D{"Scene says<br/>'3 parts apart · next: ring'?"}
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

1. Put the **base, ring and hexagon** apart on the table, all in view at home, not touching.
2. **Go home**, then **Take a photo**. The picture should say **"3 parts apart · next: ring"** and the task card
   lists the steps.
3. **Dry run first**: **Run the task** and step through. Each step writes `[dry run] ...` in the log: check the
   positions make sense. (In Dry run, unmeasured values are replaced by placeholders.)
4. Switch to **Live**, hand on Pause or the E-stop.
5. **Run the task**. With **Step by step** ticked (recommended) the robot does one step and waits:
   look at the picture: the drawn jaws should sit on the part's flat faces. If not, **nudge** with the pad or the
   keyboard (step 1 mm · 2°, 2 mm · 4° or 5 mm · 10°). Then **Next step** (or **Enter**).
6. The last step goes home and takes a photo: it must say **"Assembled · done"**.

Without **Step by step** the whole task runs without stopping (it asks for confirmation in Live).

| Key | Action |
|---|---|
| **Esc** or **Space** | **STOP** |
| Arrows | nudge X / Y (↑ = Y+, toward the robot) |
| Page Up / Page Down | nudge Z up / down |
| Q / E | rotate R − / + |
| 1, 2, 5 | nudge step size |
| Enter | Next step |

**Pick one part by hand:** choose a ring or a hexagon (list or picture), press **Pick the ...**: open, above,
down, close, up; with *Go back afterwards* ticked it then goes home holding it.

**Saved corrections** (`data/corrections.json`) were made for the old camera and are **not applied** with the
Orbbec; the card is kept for reference.

### 4.4 When it stops

After a stop, a collision or an alarm the right column shows **"It stopped. To start again:"**:

1. On the tablet press **RESET**.
2. **Abort** PC_SERVER (FCTN → ABORT ALL). Do not resume it, or it repeats the same move.
3. Move the robot up by hand (hand guiding), away from the part.
4. Start PC_SERVER from the beginning, then press **Reset** at the bottom of the GUI's right column.

| Alarm | Meaning | What to do |
|---|---|---|
| SYST-320 | the robot touched something and stopped | check nothing is stuck, RESET, run PC_SERVER again |
| MOTN-018 | position not reachable | nudge back or take a new photo |
| MOTN-017 | a joint would pass its limit | RESET, turn the wrist back by hand (J6), retry |
| MOTN-023 | near a singularity (wrist straight) | RESET, move the robot a little by hand |
| SRVO-001 / -002 | E-stop pressed | release it, RESET |
| SYST-325 / -348 | weight does not match the payload | re-identify the payload, apply to DCS |

If the camera was hit, check the calibration before going on.

---

## 5. Using the GUI from other devices

The GUI listens **only on the computer that runs it** (the one with the robot cable and the camera, here called
the **robot PC**). So `http://<robot-pc-ip>:8800` from another device **does not work**, on purpose: nobody on the
network can open it and move the robot. There are two ways to work from another device, without changing code.

### 5.1 Option A: make the other device the robot PC

Install everything on it ([section 3](#3-install-everything-from-scratch)), plug the **robot Ethernet cable** and
the **camera USB cable** into it, start the camera helper and the GUI there. Only one computer at a time can own
the camera and drive the robot: stop the helper on the old one or unplug the camera from it.

### 5.2 Option B: view the robot PC's GUI through an SSH tunnel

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

---

## 6. Calibration

| What | Where it comes from | Stored in | Redo when |
|---|---|---|---|
| **Camera optics** | the camera itself | read live (`/info`) | never |
| **Camera on the wrist** (hand-eye) | GUI button **Camera calibration** | `data/camera/handeye.json` | the camera was moved, remounted or bumped; new gripper or tool frame |
| **Measured heights and poses** | measured by hand with the robot and calipers | `robot/config.yaml` | the table, the parts or the gripper change |

> **Status on 2026-12-18:** the Orbbec was mounted that day (tilted mount, full camera pose calibrated) and its
> hand-eye calibration was in progress. If `data/camera/handeye.json` is not in your clone, the GUI logs
> *"Orbbec camera not calibrated yet"* and you start with 6.1.

### 6.1 Camera calibration (hand-eye), step by step

**What it finds:** the exact position and angle of the camera relative to the gripper's tool point (a 4×4
transform). **How:** the parts stay still on the table and the robot moves around them in small steps, following
each part from frame to frame. Only one camera position on the wrist explains where the parts and the table plane
appear in every frame; it is fitted by least squares.

**Before you press the button:**
- [ ] **Live**, PC_SERVER **running**, override low, nobody near the robot.
- [ ] One or more **parts on the table, apart**, fully in the picture, **not at its edge**. Two or three parts in
      different places give a better result.
- [ ] The parts **must not move** during the calibration.
- [ ] Robot at **home** (**Go home**): gripper **vertical** (W 180°, P 0°) and **at least 20 cm above the table**.

**Run it:**
1. Press **Camera calibration** and confirm (*"the robot will shift about 3 cm and turn about 45°..."*).
2. The robot makes about **50 small moves** around home: ±30 mm in X and Y, up to 40 mm up, ±45° around the
   vertical, and two diagonal combinations, at most 10 mm or 15° at a time. It takes a few minutes.
3. The **Log** shows `calibration: following 3 part(s) in the picture`, then `calibration 6/<total>: 3 part(s) seen`...
4. At the end the robot goes back to the start and the log shows the result, in this form:
   ```
   camera calibrated on <N> views: error mean <a> mm, max <b> mm; camera tilted <t> deg,
   at [<x>, <y>, <z>] mm from the tool point. Parts at X=<..> Y=<..>; ...
   ```
5. The result goes to `data/camera/handeye.json` and is used at once. The frames are also kept in
   `data/camera/calib_frames.json` as they are measured: if the robot stops halfway, the GUI fits on what it has.
6. **Commit and push `data/camera/handeye.json`** (`git add data/camera/handeye.json && git commit && git push`),
   so the next person gets the calibration with the repo.

```mermaid
flowchart LR
    A["home, parts still,<br/>gripper vertical"] --> B["move a little<br/>(at most 10 mm / 15 deg)"]
    B --> C["frame: colour + depth<br/>+ robot pose"]
    C --> D["table plane + top of each part"]
    D --> E{"all moves done?"}
    E -- no --> B
    E -- yes --> F["fit camera to tool<br/>(least squares)"]
    F --> G["handeye.json,<br/>mean error in the log"]
```

| Mean error | Meaning |
|---|---|
| below **1 mm** | good |
| 1–2 mm | usable; retry with more parts spread over the picture |
| above **2 mm** | log says *WARNING: the calibration looks poor*: a part moved, the light changed, or a part was at the edge. Redo |

**Check it:** go home, **Take a photo**, then (Live, low speed, step by step) run the first step **hover_ring**:
the jaws should stop centred over the ring. Repeated nudges in the **same direction** run after run point to a
calibration error: check `data/nudges.csv`.

| Message | Fix |
|---|---|
| *Switch off Dry run first* | switch to Live |
| *No Orbbec camera: is the camera service running?* | start the helper (3.8) |
| *Put the gripper vertical (W 180, P 0) first* / *Too low* | press Go home |
| *No part seen on the table* | parts in view, not at the edge, not touching |
| *Only N good views* | parts left the picture: put them nearer the centre |

Under the hood (`HandEye.fit()` in `gui/orbcam.py`): unknowns are the camera-to-tool transform (6 numbers) and
each part's top point (3 each); each frame adds the part tops seen through their pixel rays on the measured table
plane, and the condition that the table is horizontal at `task.table_z`. Eight starting orientations are tried,
with a robust loss so one bad frame does not spoil the fit.

### 6.2 Measured values in `robot/config.yaml`

| Value | What it is | How to measure |
|---|---|---|
| `task.table_z` | tool Z when the pad tips touch the table (−166.9) | gripper vertical and closed, jog down until the tips touch; ~5 places; mean of Z (tablet, World, tool 1) |
| `task.parts.<part>.height` | part height (ring 20, hex 28.6) | calipers |
| `task.parts.<part>.grip` | pad tips height above the part bottom when gripping | enough pad on the part, clear of what is below |
| `task.seat.<part>` | placed part's bottom above the table | calipers on the stack |
| `task.jaw_r0` | tool R at which the jaws close along robot +X | jog R until the jaws close parallel to the table's X edge; fine-tune with the operator's R nudges |
| `task.screw` | screwing parameters | thread pitch 6.7 mm and trials; see the comments |
| `orbcam.home_pose` | home: whole table in the picture, gripper vertical | jog there, check the picture, copy X Y Z W P R from the tablet |
| `orbcam.heights` | part heights for the camera maths (base 29.6, assembled 39.4, ...) | calipers |
| `orbcam.refine` | re-centring tolerance, tries, max correction | tuning |
| `work_x`, `work_y`, `work_z` | **safety box** | table area plus margin; `work_z` keeps the pad tips ≥ 7 mm above the table |

Restart the GUI after changing the file.

---

## 7. Troubleshooting

**Camera**

| Symptom | Fix |
|---|---|
| Log: *Orbbec helper not answering* | `curl -s http://127.0.0.1:8805/info`; start the helper (3.8); macOS log `/tmp/orbbec_server.log`, Linux `journalctl -u made-orbbec` |
| `/info` answers but `err` set / `fps` 0 | close OrbbecViewer and `orbbec_view.py`; replug the cable (the helper retries every 2 s) |
| *No Orbbec camera found* | other cable / USB 3 port; check in OrbbecViewer |
| macOS: no camera without sudo | normal: use `sudo -E` (the service already runs as root) |
| Linux: works only with sudo | udev rules (3.4) |
| OrbbecViewer: *device busy* | stop the helper first |
| *Camera moving: go home to see the parts* | Go home; calibrate if `handeye.json` is missing |
| A `Log/` folder appears | the Orbbec SDK's own log; ignored by git |

**Robot link**

| Symptom | Fix |
|---|---|
| Chip **Not reachable** | `ping 10.250.3.25`; adapter at `10.250.3.20/24`; `local_ip` in the config = your address or empty |
| *The robot is still busy with the last command, or PC_SERVER is not running* | start PC_SERVER; if it is running and idle, press **Reset** |
| Commands time out | PC_SERVER paused/stopped by an alarm: read it in *Where it is*, then 4.4 |
| *The robot did not confirm the stop* | use the E-stop; on a new controller allow HOLD/PAUSE/ABORT over HTTP (3.9) |
| *X=... is outside the work box* | the part is outside the work area or the calibration is wrong; do **not** widen the box |

**Detection and task**

| Symptom | Fix |
|---|---|
| Scene **unclear** | move parts apart, remove other objects, new photo |
| Parts off by a few mm | redo the camera calibration; check `orbcam.heights` |
| *Measure first ...* | a `task:` value is `null`: measure it (6.2) |
| *PC_SERVER needs command 6* | add command 6 (3.9), `joint_cmd: true` |
| *after the step the camera sees 'X', expected 'Y'* | fix the table by hand, new photo, start again |
| YOLO finds nothing but parts still appear | depth-only fallback: works; re-train for better results (section 8) |
| GUI: `FileNotFoundError ... calib_wide.json` | `data/calib_wide/calib_wide.json` missing: `git pull`/re-clone |
| GUI: `Address already in use` | a GUI is already running; or `--port 8801` |

---

## 8. Re-training the part detector (YOLO)

`data/models/wrist.pt` was trained on pictures of the **previous** USB wrist camera. On the Orbbec it still finds
parts, and where it does not, the depth-only finder takes over. For best results train on Orbbec pictures:

1. **Collect**: **Take a photo** many times with the parts in different places and rotations (saved in
   `data/orbsnaps/`), all three scenes (apart, base + ring, assembled) and some unrelated objects.
2. **Label**: the labelling page reads `data/wristcam/` (set `wrist` in `policy/labels.py`, `MADE_LABELS`
   environment variable). Copy the `.png` photos there, start the GUI, open <http://localhost:8800/label>, draw a
   box per part with its class (base, ring, hex, base_ring, assembled; do not label other objects), then *Export*:
   it writes a YOLO dataset to `data/yolo_wrist/`. Labels are saved in `data/labels_wrist/` (in git).
3. **Train**: `.venv/bin/python policy/train_parts.py wrist` → `data/models/wrist.pt` (starts from `yolo11s.pt`,
   120 epochs, 1280 px). On Linux/Windows first change `device="mps"` in `policy/train_parts.py` to `0` (NVIDIA)
   or `"cpu"` (slow).
4. **Use**: restart the GUI with `--model data/models/wrist.pt`; commit the new model.

---

## 9. File map

| File | What it does |
|---|---|
| `gui/app.py` | GUI web server: status, actions, detection, camera calibration, task runner, run history, labelling |
| `gui/index.html` | the page (English and Italian texts at the top of its script) |
| `gui/orbcam.py` | camera client, hand-eye maths (`HandEye`), table plane, depth part finder |
| `gui/static/robot3d.js`, `gui/static/crx10ia/*.stl` | 3D robot in *Where it is* |
| `gui/label.html`, `policy/labels.py` | labelling page `/label` |
| `gui/runs.html` | run history page `/runs` |
| `robot/config.yaml` | **every setting and measured value** |
| `robot/fanuc_cmd.py` | commands: moves, gripper, home, stop, pick/place, screw; work-box check |
| `robot/fanuc_snap.py` | read-only HTTP to the controller |
| `robot/fanuc_send.py` | writes numeric registers |
| `robot/PC_SERVER.md`, `robot/PC_SERVER_cmd6.md` | the program on the controller |
| `robot/backup/httpkcl_original.va` | controller's original list of HTTP-refused commands |
| `policy/detect.py` | YOLO wrapper and the old blob detector |
| `policy/orient.py` | part rotation from its straight edges |
| `policy/scene.py` | which of the 3 scenes the detections make |
| `policy/task.py` | the assembly steps and their geometry |
| `policy/train_parts.py` | YOLO training |
| `tools/orbbec_server.py` | camera helper (port 8805) |
| `tools/install_camera_service.sh` | macOS: helper as a system service |
| `tools/orbbec_grab.py`, `orbbec_view.py`, `orbbec_viewer.sh` | camera test, live viewer, OrbbecViewer shortcut (macOS) |
| `tools/extcam_*`, `wrist_calibrate.py`, `look_calibrate.py`, `robot/calib.py` | older cameras (history) |
| `policy/run_detection.py`, `claude_vlm.py`, `llm_shim/`, `third_party/Atlas` | first version, offline tracking (history) |
| `yolo11n.pt`, `yolo11s.pt` | YOLO start weights for training |
| `docs/img/` | pictures in this README |

Written while working (under `data/`, not in git): `orbsnaps/` (photos from **Take a photo**: colour, depth
`.npy`, pose `.json`), `looks/` (close-ups while re-centring), `runs/` (task runs and training runs), `nudges.csv`,
`camera/calib_frames.json`, `orbbec/` (frames from the camera test tools).

---

## 10. Open points and project history

**Open points for the next person**

- **Finish the Orbbec hand-eye calibration** (in progress on 2026-12-18), check it with a few picks, commit
  `data/camera/handeye.json`; after some runs look at `data/nudges.csv` for a constant offset.
- **Re-train YOLO on Orbbec pictures** (section 8).
- `requirements.txt` lists only the basic packages; also install `ultralytics scipy pyorbbecsdk2` (3.3).
- The GUI still loads the old iRVision calibration (`data/calib_wide/calib_wide.json`) at start, and **clicking a
  point on the picture** converts it with that old calibration: with the Orbbec, choose detected parts, not
  clicked points.
- **Last photo** and PC_SERVER command 5 (snap) belong to the removed iRVision camera.
- `policy/train_parts.py` is written for the Mac GPU (`device="mps"`).
- Settings of the older cameras (`snap_pose`, `parallax`, `look`, `extcam.view_joints`, ...) are still in
  `robot/config.yaml`; with `extcam.mode: orbbec` they are not used.
- The datasets (training photos, ~400 MB) are not in git.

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
