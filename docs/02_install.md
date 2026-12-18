# 2. Install

[← 1. How it works](01_how_it_works.md) · Next: [3. Using the GUI →](03_using_the_gui.md)

This page installs everything **from zero** on a new computer: macOS, Linux or Windows. Do the steps in order.
On the lab Mac everything is already installed; use this page when you set up another computer or when the Mac is
replaced.

> **Two ways to use the GUI on another device.**
> - **A. Full install** (this page): the computer runs everything and is plugged into the robot (Ethernet) and the
>   camera (USB). Only one computer at a time can own the camera and drive the robot.
> - **B. Remote view only**: the lab Mac keeps running everything and you open its GUI from your laptop, through an
>   SSH tunnel. Nothing to install except an SSH client. See
>   [Using the GUI from another device](03_using_the_gui.md#35-using-the-gui-from-another-device).

## Overview

| Step | macOS | Linux (Ubuntu 22.04 / 24.04) | Windows 10 / 11 |
|---|---|---|---|
| [1. Basic tools](#1-basic-tools-git-and-python) | Xcode tools + Homebrew Python | `apt` | python.org + Git for Windows |
| [2. Get the code](#2-get-the-code) | same | same | same |
| [3. Python environment](#3-python-environment-and-packages) | `.venv/bin/...` | `.venv/bin/...` | `.venv\Scripts\...` |
| [4. Camera driver](#4-orbbec-camera-driver) | none; needs `sudo` | udev rules | none (optional metadata script) |
| [5. Camera viewer](#5-orbbec-viewer-optional-but-useful) | OrbbecViewer macOS | OrbbecViewer Linux | OrbbecViewer Windows |
| [6. Data folder](#6-copy-the-data-folder) | copy | copy | copy |
| [7. Network to the robot](#7-network-to-the-robot) | static IP | static IP | static IP |
| [8. Camera helper as a service](#8-start-the-camera-helper) | launchd script | systemd unit | Task Scheduler / terminal |
| [9. Robot program](#9-the-robot-program-pc_server) | once, on the tablet | | |
| [10. First start](#10-first-start-and-check) | | | |

**Versions that are known to work** (lab Mac, December 2026):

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

---

## 1. Basic tools: Git and Python

You need **Git** and **Python 3.10 to 3.13** (the Orbbec package has ready-made wheels for 3.8 to 3.14 on all
three systems; 3.13 is what the lab uses).

<details open><summary><b>macOS (Apple Silicon)</b></summary>

```bash
xcode-select --install                     # Apple command line tools (git, compilers)
/bin/bash -c "$(curl -fsSL https://raw.githubusercontent.com/Homebrew/install/HEAD/install.sh)"   # Homebrew, if missing
brew install python@3.13
python3.13 --version                       # -> Python 3.13.x
```
</details>

<details><summary><b>Linux (Ubuntu / Debian)</b></summary>

```bash
sudo apt update
sudo apt install -y git python3 python3-venv python3-pip libgl1 libusb-1.0-0
python3 --version                          # 3.10 or newer
```
`libgl1` is needed by OpenCV, `libusb-1.0-0` by the Orbbec SDK.
</details>

<details><summary><b>Windows 10 / 11</b></summary>

1. Install **Python 3.13 (64-bit)** from <https://www.python.org/downloads/windows/>.
   In the installer, tick **"Add python.exe to PATH"**.
2. Install **Git for Windows** from <https://git-scm.com/download/win> (default options are fine).
3. Open **PowerShell** and check: `py -3.13 --version` and `git --version`.
</details>

---

## 2. Get the code

```bash
git clone --recurse-submodules https://github.com/filipporossetti/made-cobot.git
cd made-cobot
```

`--recurse-submodules` also downloads `third_party/Atlas` (the old offline tracker). The GUI does not need it; if
you skip it nothing breaks.

> The rest of this guide assumes the folder is `~/made-cobot` (macOS/Linux) or `C:\Users\<you>\made-cobot`
> (Windows). Another place is fine: only the macOS viewer shortcut (step 5) has a fixed path.

---

## 3. Python environment and packages

Create a **virtual environment** called `.venv` inside the project folder (the scripts and the camera service
expect exactly that name) and install the packages into it.

`requirements.txt` has the basic packages only. The GUI also needs **ultralytics** (YOLO), **scipy** (calibration
fit) and **pyorbbecsdk2** (the camera SDK), so install those too:

<details open><summary><b>macOS / Linux</b></summary>

```bash
cd ~/made-cobot
python3.13 -m venv .venv                   # Linux: python3 -m venv .venv
.venv/bin/pip install --upgrade pip
.venv/bin/pip install -r requirements.txt ultralytics scipy pyorbbecsdk2
```
</details>

<details><summary><b>Windows (PowerShell)</b></summary>

```powershell
cd $HOME\made-cobot
py -3.13 -m venv .venv
.venv\Scripts\python -m pip install --upgrade pip
.venv\Scripts\pip install -r requirements.txt ultralytics scipy pyorbbecsdk2
```
</details>

Check that everything imports:

```bash
.venv/bin/python -c "import cv2, numpy, scipy, yaml, requests, PIL, ultralytics, pyorbbecsdk; print('all good')"
```
(Windows: `.venv\Scripts\python -c "..."`.)

> **Note.** The pip package is called `pyorbbecsdk2`, but in Python you `import pyorbbecsdk`.
> `ultralytics` pulls in **PyTorch** (about 1 GB): the first install takes a while.

---

## 4. Orbbec camera driver

The Gemini 305 is a USB camera. The **Orbbec SDK** that talks to it is already inside the `pyorbbecsdk2` package
from step 3: there is no separate driver to download. What differs per system is the **USB permission**.

**Plug the camera into a USB 3 port** (USB-C on the Mac, a blue USB-A port on a PC) with the cable that came with
it. On USB 2 the colour and depth streams may not both run at full rate.

<details open><summary><b>macOS: needs administrator rights</b></summary>

On macOS the SDK opens the camera directly over USB (libusb), which only root may do. That is why every camera
program is started with `sudo -E`:

```bash
sudo -E .venv/bin/python tools/orbbec_grab.py    # test: prints model, firmware, modes, saves one frame
```

Expected output: the camera name, serial number and firmware, the list of colour/depth modes, the colour
intrinsics and `colour (800, 1280, 3) -> .../data/orbbec/colour.png`. If it says `No Orbbec camera found`, check the cable and the port.
</details>

<details><summary><b>Linux: install the udev rules once</b></summary>

Without the rules only root can open the camera. Install Orbbec's rules file once, then the camera works
**without sudo**:

```bash
curl -LO https://raw.githubusercontent.com/orbbec/OrbbecSDK_v2/main/scripts/env_setup/99-obsensor-libusb.rules
sudo cp 99-obsensor-libusb.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules && sudo udevadm trigger
# unplug and plug the camera again
.venv/bin/python tools/orbbec_grab.py            # test (no sudo)
```
(The same rules are installed by `install_udev_rules.sh` in the same folder of the
[OrbbecSDK_v2 repository](https://github.com/orbbec/OrbbecSDK_v2/tree/main/scripts/env_setup).)
</details>

<details><summary><b>Windows: works out of the box</b></summary>

Windows recognises the camera by itself (it appears in Device Manager under *Cameras* / *Universal Serial Bus
devices*). Test:

```powershell
.venv\Scripts\python tools\orbbec_grab.py
```

Optional, recommended by Orbbec: register the frame **metadata** (timestamps used for colour/depth sync). In an
**administrator** PowerShell, with the camera plugged in, run Orbbec's script once:

```powershell
# from https://github.com/orbbec/OrbbecSDK_v2/tree/main/scripts/env_setup
Set-ExecutionPolicy -ExecutionPolicy RemoteSigned -Scope CurrentUser
.\obsensor_metadata_win10.ps1 -op install_all
```
Orbbec notes that this must be repeated whenever a **new** camera is connected.
</details>

---

## 5. Orbbec Viewer (optional but useful)

**OrbbecViewer** is Orbbec's own program to look at the camera, change its settings and **update its firmware**.
You do not need it to run the GUI, but it is the quickest way to check the camera works.

1. Open the releases page: <https://github.com/orbbec/OrbbecSDK_v2/releases> and pick the latest release
   (the lab uses **v2.10.6**).
2. Under *Assets* download the **OrbbecViewer** file for your system:

   | System | File (v2.10.6) |
   |---|---|
   | macOS (Apple Silicon) | `OrbbecViewer_v2.10.6_..._macOS_arm64.tar.gz` |
   | Linux PC | `OrbbecViewer_v2.10.6_..._linux_x86_64.tar.gz` |
   | Linux ARM (Jetson, Raspberry Pi) | `OrbbecViewer_v2.10.6_..._linux_arm64.tar.gz` |
   | Windows | `OrbbecViewer_v2.10.6_..._win_x64.zip` |

3. Unpack and start it:

<details open><summary><b>macOS</b></summary>

```bash
mkdir -p ~/Applications/OrbbecViewer_dl
tar -xzf ~/Downloads/OrbbecViewer_v2.10.6_*_macOS_arm64.tar.gz -C ~/Applications/OrbbecViewer_dl
xattr -dr com.apple.quarantine ~/Applications/OrbbecViewer_dl     # macOS blocks downloaded programs otherwise
sh tools/orbbec_viewer.sh                                         # asks for your password (sudo)
```
`tools/orbbec_viewer.sh` expects the viewer exactly in
`~/Applications/OrbbecViewer_dl/OrbbecViewer_v2.10.6_202609291808_d336e26_macOS_arm64/`. With another version,
start it by hand: `cd` into the unpacked folder and run `sudo ./OrbbecViewer`.
</details>

<details><summary><b>Linux</b></summary>

```bash
mkdir -p ~/OrbbecViewer && tar -xzf OrbbecViewer_v2.10.6_*_linux_x86_64.tar.gz -C ~/OrbbecViewer
cd ~/OrbbecViewer/OrbbecViewer_v2.10.6_*/ && ./OrbbecViewer
```
</details>

<details><summary><b>Windows</b></summary>

Unzip the file (right click → *Extract All*) and double-click `OrbbecViewer.exe`.
</details>

In the viewer, switch on the **Color** and **Depth** streams: you should see the table.

> **Only one program can use the camera.** Before you open OrbbecViewer, stop the camera helper (step 8); start it
> again when you close the viewer. Otherwise the viewer says the device is busy.

There is also a small viewer in this repo that shows colour and depth side by side and the distance under the mouse:

```bash
sudo -E .venv/bin/python tools/orbbec_view.py      # Linux/Windows: without sudo -E
# keys: q / Esc close · s save a frame to data/orbbec/
```

---

## 6. Copy the `data` folder

`data/` is **not in git** (about 1 GB of photos, models and calibration results; see `.gitignore`). A fresh clone
has no `data/` folder, and the GUI will not start without some of these files. Copy them from the lab Mac
(USB stick, AirDrop, a shared drive, or `scp`):

| File / folder | Needed for | Size |
|---|---|---|
| `data/calib_wide/calib_wide.json` | **required**: the GUI loads it at start (old camera calibration) | 1 kB |
| `data/models/wrist.pt` | the YOLO model the GUI is started with (`--model`) | 19 MB |
| `data/camera/handeye.json` | the 3D camera calibration (only exists after **Camera calibration**). Without it the GUI asks you to calibrate | few kB |
| `data/corrections.json` | saved nudge corrections (optional) | small |
| `data/models/*.pt` (others) | older models: `parts3.pt`, `ext.pt`, `parts.pt` | 19 MB each |
| `data/wristcam/`, `data/labels_wrist/`, `data/yolo_wrist/` | only to **re-train** the YOLO model | ~400 MB |
| `data/runs/` | history of task runs and training runs | ~200 MB |

Minimal copy with `scp` from the lab Mac (replace `user` and `lab-mac`):

```bash
mkdir -p data/calib_wide data/models data/camera
scp user@lab-mac:made-cobot/data/calib_wide/calib_wide.json data/calib_wide/
scp user@lab-mac:made-cobot/data/models/wrist.pt            data/models/
scp user@lab-mac:made-cobot/data/camera/handeye.json        data/camera/
```

> **The hand-eye calibration belongs to the camera mount, not to the computer.** If the camera has not been moved
> on the wrist, the copied `handeye.json` is valid. If it was moved, calibrate again ([Calibration](04_calibration.md)).

---

## 7. Network to the robot

The controller is at **`10.250.3.25`** on its Ethernet port **CD38A**. Connect the computer to that port with a
cable (the lab Mac uses a USB-Ethernet adapter, AX88179B) and give that adapter a **fixed address in the same
network**. The lab Mac uses `10.250.3.20`.

| Setting | Value |
|---|---|
| IP address | `10.250.3.20` (or another free `10.250.3.x`, never `.25`) |
| Subnet mask | `255.255.255.0` (check on the tablet: *Menu → Setup → Host Comm → TCP/IP*, port CD38A) |
| Router / gateway | empty |
| DNS | empty |

<details open><summary><b>macOS</b></summary>

*System Settings → Network →* the USB-Ethernet adapter → *Details → TCP/IP*: Configure IPv4 **Manually**, enter
the address and the mask, leave Router empty.
</details>

<details><summary><b>Linux</b></summary>

```bash
nmcli device                                           # find the adapter name, e.g. enx00e04c...
sudo nmcli con add type ethernet ifname <adapter> con-name robot ipv4.method manual ipv4.addresses 10.250.3.20/24
sudo nmcli con up robot
```
</details>

<details><summary><b>Windows</b></summary>

*Settings → Network & Internet → Ethernet →* the adapter → *IP assignment → Edit → Manual*, IPv4 on, IP address
`10.250.3.20`, subnet mask `255.255.255.0`, gateway empty.
</details>

**Test** (any system; on Windows use `curl.exe`):

```bash
ping 10.250.3.25
curl -s http://10.250.3.25/md/curpos.dg | head -20      # must show "CURRENT WORLD POSITION"
```

**Tell the code which adapter to use.** In `robot/config.yaml`:

```yaml
local_ip: 10.250.3.20      # the address you gave the adapter; leave EMPTY if the computer has only one way to 10.250.3.x
```

`local_ip` forces the traffic out of that adapter (useful when Wi-Fi and Ethernet are both on). If you set an
address that this computer does not have, every robot request fails.

---

## 8. Start the camera helper

The GUI reads the camera only through the helper `tools/orbbec_server.py`. Test it by hand first:

```bash
sudo -E .venv/bin/python tools/orbbec_server.py     # macOS. Linux/Windows: without "sudo -E"
# -> "camera on: colour 1280x800 @30 ..." then leave it running
```

In a second terminal:

```bash
curl -s http://127.0.0.1:8805/info
# -> {"intr": {"fx": 612.9, ... "w": 1280, "h": 800}, "age": 0.002, "fps": 30.0, ...}
```

Open <http://127.0.0.1:8805/colour.jpg> in a browser: you see the latest camera picture. Stop the test with Ctrl+C,
then install it as a service so it **starts by itself** with the computer and restarts if it stops.

<details open><summary><b>macOS: launchd service (script included)</b></summary>

```bash
sudo sh tools/install_camera_service.sh          # install and start
tail -f /tmp/orbbec_server.log                   # its log
sudo sh tools/install_camera_service.sh remove   # uninstall
```

The script writes `/Library/LaunchDaemons/eu.made.orbbec.plist`, pointing at **this** folder's `.venv` and
`tools/orbbec_server.py`. If you move the project folder, run the script again.

To free the camera for OrbbecViewer, and to give it back afterwards:

```bash
sudo launchctl bootout system/eu.made.orbbec                                    # stop the helper
sudo launchctl bootstrap system /Library/LaunchDaemons/eu.made.orbbec.plist     # start it again
```
</details>

<details><summary><b>Linux: systemd service</b></summary>

Create `/etc/systemd/system/made-orbbec.service` (replace `/home/you/made-cobot` and `you`):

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
</details>

<details><summary><b>Windows: a terminal, or Task Scheduler</b></summary>

Simplest: keep a PowerShell window open with

```powershell
cd $HOME\made-cobot
.venv\Scripts\python tools\orbbec_server.py
```

To start it automatically: *Task Scheduler → Create Task*: trigger **At log on**; action **Start a program**,
program `C:\Users\<you>\made-cobot\.venv\Scripts\pythonw.exe`, arguments `tools\orbbec_server.py`,
*Start in* `C:\Users\<you>\made-cobot`; in *Settings* tick "If the task fails, restart every 1 minute".
</details>

---

## 9. The robot program PC_SERVER

This is done **once on the controller**, not on each computer. It is already installed on the lab robot; redo it
only on a new or reset controller.

1. On the tablet create a TP program **PC_SERVER** and type it as listed in [`robot/PC_SERVER.md`](../robot/PC_SERVER.md).
2. Add **command 6** (joint move by joint angles) as described in [`robot/PC_SERVER_cmd6.md`](../robot/PC_SERVER_cmd6.md),
   and keep `joint_cmd: true` in `robot/config.yaml`.
3. Registers used: `R[30..37]`, `PR[30]`, `PR[31]`. Check they are free on the new controller.
4. For the GUI **Stop** button: the controller must accept `HOLD`, `PAUSE` and `ABORT` over HTTP. On the lab robot
   they were removed from the list of refused commands (`$HTTPKCL.CMDS[3,9,10]`, changed 2026-12-12; the original
   list is kept in `robot/backup/httpkcl_original.va`). `RUN`, `MOVE`, `CONTINUE` stay refused: the network can
   stop the robot but cannot start a program.
5. Tool frame 1 = the gripper (tool point at the jaw tips), User frame 0 = World.

---

## 10. First start and check

```bash
cd ~/made-cobot
.venv/bin/python gui/app.py --model data/models/wrist.pt
# -> "GUI on http://localhost:8800  (DRY RUN)"
```
(Windows: `.venv\Scripts\python gui\app.py --model data\models\wrist.pt`.)

Open <http://localhost:8800>. Checklist:

- [ ] the header shows **Connected** (green) → the robot answers over Ethernet
- [ ] the camera picture is live in the big panel → the helper works
- [ ] **PC_SERVER** chip shows RUNNING once it is started on the tablet
- [ ] the switch is on **Dry run**; press **Go home**: the log (button **Log**) shows `[dry run] home: X=... Y=... Z=...`
- [ ] if `data/camera/handeye.json` is missing, the log says *Orbbec camera not calibrated yet*: see [Calibration](04_calibration.md)

Options of `gui/app.py`:

| Option | Meaning |
|---|---|
| `--model PATH` | YOLO model for the parts (`data/models/wrist.pt`). Without it a simple dark-blob detector is used |
| `--port N` | another port (default 8800) |
| env `NO_EXTCAM=1` | start without any camera (only to test the page and the robot link) |

### Differences between systems (what to know, the code is the same)

| Topic | macOS | Linux | Windows |
|---|---|---|---|
| Camera programs need admin | yes, `sudo -E` | no, after the udev rules | no |
| Camera helper service | `tools/install_camera_service.sh` | systemd unit above | Task Scheduler |
| YOLO training (`policy/train_parts.py`) | runs on the Apple GPU (`device="mps"`) | change `device="mps"` to `device=0` (NVIDIA) or `"cpu"` | same as Linux |
| Old USB camera code (`extcam.mode: wrist`) | uses AVFoundation (Mac only) | not supported | not supported |
| Paths in commands | `/` | `/` | `\` |

The GUI itself (detection, calibration, task) does not depend on the system.

[← 1. How it works](01_how_it_works.md) · Next: [3. Using the GUI →](03_using_the_gui.md)
