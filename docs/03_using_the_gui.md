# 3. Using the GUI

[← 2. Install](02_install.md) · Next: [4. Calibration →](04_calibration.md)

## 3.1 Start it

1. **Robot**: controller on, tablet in **AUTO**, no alarms. Load **PC_SERVER**, *Go To Beginning* (FCTN → ABORT
   ALL first if another program is paused), then **Run**. The tablet override sets the top speed: start low (10–30 %).
2. **Camera helper**: it starts with the Mac. Check: `curl -s http://127.0.0.1:8805/info` answers with `"fps": 30`.
3. **GUI**:
   ```bash
   cd ~/made-cobot
   .venv/bin/python gui/app.py --model data/models/wrist.pt
   ```
4. Open **<http://localhost:8800>** in Chrome, Safari or Firefox. Keep the terminal open: closing it stops the GUI
   (Ctrl+C there also stops it).

The page is in English; the **IT | EN** button switches it to Italian (also `http://localhost:8800/?lang=it`).
**Contrast** gives a high-contrast version.

## 3.2 The screen

![The GUI, with every area numbered](img/gui_annotated.png)

*This picture was taken during a camera calibration: the robot was moving, so most buttons are greyed out and the
status chips show "GUI server stopped" (the page was waiting for a busy server) and "Not at home".*

| # | Area | What it does |
|---|---|---|
| **1** | **Status chips** | **Connected / Not reachable**: the robot answers over Ethernet. **At home / Not at home**: the arm is at the home pose (camera straight down on the whole table). **PC_SERVER**: RUNNING / PAUSED / ABORTED on the controller. "GUI server stopped" means the page lost contact with `gui/app.py` (it stopped, or it is busy) |
| **2** | **Dry run / Live** | **Dry run** (start): commands are only written in the log. **Live**: commands move the robot; asks for confirmation; a red banner reminds you to keep a hand on Pause or the E-stop |
| **3** | **Camera picture** | live colour picture from the wrist camera; the small inset (bottom left) is the depth view, click it to swap. Detected parts are outlined with their name; the planned jaw positions of the next step are drawn on it. The yellow chip *Camera moving: go home to see the parts* means the gripper is not vertical or the camera is not calibrated, so positions are not computed |
| **4** | **Target** | zoom on the chosen part and its robot **X, Y** (mm) and **R** (deg), tags such as *In the work area*. The table lists the other parts; click a row (or a part on the picture) to choose it |
| **5** | **Assembly task** | the scene and the list of planned steps, **Run the task**, **Next step**, the nudge pad, saved corrections, the **Step by step** checkbox (see 3.3) |
| **6** | **Stop** | stops the robot now (also **Esc** or **Space**): HOLD then ABORT ALL on the controller, so the move cannot be resumed by mistake. It is a software stop over the network, **not an emergency stop** |
| **7** | **Take a photo** | goes home if needed, finds the parts, keeps the frame in `data/orbsnaps/` and plans the task |
| **8** | **Depth view** / **Camera calibration** | Depth view swaps the big picture to the height map. Camera calibration measures where the camera is on the wrist ([Calibration](04_calibration.md)); the robot moves |
| **9** | **Gripper** / **Move** | **Open**, **Close** the jaws. **Go home**: back to the home pose (lifts straight up first if the gripper is low) |
| **10** | **Where it is** | 3D model of the robot in its current pose, the six joint angles, the turn counters, and the **active alarms with a plain-words explanation and what to do** |
| **11** | **Runs** / **Last photo** / **Log** | **Runs** opens the history of task runs (`/runs`). **Log** shows what the GUI did and every command it sent. **Last photo** loads the last picture of the old iRVision camera (not used with the Orbbec) |

Below area 10 (scroll down) there is **Reset**: after a stop, a collision or an error, it ends the sequence in the
GUI and clears the pending command (R[31] = 0). It does not move the robot.

## 3.3 A normal session: assembling the three parts

```mermaid
flowchart TB
    A["Parts on the table,<br/>apart, inside the camera view"] --> B["PC_SERVER running,<br/>GUI in Dry run"]
    B --> C["Go home → Take a photo"]
    C --> D{"Scene chip says<br/>'3 parts apart · next: ring'?"}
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

1. Put the **base, ring and hexagon** apart on the table, all in view of the camera at home, not touching each other.
2. Press **Go home**, then **Take a photo**. The scene chip on the picture should say **"3 parts apart · next: ring"**
   and the task card lists the steps.
3. **First in Dry run**: press **Run the task**. Every step only writes `[dry run] ...` in the log: check that the
   positions make sense. Missing measured values are replaced by placeholders in Dry run only.
4. Switch to **Live** (confirm), keep a hand on Pause or the E-stop.
5. Press **Run the task**. With **Step by step** ticked (recommended) the robot does one step and waits:
   - look at the picture: the drawn jaw positions should sit on the part's flat faces;
   - if not, **nudge**: arrows on the pad (or keyboard) move the target by the chosen step
     (1 mm · 2°, 2 mm · 4° or 5 mm · 10°). The robot moves to the corrected position right away;
   - press **Next step** (or **Enter**).
6. The last step returns home and takes a photo: it must see **"Assembled · done"**.

Without **Step by step** the whole task runs without stopping (it asks for confirmation in Live).

**Keyboard** (when the page has focus):

| Key | Action |
|---|---|
| **Esc** or **Space** | **STOP** |
| Arrows | nudge X / Y (↑ = Y+ toward the robot) |
| Page Up / Page Down | nudge Z up / down |
| Q / E | rotate R − / + |
| 1, 2, 5 | nudge step size |
| Enter | Next step |

**Picking one part by hand.** Choose a ring or a hexagon (in the list or on the picture) and press **Pick the ...**:
open, above, down, close, up; with *Go back afterwards* ticked it then goes home holding the part.

**Saved corrections.** *Save this run's corrections* stores the nudges of a run in `data/corrections.json`; the
average of the last 10 runs is applied at the start of the next run. With the Orbbec camera they are **not
applied** (they were made for the old camera, the 3D camera measures directly); the card is kept for reference.

**Run history.** Every task run is saved in `data/runs/<date_time>/run.json` with its start photo, detections,
targets, nudges and log. **Runs** in the header opens the list.

## 3.4 When it stops

The right column shows a red card **"It stopped. To start again:"** after a stop, a collision or an alarm:

1. On the tablet press **RESET**.
2. **Abort** PC_SERVER (FCTN → ABORT ALL). Do not resume it, or it repeats the same move.
3. Move the robot up by hand (hand guiding), away from the part.
4. Start PC_SERVER from the beginning, then press **Reset** at the bottom of the GUI's right column.

The **alarms** box (area 10) translates the common alarms, for example:

| Alarm | Meaning | What to do |
|---|---|---|
| SYST-320 | the robot touched something and stopped | check nothing is stuck, RESET, run PC_SERVER again |
| MOTN-018 | position not reachable | nudge back or take a new photo |
| MOTN-017 | a joint would pass its limit | RESET, turn the wrist back by hand (J6), retry |
| MOTN-023 | near a singularity (wrist straight) | RESET, move the robot a little by hand |
| SRVO-001 / -002 | E-stop pressed | release it, RESET |
| SYST-325 / -348 | weight does not match the payload | re-identify the payload, apply to DCS |

More in [Troubleshooting](05_troubleshooting.md).

## 3.5 Using the GUI from another device

The GUI server listens **only on the computer it runs on** (`127.0.0.1:8800`). This is deliberate: nobody else on
the lab network can open the page and move the robot. So `http://<mac-ip>:8800` from another device **does not
work**, and that is correct. There are two ways to use the GUI elsewhere, without changing any code.

### Option A: install everything on the other computer

Follow [Install](02_install.md) on that computer (macOS, Linux or Windows), plug the **robot Ethernet cable** and
the **camera USB cable** into it, and start the camera helper and the GUI there. Only one computer at a time can
own the camera and drive the robot: stop the helper on the Mac first, or unplug the camera from it.

### Option B: open the Mac's GUI from your laptop, through an SSH tunnel

The Mac keeps running the helper and the GUI; your device only shows the page. The tunnel carries the page safely
over the lab network, and only people with a login on the Mac can use it.

```mermaid
flowchart LR
    L["Your laptop<br/>browser: http://localhost:8800"] -- "SSH tunnel<br/>(encrypted, needs a Mac login)" --> M["Lab Mac<br/>gui/app.py on 127.0.0.1:8800"]
    M -- Ethernet --> R["Robot"]
    M -- USB --> C["Camera"]
```

**Once, on the lab Mac:** *System Settings → General → Sharing →* turn on **Remote Login** (allow your user).
Note the Mac's address on the lab network (*System Settings → Network → Wi-Fi/Ethernet → Details*), for example
`192.168.1.50`.

**Each time, on your laptop:**

| Laptop | Command (keep the window open) |
|---|---|
| macOS / Linux (Terminal) | `ssh -N -L 8800:127.0.0.1:8800 <mac-user>@<mac-ip>` |
| Windows 10 / 11 (PowerShell, OpenSSH is built in) | `ssh -N -L 8800:127.0.0.1:8800 <mac-user>@<mac-ip>` |
| iPad / Android tablet | an SSH app with *local port forwarding* (local port 8800 → `127.0.0.1:8800` on the Mac) |

Type the Mac password once, then open **<http://localhost:8800>** on the laptop: it is the Mac's GUI, live
picture included. Close the window (or Ctrl+C) to end the tunnel. If port 8800 is busy on the laptop, use
`-L 9800:127.0.0.1:8800` and open `http://localhost:9800`.

**Rules when more than one screen is open:**

- Everyone sees the same GUI: there is **one** robot and **one** Dry run / Live switch.
  Agree who is driving. The GUI accepts one action at a time (the others get *busy: ...*).
- **Somebody must stay at the robot**, with a hand on Pause or the E-stop. The Stop button on a remote screen
  depends on the network and is not an emergency stop.
- Do not leave a remote session in Live when nobody is at the robot.

[← 2. Install](02_install.md) · Next: [4. Calibration →](04_calibration.md)
