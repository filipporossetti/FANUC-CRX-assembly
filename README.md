# made-cobot

A FANUC **CRX-10iA** cobot (R-30iB Mini Plus controller, Schunk EGP-C gripper) that **sees three parts on the
table with a 3D camera on its wrist and assembles them**: it puts the ring on the base, then screws the hexagon
onto the ring. You drive it from a web page (the GUI) on a computer that is wired to the robot.

![The camera on the wrist looks straight down on the table: the hexagon, the base and the ring](docs/img/camera_colour.jpg)

> **New here? Read the guide in this order.** Each page is step by step, with pictures.
>
> 1. [How it works](docs/01_how_it_works.md): the parts of the system and what happens when you press a button
> 2. [Install](docs/02_install.md): Python, the code, the **Orbbec camera driver and viewer**, the network, the robot program, on **macOS, Linux or Windows**
> 3. [Using the GUI](docs/03_using_the_gui.md): every button, a normal working session, and how to use the GUI **from another device**
> 4. [Calibration](docs/04_calibration.md): camera calibration and the measured values in `robot/config.yaml`
> 5. [Troubleshooting and handover notes](docs/05_troubleshooting.md): what to do when something goes wrong, the file map and the open points

## In one picture

```mermaid
flowchart LR
    CAM["Orbbec Gemini 305<br/>3D camera on the wrist"] -- USB --> HELP["Camera helper<br/>tools/orbbec_server.py<br/>port 8805"]
    HELP -- "colour + depth" --> GUI["GUI server<br/>gui/app.py<br/>port 8800"]
    YOU(["You, in a web browser<br/>http://localhost:8800"]) <--> GUI
    GUI -- "Ethernet, HTTP<br/>read position, write registers R31..R37" --> CTRL["FANUC R-30iB Mini Plus<br/>runs PC_SERVER"]
    CTRL --> ROBOT["CRX-10iA arm<br/>+ Schunk gripper"]
```

## Quick start (on the lab Mac, where everything is already installed)

```bash
cd ~/made-cobot
curl -s http://127.0.0.1:8805/info                       # 1. the camera helper answers (it starts with the Mac)
.venv/bin/python gui/app.py --model data/models/wrist.pt  # 2. start the GUI
# 3. open http://localhost:8800 in a browser
```

On the robot tablet, `PC_SERVER` must be running (AUTO mode) before you switch the GUI from **Dry run** to **Live**.

## Safety, first

- The GUI starts in **Dry run**: nothing is sent to the robot, the commands are only written in the log.
- In **Live** the robot moves. Somebody stays at the robot with a hand on **Pause or the E-stop**.
- The **Stop** button in the GUI (or Esc / Space) is a software stop over the network. It is **not** an emergency stop.
- Every target is checked against a work box (`work_x`, `work_y`, `work_z` in `robot/config.yaml`) before it is sent.
- Speeds are fixed inside the robot program (joint 20 %, linear 100 mm/s) and scaled again by the tablet override:
  the computer cannot make the robot go faster than that.

## Repository layout

| Folder | What is in it |
|---|---|
| `gui/` | The web GUI: `app.py` (server), `index.html` (page), `orbcam.py` (3D camera maths), `label.html` (labelling), `runs.html` (run history) |
| `robot/` | Talking to the controller: `fanuc_cmd.py` (commands), `fanuc_snap.py` (read-only HTTP), `fanuc_send.py` (register writes), `config.yaml` (**all settings and measured values**), `PC_SERVER.md` (the robot program) |
| `policy/` | Vision and task: `detect.py` (YOLO), `orient.py` (part rotation), `scene.py` (which parts are where), `task.py` (assembly steps), training and labelling helpers |
| `tools/` | Camera helper and viewers, calibration scripts, `install_camera_service.sh` |
| `docs/` | This guide and its pictures |
| `data/` | Photos, trained models, calibration results. **Not in git** (about 1 GB): copy it by hand, see [Install, step 6](docs/02_install.md#6-copy-the-data-folder) |
| `third_party/Atlas` | Old offline tracker from the first version of the project (git submodule). Not used by the GUI |
