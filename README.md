# made-cobot

Object detection for the FANUC CRX-10iA cobot (R-30iB Mini Plus controller, FANUC iRVision wrist camera), built on [Atlas](https://github.com/ch3ryllam/Atlas) ("Tracking Objects Through Assembly and Decomposition", MIT license).

```
iRVision camera ──SNAP (tablet/TP)──▶ controller web server ──HTTP GET──▶ robot/fanuc_snap.py
                                                                          │ frames 00001.jpg …
                                                                          ▼
                                                     policy/run_detection.py ──▶ Atlas (GPU host)
                                                                          │
                                                                          ▼
                                                 object masks / tracks + video (_pred_out, _vis_out)
```

## Safety rules
- This code **never sends commands to the robot**. It only makes HTTP GET requests (`robot/fanuc_snap.py` has no write methods).
- It does not move the robot, start programs, or use KCL/KAREL/remote-TP.
- The robot takes pictures only through SNAP on the tablet or a TP program run by an operator at the robot.

## Layout
| Path | What |
|---|---|
| `robot/fanuc_snap.py` | Read-only grabber: saves each new iRVision image as a numbered frame |
| `robot/config.yaml` | Robot IP, local adapter, image path |
| `policy/run_detection.py` | Runs Atlas `quick_run.py` on a folder of frames |
| `third_party/Atlas` | Atlas, git submodule pinned at `d5f6f23` |
| `data/` | Captured frames (git-ignored) |

## Setup

### 1. Clone
```bash
git clone --recurse-submodules git@github.com:filipporossetti/made-cobot.git
```

### 2. Image grabber (Mac or any machine that reaches the robot)
```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
```
1. On the tablet, take a SNAP (iRVision Setup → camera/vision process → SNAP).
2. Run `python robot/fanuc_snap.py --discover` and put the image path it finds into `robot/config.yaml` (`image_path`).
3. Run `python robot/fanuc_snap.py --out data/frames/run1`. Every new SNAP is saved as the next frame.

### 3. Atlas (GPU host with NVIDIA CUDA, e.g. dev-fil)
Follow `third_party/Atlas/README.md` (conda env `atlas`, torch cu126, SAM2, CropFormer, checkpoints), then:
```bash
python policy/run_detection.py --frames data/frames/run1 --fps 1
```

## LLM: Claude instead of GPT
Atlas' VLM step (`Atlas/prediction/prompt_vlm.py`) was written for the OpenAI API (GPT-4.1, paid).
Here it uses **Claude through the local Claude Code CLI**, with no API key and no paid API:
- `policy/claude_vlm.py` is an OpenAI-compatible client that sends the same text + images to `claude -p` (stream-json, no tools, no MCP).
- `policy/llm_shim/openai/` stands in for the `openai` package. `policy/run_detection.py` puts it first on `PYTHONPATH`, so Atlas' code stays unchanged.
- Model: `CLAUDE_VLM_MODEL` (default `claude-opus-5-5`). Atlas' `gpt-4.1` setting is mapped to it.
- The machine running Atlas needs the `claude` CLI installed and logged in.

## Known limits / open points
- **Atlas needs an NVIDIA GPU.** It does not run on the Mac.
- **Atlas is an offline video tracker**, not a real-time detector. It returns object masks per frame, not robot pick coordinates.
- **Pixel → robot coordinates** is not done yet. It needs a camera calibration (iRVision calibration data or our own) and a fixed snap pose.
- **`image_path` is not confirmed yet.** The runtime display serves the image under `/td/`, but the file name still has to be confirmed with `--discover` after a SNAP.


## Remote control GUI (snap, detect, pick from the PC)

The controller runs one generic program, PC_SERVER (`robot/PC_SERVER.md`),
written once on the tablet. Everything else runs on the PC:

    .venv/bin/python gui/app.py --model data/models/gear.pt   # open http://localhost:8800 (without --model: blob detector)

- starts in DRY RUN: commands are only written to the log
- "Send to robot" turns sending on (PC_SERVER must be running in AUTO)
- Snap + detect, see the photo with the found part and its X/Y, click to choose
  another point, Pick (open, above, down, close, up, back to snap)
- every target is checked against the work box in `robot/config.yaml`
