"""Run the Atlas object tracker on a folder of camera frames.

Atlas needs an NVIDIA GPU (CUDA). Run this on the GPU machine, not on the Mac.
It wraps Atlas' quick_run.py and leaves the outputs in third_party/Atlas/_pred_out
and third_party/Atlas/_vis_out.

Usage (on the GPU host, inside the 'atlas' conda env):
    python policy/run_detection.py --frames data/frames/run1 --fps 1
"""

import argparse
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ATLAS = ROOT / "third_party" / "Atlas"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", required=True, help="folder of 00001.jpg, 00002.jpg, ...")
    ap.add_argument("--fps", type=int, default=1)
    ap.add_argument("--gpus", type=int, nargs="+", default=[0])
    args = ap.parse_args()

    frames = Path(args.frames).resolve()
    if not any(frames.glob("*.jpg")):
        sys.exit(f"No .jpg frames in {frames}")

    cmd = [sys.executable, "quick_run.py", "--input_dir", str(frames),
           "--fps", str(args.fps), "--gpus", *map(str, args.gpus)]
    # Atlas' VLM step (and its subprocesses) import `openai`. Put our shim first so
    # they talk to Claude through the local CLI instead of the paid OpenAI API.
    env = os.environ.copy()
    shim = str(ROOT / "policy" / "llm_shim")
    env["PYTHONPATH"] = shim + os.pathsep + env.get("PYTHONPATH", "")
    print("Running:", " ".join(cmd))
    print(f"VLM: Claude via local CLI, model {env.get('CLAUDE_VLM_MODEL', 'claude-opus-5-5')}")
    subprocess.run(cmd, cwd=ATLAS, check=True, env=env)
    print(f"Done. Outputs: {ATLAS / '_pred_out' / 'custom'} and {ATLAS / '_vis_out' / 'custom'}")


if __name__ == "__main__":
    main()
