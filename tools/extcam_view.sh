#!/bin/bash
# Live window of the external camera; reopens by itself after the camera is unplugged and plugged back.
cd "$(dirname "$0")/.."
while true; do
  .venv/bin/python tools/extcam_view.py "${1:-0}"
  [ $? -eq 3 ] || break
  echo "camera lost, reopening in 2 s..."
  sleep 2
done
