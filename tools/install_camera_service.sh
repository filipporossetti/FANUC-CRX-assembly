#!/bin/sh
# One-time install: the Orbbec camera helper starts by itself when the Mac starts, and restarts if it stops.
# Run once:  sudo sh tools/install_camera_service.sh        (remove: sudo sh tools/install_camera_service.sh remove)
set -e
LABEL=eu.made.orbbec
PLIST=/Library/LaunchDaemons/$LABEL.plist
DIR="$(cd "$(dirname "$0")/.." && pwd)"
if [ "$(id -u)" != 0 ]; then echo "run it with sudo"; exit 1; fi
launchctl bootout system/$LABEL 2>/dev/null || true
if [ "$1" = remove ]; then rm -f "$PLIST"; echo "camera service removed"; exit 0; fi
cat > "$PLIST" <<PL
<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0"><dict>
  <key>Label</key><string>$LABEL</string>
  <key>ProgramArguments</key><array>
    <string>$DIR/.venv/bin/python</string><string>$DIR/tools/orbbec_server.py</string>
  </array>
  <key>WorkingDirectory</key><string>$DIR</string>
  <key>RunAtLoad</key><true/>
  <key>KeepAlive</key><true/>
  <key>StandardOutPath</key><string>/tmp/orbbec_server.log</string>
  <key>StandardErrorPath</key><string>/tmp/orbbec_server.log</string>
</dict></plist>
PL
chmod 644 "$PLIST"
launchctl bootstrap system "$PLIST"
sleep 3
echo "camera service installed and started. Log: /tmp/orbbec_server.log"
tail -3 /tmp/orbbec_server.log 2>/dev/null || true
