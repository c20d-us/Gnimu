#!/usr/bin/env bash
# Gnimu - GNSS+IMU streaming telemetry
# Copyright (C) 2026 Chris Halstead
# SPDX-License-Identifier: GPL-3.0-or-later

# Usage: scripts/monitor.sh [port, or any part of one]
#
# Opens the serial console of a connected board at 115200 baud (Ctrl-C to
# quit). With one board connected it opens that one; with several it lists
# them, numbered, and asks which. An argument narrows the list to ports whose
# name contains it, such as usbmodem for the XIAO; a full /dev path is used as
# given, waiting for it to appear.
#
# When the board restarts, its port can disappear and the console with it.
# The script waits up to 30 seconds for the same port to come back and reopens
# it, so one session runs through restarts and uploads, and ends once the board
# has been unplugged for longer.
set -euo pipefail
cd "$(dirname "$0")/.."

# $ARDUINO_CLI if set, else arduino-cli on the PATH, else the copy bundled with
# the Arduino IDE on macOS.
cli="${ARDUINO_CLI:-}"
if [[ -z "$cli" ]]; then
  if command -v arduino-cli >/dev/null 2>&1; then
    cli="arduino-cli"
  else
    cli="/Applications/Arduino IDE.app/Contents/Resources/app/lib/backend/resources/arduino-cli"
  fi
fi
if ! command -v "$cli" >/dev/null 2>&1; then
  echo "arduino-cli not found; install it or set ARDUINO_CLI" >&2
  exit 2
fi

# A board's USB port: the XIAO's own USB (usbmodem on macOS, ttyACM on Linux),
# or a dev board's USB-serial chip (usbserial or wchusbserial, ttyUSB).
board_ports() {
  local p
  for p in /dev/cu.usbmodem* /dev/cu.usbserial* /dev/cu.wchusbserial* /dev/ttyACM* /dev/ttyUSB*; do
    [[ -e "$p" ]] && echo "$p"
  done
  return 0
}

# How long a closed port gets to come back before the session ends.
reconnect_s=30

# Waits for $port, checking every 0.2 s, up to $1 checks.
wait_for() {
  local tries=$1
  while [[ ! -e "$port" ]]; do
    if [[ $tries -le 0 ]]; then return 1; fi
    tries=$((tries - 1))
    sleep 0.2
  done
}

want="${1:-}"
if [[ "$want" == /dev/* ]]; then
  port="$want"
  # Just after an upload the board is still restarting.
  if ! wait_for 50; then
    echo "$port did not appear" >&2
    exit 1
  fi
else
  ports=()
  while IFS= read -r p; do
    if [[ -z "$want" || "$p" == *"$want"* ]]; then ports+=("$p"); fi
  done < <(board_ports)
  if [[ ${#ports[@]} -eq 0 ]]; then
    echo "No board found${want:+ matching '$want'} (looked for usbmodem, usbserial, wchusbserial, ttyACM and ttyUSB ports)" >&2
    exit 1
  fi
  if [[ ${#ports[@]} -eq 1 ]]; then
    port="${ports[0]}"
  else
    for i in "${!ports[@]}"; do
      echo "  $((i + 1))) ${ports[$i]}"
    done
    while true; do
      read -r -p "Connect to which (1-${#ports[@]})? " choice
      if [[ "$choice" =~ ^[0-9]+$ && $choice -ge 1 && $choice -le ${#ports[@]} ]]; then break; fi
    done
    port="${ports[$((choice - 1))]}"
  fi
fi

# Ctrl-C reaches arduino-cli and this script together; it ends both.
trap 'echo; exit 0' INT
while true; do
  echo "Console on $port at 115200 baud (Ctrl-C to quit)"
  "$cli" monitor --quiet --config-file arduino-cli.yaml --port "$port" --config baudrate=115200 || true
  echo "Port closed; waiting up to ${reconnect_s}s for $port to come back (Ctrl-C to quit)"
  # The port often lingers a moment before a restart takes it away; this
  # also keeps a port that can't be opened from being retried in a tight loop.
  sleep 1
  if ! wait_for $(((reconnect_s - 1) * 5)); then
    echo "$port did not come back within ${reconnect_s}s"
    exit 1
  fi
done
