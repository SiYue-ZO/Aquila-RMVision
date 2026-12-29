#!/usr/bin/env bash
# Run on the X5 once, as the camera user. Scope permissions to this USB camera.
set -euo pipefail
[[ "$(uname -m)" == aarch64 ]] || { echo 'Run this on the RDK X5' >&2; exit 1; }
id -nG | tr ' ' '\n' | grep -qx video || { echo 'Add the camera user to video and log in again' >&2; exit 1; }
printf '%s\n' 'SUBSYSTEM=="usb", ATTR{idVendor}=="2bdf", ATTR{idProduct}=="0001", GROUP="video", MODE="0660"' \
  | sudo tee /etc/udev/rules.d/70-sp-hikrobot.rules >/dev/null
sudo udevadm control --reload-rules
sudo udevadm trigger --subsystem-match=usb --attr-match=idVendor=2bdf --attr-match=idProduct=0001
echo 'Camera permissions installed for video group. Replug if the current device node has not refreshed.'
