#!/bin/bash
# One-time setup of a new KIP's Raspberry Pi. Run on the robot as its normal user:  bash ~/kip/setup/setup.sh
# Frees the serial port on the GPIO pins for the motors, then restarts the Pi. Nothing moves. Safe to run twice.
set -euo pipefail
CFG=/boot/firmware/config.txt

echo "This Pi: $(tr -d '\0' < /proc/device-tree/model)"
if grep -q "Raspberry Pi 5" /proc/device-tree/model; then
  echo "STOP: this is a Pi 5, whose motor port works differently. Tell Claude; nothing was changed."
  exit 1
fi

echo "== 1/2 Installing the motor libraries"
sudo apt-get update
sudo apt-get install -y python3-serial python3-lgpio

echo "== 2/2 Giving the serial port to the motors"
[ -e "$CFG.before-kip" ] || sudo cp "$CFG" "$CFG.before-kip"
sudo raspi-config nonint do_serial_cons 1   # 1 = no login console on the motor port
sudo raspi-config nonint do_serial_hw 0     # 0 = serial port on
if ! grep -q '^dtoverlay=miniuart-bt' "$CFG"; then
  printf '\n[all]\n# KIP motors on /dev/ttyAMA0; Bluetooth moves to the small serial port\ndtoverlay=miniuart-bt\n' \
    | sudo tee -a "$CFG" >/dev/null
fi

echo
echo "SETUP DONE. Restarting in 5 seconds; log in again after about a minute."
sleep 5
sudo reboot
