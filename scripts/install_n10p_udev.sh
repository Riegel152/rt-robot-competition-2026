#!/usr/bin/env bash
set -eo pipefail
RULE_FILE="/etc/udev/rules.d/99-n10p-lidar.rules"
RULE_USB='KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", ATTRS{serial}=="0001", MODE:="0777", GROUP:="dialout", SYMLINK+="wheeltec_lidar"'
RULE_ACM='KERNEL=="ttyACM*", ATTRS{idVendor}=="1a86", ATTRS{idProduct}=="55d4", ATTRS{serial}=="5749002066", MODE:="0777", GROUP:="dialout", SYMLINK+="wheeltec_lidar"'
if [ "$(id -u)" -ne 0 ]; then
  echo "Please run as root: sudo $0" >&2
  exit 1
fi
printf '%s\n%s\n' "$RULE_USB" "$RULE_ACM" > "$RULE_FILE"
udevadm control --reload-rules || service udev reload || true
udevadm trigger || service udev restart || true
echo "Installed $RULE_FILE"
echo "Reconnect the N10P USB cable, then check: ls -l /dev/wheeltec_lidar"
