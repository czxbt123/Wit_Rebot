#!/usr/bin/env bash
set -euo pipefail

root_dir="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
rule_source="${root_dir}/udev/99-geminiproplus.rules"
rule_target="/etc/udev/rules.d/99-geminiproplus.rules"

if [[ "${EUID}" -ne 0 ]]; then
  echo "Run with: sudo ${root_dir}/Wit_Rebot_install_udev.sh" >&2
  exit 1
fi

install -m 0644 "${rule_source}" "${rule_target}"
udevadm control --reload-rules
udevadm trigger --subsystem-match=usb
echo "Installed ${rule_target}. Reconnect the camera before testing."

