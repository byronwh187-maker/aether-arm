#!/usr/bin/env bash
# One-time setup of the telescope eye (ADR-018) on Raspberry Pi OS Bookworm, 64-bit. Run from the repo root.
set -euo pipefail

. /etc/os-release
echo "OS: ${PRETTY_NAME}"
if [ "${VERSION_CODENAME:-}" != "bookworm" ]; then
  echo "note: ADR-004 targets Bookworm. SunFounder's kit lessons say MediaPipe needs it; continuing anyway."
fi

sudo apt-get update
sudo apt-get install -y python3-venv python3-picamera2 rpicam-apps espeak-ng

# SunFounder Fusion HAT+ library (installs system-wide; skip if it is already there)
if ! python3 -c "import fusion_hat" 2>/dev/null; then
  curl -sSL https://raw.githubusercontent.com/sunfounder/fusion-hat/v1/install.sh | sudo bash
  echo "Fusion HAT+ installed. Reboot later so its audio and I2C settings take effect."
fi

# The venv sees the apt Picamera2 and fusion_hat through --system-site-packages.
python3 -m venv --system-site-packages .venv
. .venv/bin/activate
pip install -U pip
pip install -e ".[vision,pi,dev]"

aether-eye models
aether-eye check || true
echo
echo "Next: source .venv/bin/activate && aether-eye head sweep && aether-eye track face"
