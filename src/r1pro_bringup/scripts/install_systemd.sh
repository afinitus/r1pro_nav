#!/bin/bash
# Install the r1pro-nav systemd unit so Nav2 autostarts at boot.
#
# NOTE: do this only after 10+ clean `tmuxp load nav.yaml` startups confirm
# the stack comes up reliably (per mission Phase 10).
set -euo pipefail

PKG_SHARE="$(ros2 pkg prefix r1pro_bringup)/share/r1pro_bringup"
UNIT_SRC="$PKG_SHARE/systemd/r1pro-nav.service"
UNIT_DST="/etc/systemd/system/r1pro-nav.service"

if [[ ! -f "$UNIT_SRC" ]]; then
  echo "Could not find $UNIT_SRC. Did you build+source the workspace?"
  exit 1
fi

echo "Copying $UNIT_SRC -> $UNIT_DST"
sudo cp "$UNIT_SRC" "$UNIT_DST"
sudo systemctl daemon-reload
echo
echo "Installed. Enable + start with:"
echo "  sudo systemctl enable r1pro-nav.service"
echo "  sudo systemctl start  r1pro-nav.service"
echo "  journalctl -u r1pro-nav.service -f"
