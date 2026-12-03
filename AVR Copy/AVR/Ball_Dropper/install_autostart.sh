#!/usr/bin/env bash
# Make the Ball Dropper start automatically every time the Pi boots.
#
#   sudo ./install_autostart.sh            install + enable + start now
#   sudo ./install_autostart.sh uninstall  stop and remove it
#   ./install_autostart.sh print           just show the service file it would install
#
# Optional settings (put before the command, after sudo):
#   ROS2_WEBSOCKET_URL=ws://127.0.0.1:9090   where rosbridge is (this is the default)
#   RUN_USER=pi                              account that runs it (default: whoever ran sudo)
#   PYTHON=/path/to/python3                  interpreter that has roslibpy installed
set -euo pipefail

NAME=ball-dropper
DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
UNIT="/etc/systemd/system/${NAME}.service"
ROS_URL="${ROS2_WEBSOCKET_URL:-ws://127.0.0.1:9090}"
RUN_USER="${RUN_USER:-${SUDO_USER:-$(id -un)}}"
PYTHON="${PYTHON:-$(command -v python3)}"

# Fill the placeholders in ball-dropper.service.
render() {
  sed -e "s|@USER@|${RUN_USER}|g" -e "s|@DIR@|${DIR}|g" \
      -e "s|@ROS_URL@|${ROS_URL}|g" -e "s|@PYTHON@|${PYTHON}|g" \
      "${DIR}/${NAME}.service"
}

case "${1:-install}" in
  print)
    render
    ;;
  uninstall)
    systemctl disable --now "${NAME}" 2>/dev/null || true
    rm -f "${UNIT}"
    systemctl daemon-reload
    echo "Removed ${NAME}: it will no longer start at boot."
    ;;
  install)
    if [ "$(id -u)" -ne 0 ]; then
      echo "Run with sudo:  sudo $0" >&2
      exit 1
    fi
    # The program needs roslibpy (listens to the controller through rosbridge).
    if ! "${PYTHON}" -c "import roslibpy" 2>/dev/null; then
      echo "roslibpy is missing for ${PYTHON}. Install it first:" >&2
      echo "  ${PYTHON} -m pip install roslibpy" >&2
      exit 1
    fi
    render > "${UNIT}"
    systemctl daemon-reload
    systemctl enable "${NAME}"        # start at every boot
    systemctl restart "${NAME}"       # and start it right now
    echo "Installed. The Ball Dropper now starts automatically at boot."
    echo "  status: systemctl status ${NAME}"
    echo "  logs:   journalctl -u ${NAME} -f"
    echo "  remove: sudo $0 uninstall"
    ;;
  *)
    echo "usage: $0 [install|uninstall|print]" >&2
    exit 2
    ;;
esac
