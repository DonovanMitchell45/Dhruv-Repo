"""Network checks used to explain a lost drone link.

When the link drops, two very different things can be wrong:
  * this PC left the drone's Wi-Fi (Windows often hops back to a network with
    internet, because the drone's hotspot has none), or
  * the PC is still on the drone's Wi-Fi but the drone stopped answering
    (power dip / reboot - e.g. a servo pulling too much current).
wifi_name() + drone_answers() tell them apart.
"""
import re
import socket
import subprocess
import sys


def wifi_name():
    """SSID of the Wi-Fi this PC is connected to; '' if none, None if unknown."""
    if sys.platform != "win32":
        return None
    try:
        out = subprocess.run(["netsh", "wlan", "show", "interfaces"], capture_output=True,
                             text=True, timeout=5, creationflags=subprocess.CREATE_NO_WINDOW).stdout
    except Exception:
        return None
    if not re.search(r"^\s*State\s*:\s*connected", out, re.M | re.I):
        return ""
    m = re.search(r"^\s*SSID\s*:\s*(.+)$", out, re.M)
    return m.group(1).strip() if m else ""


def rejoin(ssid):
    """Ask Windows to reconnect to the Wi-Fi profile `ssid`. Returns True if accepted."""
    if sys.platform != "win32" or not ssid:
        return False
    try:
        r = subprocess.run(["netsh", "wlan", "connect", f"name={ssid}"], capture_output=True,
                           text=True, timeout=10, creationflags=subprocess.CREATE_NO_WINDOW)
        return r.returncode == 0
    except Exception:
        return False


def drone_answers(host, port, timeout=1.5):
    """True if something accepts a connection at host:port (the drone's rosbridge)."""
    try:
        with socket.create_connection((host, port), timeout=timeout):
            return True
    except OSError:
        return False


def explain_down(host, port, wifi_when_up):
    """One-line reason the drone link is down, for the log and the dashboard."""
    wifi = wifi_name()
    if drone_answers(host, port):
        return "drone answers again - reconnecting"
    if wifi == "":
        return "this PC is not connected to any Wi-Fi - join the drone's Wi-Fi"
    if wifi and wifi_when_up and wifi != wifi_when_up:
        return (f"Windows switched Wi-Fi from '{wifi_when_up}' to '{wifi}' - rejoin "
                f"'{wifi_when_up}' and turn off 'Connect automatically' for '{wifi}'")
    if wifi and wifi_when_up:
        return (f"still on the drone's Wi-Fi '{wifi}' but the drone does not answer - "
                f"it may have lost power or rebooted (check the servo isn't overloading it)")
    if wifi:
        return f"on Wi-Fi '{wifi}' and nothing answers at {host}:{port} - is this the drone's Wi-Fi?"
    return f"nothing answers at {host}:{port} - check Wi-Fi, VPN off, drone on"
