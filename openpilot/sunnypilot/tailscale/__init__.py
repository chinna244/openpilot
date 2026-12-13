"""
Tailscale remote access: the device joins the owner's tailnet (parked and driving), so
SSH and the device's local ports are reachable from anywhere at its 100.x address.

tailscaled runs in userspace networking mode: it creates no network interface and
changes no routes or DNS, so Wi-Fi, LTE, Jetlink USB and local SSH are untouched.
Binaries and login state live under /data, which survives reboots, openpilot
updates and AGNOS updates.
"""
from pathlib import Path

from opendbc.car.structs import car
from openpilot.common.hardware import PC
from openpilot.common.hardware.hw import Paths
from openpilot.common.params import Params

VERSION = "1.104.7"
# sha256 of https://pkgs.tailscale.com/stable/tailscale_<VERSION>_<arch>.tgz, as published beside each tarball
SHA256 = {
  "arm64": "d6bed2720310b328b861f943d7b4016c5358a9bad60575eb51e8143b79068484",
  "amd64": "e56693ff74a64f2591b7e819c280635a100aae1ddfb0ef058fcd052b7cd8d16c",
}

ROOT = Path(Paths.comma_home()) / "tailscale" if PC else Path("/data/tailscale")
STATE_DIR = ROOT / "state"
SOCKET = ROOT / "tailscaled.sock"
LOG = ROOT / "tailscaled.log"


def bin_dir(version: str = VERSION) -> Path:
  return ROOT / "bin" / version


def should_run(started: bool, params: Params, CP: car.CarParams) -> bool:
  """Parked and driving, so the phone app stays reachable on the road; updates wait until parked."""
  return not PC and params.get_bool("TailscaleEnabled")
