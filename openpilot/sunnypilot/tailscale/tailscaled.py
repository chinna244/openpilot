#!/usr/bin/env python3
"""
Keeps tailscaled installed and running (parked and driving) and reports its state to the UI.

Writes TailscaleState (JSON: status, ip, name, auth_url, expiry) when it changes, plus
TailscaleSummary (status, address and name, never the login URL) for sunnylink, and
logs out when the UI sets TailscaleLogout. The pinned VERSION is the floor; once a day on
unmetered Wi-Fi while parked a newer stable release is installed, checked against the sha256 Tailscale
publishes beside it, and rolled back if it will not stay up. manager stops this process when the
toggle goes off; tailscaled is stopped with it.
"""
import ctypes
import hashlib
import json
import os
import platform
import shutil
import signal
import subprocess
import tarfile
import tempfile
import time
from pathlib import Path

import requests

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.tailscale import LOG, ROOT, SHA256, SOCKET, STATE_DIR, VERSION, bin_dir

POLL = 2.0  # s between status checks
UP_RETRY = 30.0  # s between login requests while logged out
URL_REFRESH = 600.0  # s a login QR is shown before a fresh one is asked for
RESTART_BACKOFF_MAX = 300.0  # s between tailscaled starts while it keeps dying
RESTART_RESET = 60.0  # s a tailscaled run must last to clear the backoff
INSTALL_RETRY = 60.0  # s between download attempts
UPDATE_EVERY = 24 * 3600.0  # s between checks for a newer stable release
UPDATE_FIRST = 600.0  # s after start before the first check
ROLLBACK_DEATHS = 3  # quick deaths in a row before an updated version is removed again
RELEASES = "https://pkgs.tailscale.com/stable/"
LOG_MAX = 1_000_000  # bytes of tailscaled log kept
NICE = 10
PR_SET_PDEATHSIG = 1

STATUS = {
  "Running": "connected",
  "NeedsLogin": "log in needed",
  "NeedsMachineAuth": "waiting for admin approval",
  "Starting": "connecting",
  "Stopped": "stopped: run tailscale up",
  "NoState": "starting",
}


def arch() -> str:
  return {"aarch64": "arm64", "arm64": "arm64", "x86_64": "amd64"}[platform.machine()]


def vtuple(version: str) -> tuple[int, ...]:
  return tuple(int(x) for x in version.split("."))


def installed(version: str) -> bool:
  d = bin_dir(version)
  return all(os.access(d / name, os.X_OK) for name in ("tailscale", "tailscaled"))


def current() -> str | None:
  """The newest complete install, or None."""
  versions = []
  for d in (bin_dir(VERSION).parent.iterdir() if bin_dir(VERSION).parent.is_dir() else []):
    try:
      if installed(d.name):
        versions.append((vtuple(d.name), d.name))
    except ValueError:
      pass
  return max(versions)[1] if versions else None


def latest_release() -> tuple[str, str]:
  """(version, sha256) of the newest stable static release for this arch."""
  r = requests.get(RELEASES, params={"mode": "json"}, timeout=30)
  r.raise_for_status()
  version = r.json()["TarballsVersion"]
  vtuple(version)  # a malformed version raises here
  r = requests.get(f"{RELEASES}tailscale_{version}_{arch()}.tgz.sha256", timeout=30)
  r.raise_for_status()
  sha256 = r.text.split()[0].lower()
  if len(sha256) != 64 or any(c not in "0123456789abcdef" for c in sha256):
    raise ValueError(f"bad sha256 for tailscale {version}")
  return version, sha256


def install(version: str = VERSION, sha256: str | None = None, keep: str | None = None) -> None:
  """Download the static tarball, check its sha256, unpack only the two binaries and swap
  the version directory in whole. Other versions are removed afterwards, except keep."""
  a = arch()
  sha256 = sha256 or SHA256[a]
  name = f"tailscale_{version}_{a}"
  ROOT.mkdir(parents=True, exist_ok=True)
  for stale in ROOT.glob(".install-*"):  # left by a download manager had to kill
    shutil.rmtree(stale, ignore_errors=True)
  with tempfile.TemporaryDirectory(dir=ROOT, prefix=".install-") as tmp:
    tgz = Path(tmp) / f"{name}.tgz"
    digest = hashlib.sha256()
    with requests.get(f"https://pkgs.tailscale.com/stable/{name}.tgz", stream=True, timeout=30) as r:
      r.raise_for_status()
      with open(tgz, "wb") as f:
        for chunk in r.iter_content(1 << 20):
          digest.update(chunk)
          f.write(chunk)
    if digest.hexdigest() != sha256:
      raise ValueError(f"tailscale {version} sha256 mismatch: {digest.hexdigest()}")

    out = Path(tmp) / "bin"
    out.mkdir()
    with tarfile.open(tgz) as tar:
      for binary in ("tailscale", "tailscaled"):
        member = tar.getmember(f"{name}/{binary}")
        if not member.isfile():
          raise ValueError(f"{member.name} is not a file")
        with tar.extractfile(member) as src, open(out / binary, "wb") as dst:
          shutil.copyfileobj(src, dst)
        os.chmod(out / binary, 0o755)

    dest = bin_dir(version)
    dest.parent.mkdir(parents=True, exist_ok=True)
    shutil.rmtree(dest, ignore_errors=True)
    out.rename(dest)

  for old in dest.parent.iterdir():
    if old.name not in (version, keep):
      shutil.rmtree(old, ignore_errors=True)


def hostname(params: Params) -> str:
  dongle = (params.get("DongleId") or "").lower()
  return f"comma-{dongle}" if dongle.isalnum() else "comma"


LIBC = ctypes.CDLL("libc.so.6", use_errno=True)  # loaded here: no dlopen between fork and exec


def _child_setup() -> None:
  # tailscaled dies with us even when manager has to SIGKILL this process
  LIBC.prctl(PR_SET_PDEATHSIG, signal.SIGTERM)


def daemon_args(version: str) -> list[str]:
  return [str(bin_dir(version) / "tailscaled"), "--tun=userspace-networking", f"--statedir={STATE_DIR}",
          f"--socket={SOCKET}", "--no-logs-no-support"]


def cli(*args: str, timeout: float = 10.0) -> subprocess.CompletedProcess:
  return subprocess.run([str(bin_dir(current() or VERSION) / "tailscale"), f"--socket={SOCKET}", *args],
                        capture_output=True, text=True, timeout=timeout, check=False)


def up_args(params: Params) -> list[str]:
  # DNS and routes stay the device's own; --timeout returns once the login URL exists
  return ["up", "--reset", f"--hostname={hostname(params)}", "--accept-dns=false", "--accept-routes=false", "--timeout=5s"]


def parse_status(raw: str) -> dict:
  s = json.loads(raw)
  me = s.get("Self") or {}
  ips = s.get("TailscaleIPs") or me.get("TailscaleIPs") or []
  backend = s.get("BackendState", "")
  expiry = me.get("KeyExpiry") or ""
  return {
    "backend": backend,
    "status": STATUS.get(backend, backend.lower() or "starting"),
    "ip": next((ip for ip in ips if ":" not in ip), ""),
    "name": (me.get("DNSName") or "").rstrip("."),
    "auth_url": s.get("AuthURL") or "",
    "expiry": expiry[:10] if backend == "Running" else "",
  }


def summary(state: dict) -> str:
  return " · ".join(v for v in (state["status"], state["ip"], state["name"]) if v)


class Tailscale:
  def __init__(self, params: Params):
    self.params = params
    self.proc: subprocess.Popen | None = None
    self.log = None
    self.state: dict = {}
    self.next_install = 0.0
    self.next_up = 0.0
    self.needs_login = 0  # consecutive polls in NeedsLogin
    self.url = ""
    self.url_since = 0.0
    self.started = 0.0
    self.next_start = 0.0
    self.backoff = 0.0
    self.quick_deaths = 0
    self.version: str | None = None  # what the running tailscaled was started from
    self.next_update: float | None = None  # first check UPDATE_FIRST after the daemon first runs
    self.rolled_back: set[str] = set()

  def publish(self, **state) -> None:
    state = {"status": "", "ip": "", "name": "", "auth_url": "", "expiry": "", **state}
    if state != self.state:
      self.state = state
      self.params.put("TailscaleState", state, block=True)  # never lands after stop()'s remove
      self.params.put("TailscaleSummary", summary(state), block=True)

  def ensure_installed(self, now: float) -> bool:
    """The pinned VERSION is the floor: installed when nothing is, or when only older ones are
    (an openpilot update raised it). An older install keeps running while that downloads."""
    cur = current()
    if cur is not None and vtuple(cur) >= vtuple(VERSION):
      return True
    metered = self.params.get_bool("NetworkMetered")
    if now < self.next_install or metered:
      if cur is None and metered:
        self.publish(status="waiting for Wi-Fi to download")
      return cur is not None
    if cur is None:
      self.publish(status="downloading")
    try:
      install(VERSION, keep=cur)
      cloudlog.info(f"tailscale {VERSION} installed")
      return True
    except Exception as e:
      cloudlog.exception("tailscale install failed")
      self.next_install = now + INSTALL_RETRY
      if cur is None:
        self.publish(status=f"download failed, retrying: {e}"[:120])
      return cur is not None

  def check_update(self, now: float) -> None:
    if self.next_update is None:
      self.next_update = now + UPDATE_FIRST
    if now < self.next_update or self.params.get_bool("NetworkMetered") or not self.params.get_bool("IsOffroad") or self.state.get("status") != "connected":
      return
    self.next_update = now + UPDATE_EVERY
    try:
      cur = current()
      version, sha256 = latest_release()
      if cur is None or vtuple(version) <= vtuple(cur) or version in self.rolled_back:
        return
      install(version, sha256, keep=cur)
      cloudlog.info(f"tailscale updated {cur} -> {version}")
    except Exception:
      cloudlog.exception("tailscale update check failed")

  def ensure_daemon(self, now: float) -> bool:
    if self.proc is not None and self.proc.poll() is None:
      if LOG.exists() and LOG.stat().st_size > LOG_MAX:
        os.truncate(LOG, 0)
      return True
    if self.proc is not None:
      quick = now - self.started <= RESTART_RESET
      self.quick_deaths = self.quick_deaths + 1 if quick else 0
      if self.quick_deaths >= ROLLBACK_DEATHS and self.version != VERSION and self.version == current():
        cloudlog.error(f"tailscale {self.version} keeps dying, removing it")
        shutil.rmtree(bin_dir(self.version), ignore_errors=True)
        self.rolled_back.add(self.version)
        self.quick_deaths = 0
      self.backoff = min(RESTART_BACKOFF_MAX, 2 * self.backoff or POLL) if quick else 0.0
      self.next_start = now + self.backoff
      cloudlog.warning(f"tailscaled exited with {self.proc.returncode}, starting it again in {self.backoff:.0f} s")
      self.proc = None
      self.publish(status=f"tailscaled stopped, restarting in {self.backoff:.0f} s")
    if now < self.next_start:
      return False
    self.version = current()
    if self.version is None:
      return False
    STATE_DIR.mkdir(parents=True, exist_ok=True)
    os.chmod(ROOT, 0o700)  # the socket and state inside are this user's only
    os.chmod(STATE_DIR, 0o700)
    if self.log is None:
      self.log = open(LOG, "a")
    self.proc = subprocess.Popen(daemon_args(self.version), stdin=subprocess.DEVNULL, stdout=self.log, stderr=subprocess.STDOUT,
                                 preexec_fn=_child_setup, env={**os.environ, "GOMAXPROCS": "2"})
    self.started = now
    self.needs_login = 0
    self.publish(status="starting")
    return True

  def update(self, now: float) -> None:
    if self.params.get_bool("TailscaleLogout"):
      cloudlog.info("tailscale logout requested")
      try:
        if cli("logout", timeout=15).returncode == 0:  # kept for the next poll while the daemon is not up yet
          self.params.remove("TailscaleLogout")
          self.next_up = 0.0
      except subprocess.TimeoutExpired:
        pass

    try:
      res = cli("status", "--json", "--peers=false")
      state = parse_status(res.stdout)
    except (subprocess.TimeoutExpired, json.JSONDecodeError, ValueError):
      return  # daemon still starting

    # NeedsLogin twice in a row: a logged-in node passes through other states at start, never this one
    self.needs_login = self.needs_login + 1 if state["backend"] == "NeedsLogin" else 0
    if state["auth_url"] != self.url:
      self.url, self.url_since = state["auth_url"], now
    stale_url = bool(self.url) and now - self.url_since > URL_REFRESH
    if self.needs_login >= 2 and (not state["auth_url"] or stale_url) and now >= self.next_up:
      self.next_up = now + UP_RETRY
      self.url_since = now
      cli(*up_args(self.params), timeout=15)
    state.pop("backend")
    self.publish(**state)

  def step(self, now: float) -> None:
    if not self.ensure_installed(now):
      return
    if self.proc is not None and self.proc.poll() is None and self.version != current() and self.params.get_bool("IsOffroad"):
      self.stop_daemon()  # a newer version was installed: start again from it once parked, not mid-drive
    if self.ensure_daemon(now):
      self.update(now)
      self.check_update(now)

  def stop_daemon(self) -> None:
    if self.proc is not None and self.proc.poll() is None:
      self.proc.terminate()
      try:
        self.proc.wait(timeout=3)
      except subprocess.TimeoutExpired:
        self.proc.kill()
        self.proc.wait(timeout=1)
    self.proc = None

  def stop(self) -> None:
    self.stop_daemon()
    if self.log is not None:
      self.log.close()
      self.log = None
    self.params.remove("TailscaleState")
    self.params.remove("TailscaleSummary")


class Stop(BaseException):
  """Raised by the signal handler so a download or CLI call in progress ends at once:
  manager stops this process with one SIGINT when the toggle goes off and does not follow up."""


def main() -> None:
  os.nice(NICE)  # tailscaled inherits it
  ts = Tailscale(Params())

  def handle(signum, frame):
    signal.signal(signal.SIGINT, signal.SIG_IGN)  # once: cleanup below must not be interrupted
    signal.signal(signal.SIGTERM, signal.SIG_IGN)
    raise Stop
  signal.signal(signal.SIGINT, handle)
  signal.signal(signal.SIGTERM, handle)

  try:
    while True:
      try:
        ts.step(time.monotonic())
      except Exception:
        cloudlog.exception("tailscale step failed")
      time.sleep(POLL)
  except Stop:
    pass
  finally:
    ts.stop()


if __name__ == "__main__":
  main()
