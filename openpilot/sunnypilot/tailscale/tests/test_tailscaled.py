import hashlib
import io
import json
import os
import signal
import subprocess
import sys
import tarfile
import time

import pytest

from openpilot.common.params import Params
from openpilot.sunnypilot import tailscale
from openpilot.sunnypilot.tailscale import tailscaled as ts
from openpilot.system.manager.process_config import managed_processes


class FakeParams:
  def __init__(self, **values):
    for key in values:
      Params().check_key(key)
    self.values = values

  def get_bool(self, key):
    Params().check_key(key)  # a key the real Params does not know raises on the device
    return bool(self.values.get(key))

  def get(self, key):
    Params().check_key(key)
    return self.values.get(key)

  def put(self, key, value, block=False):
    Params().check_key(key)
    self.values[key] = value

  def remove(self, key):
    self.values.pop(key, None)


def tarball(version="9.9.9", arch="arm64", symlink=False) -> bytes:
  buf = io.BytesIO()
  with tarfile.open(fileobj=buf, mode="w:gz") as tar:
    for binary in ("tailscale", "tailscaled"):
      info = tarfile.TarInfo(f"tailscale_{version}_{arch}/{binary}")
      if symlink and binary == "tailscaled":
        info.type, info.linkname = tarfile.SYMTYPE, "/bin/sh"
        tar.addfile(info)
      else:
        data = f"#!/bin/sh\necho {binary}\n".encode()
        info.size = len(data)
        tar.addfile(info, io.BytesIO(data))
  return buf.getvalue()


class FakeResponse:
  def __init__(self, data):
    self.data = data

  def __enter__(self):
    return self

  def __exit__(self, *args):
    pass

  def raise_for_status(self):
    pass

  def iter_content(self, size):
    yield self.data


@pytest.fixture
def root(tmp_path, monkeypatch):
  monkeypatch.setattr(tailscale, "ROOT", tmp_path)
  monkeypatch.setattr(ts, "ROOT", tmp_path)
  monkeypatch.setattr(ts, "arch", lambda: "arm64")
  return tmp_path


def serve(monkeypatch, data):
  monkeypatch.setattr(ts.requests, "get", lambda *a, **k: FakeResponse(data))


def test_install_checks_sha_and_replaces_old_versions(root, monkeypatch):
  (root / "bin" / "1.0.0").mkdir(parents=True)
  (root / ".install-stale").mkdir()
  data = tarball()
  serve(monkeypatch, data)
  ts.install("9.9.9", hashlib.sha256(data).hexdigest())
  assert ts.installed("9.9.9")
  assert [p.name for p in (root / "bin").iterdir()] == ["9.9.9"]
  assert not list(root.glob(".install-*"))


def test_install_rejects_wrong_sha(root, monkeypatch):
  serve(monkeypatch, tarball())
  with pytest.raises(ValueError, match="sha256"):
    ts.install("9.9.9", "0" * 64)
  assert not ts.installed("9.9.9")
  assert not list(root.glob(".install-*"))


def test_install_rejects_non_file_members(root, monkeypatch):
  data = tarball(symlink=True)
  serve(monkeypatch, data)
  with pytest.raises(ValueError, match="not a file"):
    ts.install("9.9.9", hashlib.sha256(data).hexdigest())
  assert not ts.installed("9.9.9")


def test_pinned_hashes_cover_device_arch():
  assert set(tailscale.SHA256) >= {"arm64"} and all(len(h) == 64 for h in tailscale.SHA256.values())


def test_daemon_leaves_routes_and_dns_alone():
  args = ts.daemon_args(tailscale.VERSION)
  assert "--tun=userspace-networking" in args and "--no-logs-no-support" in args
  up = ts.up_args(FakeParams(DongleId="ABC123"))
  assert "--accept-dns=false" in up and "--accept-routes=false" in up and "--hostname=comma-abc123" in up


def test_hostname_falls_back():
  assert ts.hostname(FakeParams()) == "comma"
  assert ts.hostname(FakeParams(DongleId="UnregisteredDevice")) == "comma-unregistereddevice"
  assert ts.hostname(FakeParams(DongleId="bad id;rm")) == "comma"


def test_parse_status():
  running = {"BackendState": "Running", "TailscaleIPs": ["100.101.102.103", "fd7a:115c::1"],
             "Self": {"DNSName": "comma-abc.tail1234.ts.net.", "KeyExpiry": "2027-05-30T10:00:00Z"}}
  s = ts.parse_status(json.dumps(running))
  assert s == {"backend": "Running", "status": "connected", "ip": "100.101.102.103",
               "name": "comma-abc.tail1234.ts.net", "auth_url": "", "expiry": "2027-05-30"}
  login = ts.parse_status(json.dumps({"BackendState": "NeedsLogin", "AuthURL": "https://login.tailscale.com/a/x", "Self": None}))
  assert login["status"] == "log in needed" and login["auth_url"].endswith("/a/x") and login["ip"] == ""


def test_should_run_when_enabled_parked_or_driving(monkeypatch):
  monkeypatch.setattr(tailscale, "PC", False)
  on, off = FakeParams(TailscaleEnabled=True), FakeParams()
  assert tailscale.should_run(False, on, None)
  assert tailscale.should_run(True, on, None)
  assert not tailscale.should_run(True, off, None)
  assert not tailscale.should_run(False, off, None)


def test_registered_with_manager():
  p = managed_processes["tailscaled"]
  assert p.module == "openpilot.sunnypilot.tailscale.tailscaled" and p.should_run is tailscale.should_run


class StatusCli:
  def __init__(self, *states):
    self.states = list(states)
    self.calls = []

  def __call__(self, *args, timeout=10.0):
    self.calls.append(args)
    out = json.dumps(self.states.pop(0) if len(self.states) > 1 else self.states[0]) if args[0] == "status" else ""
    return type("R", (), {"stdout": out, "returncode": 0})()


def test_login_requested_once_per_retry_window(monkeypatch):
  fake = StatusCli({"BackendState": "NeedsLogin"})
  monkeypatch.setattr(ts, "cli", fake)
  t = ts.Tailscale(FakeParams(DongleId="abc"))
  t.update(100.0)
  assert not any(c[0] == "up" for c in fake.calls), "one NeedsLogin poll is not enough"
  t.update(101.0)
  t.update(102.0)
  assert sum(c[0] == "up" for c in fake.calls) == 1
  t.update(101.0 + ts.UP_RETRY)
  assert sum(c[0] == "up" for c in fake.calls) == 2
  assert t.params.values["TailscaleState"]["status"] == "log in needed"


def test_no_login_while_url_shown_or_running(monkeypatch):
  fake = StatusCli({"BackendState": "NeedsLogin", "AuthURL": "https://login.tailscale.com/a/x"})
  monkeypatch.setattr(ts, "cli", fake)
  t = ts.Tailscale(FakeParams())
  t.update(0.0)
  assert all(c[0] == "status" for c in fake.calls)
  assert t.params.values["TailscaleState"]["auth_url"].endswith("/a/x")


def test_logout_request(monkeypatch):
  fake = StatusCli({"BackendState": "Running", "TailscaleIPs": ["100.1.2.3"]})
  monkeypatch.setattr(ts, "cli", fake)
  t = ts.Tailscale(FakeParams(TailscaleLogout=True))
  t.update(0.0)
  assert fake.calls[0] == ("logout",) and "TailscaleLogout" not in t.params.values


def test_failed_logout_is_retried(monkeypatch):
  fake = StatusCli({"BackendState": "Running"})
  fake_rc = {"rc": 1}

  def cli(*args, timeout=10.0):
    r = fake(*args, timeout=timeout)
    if args[0] == "logout":
      r.returncode = fake_rc["rc"]
    return r
  monkeypatch.setattr(ts, "cli", cli)
  t = ts.Tailscale(FakeParams(TailscaleLogout=True))
  t.update(0.0)
  assert t.params.values.get("TailscaleLogout")
  fake_rc["rc"] = 0
  t.update(2.0)
  assert "TailscaleLogout" not in t.params.values


def test_logged_in_node_starting_up_is_not_reset(monkeypatch):
  fake = StatusCli({"BackendState": "NoState"}, {"BackendState": "Starting"}, {"BackendState": "Running"})
  monkeypatch.setattr(ts, "cli", fake)
  t = ts.Tailscale(FakeParams())
  for now in range(5):
    t.update(float(now))
  assert not any(c[0] == "up" for c in fake.calls)


def test_stale_login_qr_is_refreshed(monkeypatch):
  fake = StatusCli({"BackendState": "NeedsLogin", "AuthURL": "https://login.tailscale.com/a/x"})
  monkeypatch.setattr(ts, "cli", fake)
  t = ts.Tailscale(FakeParams())
  t.update(0.0)
  t.update(2.0)
  t.update(ts.URL_REFRESH - 1)
  assert not any(c[0] == "up" for c in fake.calls)
  t.update(ts.URL_REFRESH + 1)
  t.update(ts.URL_REFRESH + 3)
  assert sum(c[0] == "up" for c in fake.calls) == 1, "once, then not again until the refresh window passes"


class DeadProc:
  returncode = 1

  def poll(self):
    return 1


def fake_install(root, *versions):
  for v in versions:
    d = root / "bin" / v
    d.mkdir(parents=True, exist_ok=True)
    for b in ("tailscale", "tailscaled"):
      (d / b).write_text("")
      (d / b).chmod(0o755)


def test_crashing_daemon_backs_off(root, monkeypatch):
  fake_install(root, tailscale.VERSION)
  starts = []
  monkeypatch.setattr(ts, "STATE_DIR", root / "state")
  monkeypatch.setattr(ts, "LOG", root / "log")
  monkeypatch.setattr(ts.subprocess, "Popen", lambda *a, **k: starts.append(1) or DeadProc())
  t = ts.Tailscale(FakeParams())
  assert t.ensure_daemon(0.0) and len(starts) == 1
  assert not t.ensure_daemon(1.0), "died at once: waits before the next start"
  assert t.ensure_daemon(1.0 + ts.POLL) and len(starts) == 2
  t.ensure_daemon(3.0 + ts.POLL)
  assert t.backoff == 2 * ts.POLL
  for _ in range(20):
    t.ensure_daemon(t.next_start)
  assert t.backoff == ts.RESTART_BACKOFF_MAX
  assert t.ensure_daemon(t.next_start)  # started again
  t.ensure_daemon(t.started + ts.RESTART_RESET + 1)  # it ran over a minute before dying
  assert t.backoff == 0.0


def test_metered_network_waits(root, monkeypatch):
  monkeypatch.setattr(ts.requests, "get", lambda *a, **k: pytest.fail("downloaded on metered network"))
  t = ts.Tailscale(FakeParams(NetworkMetered=True))
  assert not t.ensure_installed(0.0)
  assert t.params.values["TailscaleState"]["status"] == "waiting for Wi-Fi to download"


def test_failed_download_backs_off(root, monkeypatch):
  calls = []

  def fail(*a, **k):
    calls.append(1)
    raise OSError("no network")
  monkeypatch.setattr(ts.requests, "get", fail)
  t = ts.Tailscale(FakeParams())
  assert not t.ensure_installed(0.0)
  assert not t.ensure_installed(1.0)
  assert len(calls) == 1 and t.params.values["TailscaleState"]["status"].startswith("download failed")
  t.ensure_installed(ts.INSTALL_RETRY)
  assert len(calls) == 2


STOP_DURING_INSTALL = """
import time
from openpilot.sunnypilot.tailscale import tailscaled as ts
ts.installed = lambda version=ts.VERSION: False
ts.Tailscale.publish = lambda self, **state: None
def slow_install(*a, **k):
  print("installing", flush=True)
  time.sleep(30)
ts.install = slow_install
ts.subprocess.Popen = lambda *a, **k: print("POPEN", flush=True)
ts.main()
print("exited", flush=True)
"""


def test_sigint_mid_download_exits_at_once_without_starting_tailscaled():
  # manager stops it with a single SIGINT when the car starts and never escalates
  p = subprocess.Popen([sys.executable, "-c", STOP_DURING_INSTALL], stdout=subprocess.PIPE, text=True, env={**os.environ})
  assert p.stdout.readline().strip() == "installing"
  t0 = time.monotonic()
  p.send_signal(signal.SIGINT)
  out, _ = p.communicate(timeout=10)
  assert time.monotonic() - t0 < 2.0 and p.returncode == 0
  assert "exited" in out and "POPEN" not in out


def test_current_is_newest_complete_install(root):
  assert ts.current() is None
  fake_install(root, "1.9.0", "1.10.0")
  (root / "bin" / "1.11.0").mkdir()  # half-finished swap: not complete
  (root / "bin" / "junk").mkdir()
  assert ts.current() == "1.10.0"


def test_pinned_version_is_the_floor(root, monkeypatch):
  fake_install(root, "1.0.0")
  calls = []
  monkeypatch.setattr(ts, "install", lambda v, sha=None, keep=None: calls.append((v, keep)) or fake_install(root, v))
  t = ts.Tailscale(FakeParams())
  assert t.ensure_installed(0.0)
  assert calls == [(tailscale.VERSION, "1.0.0")] and ts.current() == tailscale.VERSION


def test_older_install_keeps_running_while_floor_download_fails(root, monkeypatch):
  fake_install(root, "1.0.0")
  monkeypatch.setattr(ts, "install", lambda *a, **k: (_ for _ in ()).throw(OSError("offline")))
  t = ts.Tailscale(FakeParams())
  assert t.ensure_installed(0.0) and t.state.get("status", "") == ""


def test_daily_update_installs_newer_and_keeps_previous(root, monkeypatch):
  fake_install(root, tailscale.VERSION)
  newer = "99.0.0"
  monkeypatch.setattr(ts, "latest_release", lambda: (newer, "a" * 64))
  calls = []
  monkeypatch.setattr(ts, "install", lambda v, sha=None, keep=None: calls.append((v, sha, keep)) or fake_install(root, v))
  t = ts.Tailscale(FakeParams(IsOffroad=True))
  t.state = {"status": "connected"}
  t.check_update(0.0)
  t.check_update(ts.UPDATE_FIRST - 1)
  assert calls == []
  t.check_update(ts.UPDATE_FIRST)
  assert calls == [(newer, "a" * 64, tailscale.VERSION)] and ts.current() == newer
  t.check_update(ts.UPDATE_FIRST + 60)
  assert len(calls) == 1, "once a day"


def test_no_update_on_metered_driving_or_not_connected(root, monkeypatch):
  fake_install(root, tailscale.VERSION)
  monkeypatch.setattr(ts, "latest_release", lambda: pytest.fail("checked"))
  t = ts.Tailscale(FakeParams(NetworkMetered=True, IsOffroad=True))
  t.state = {"status": "connected"}
  t.check_update(0.0)
  t.check_update(ts.UPDATE_FIRST)
  t = ts.Tailscale(FakeParams())  # driving: IsOffroad is not set
  t.state = {"status": "connected"}
  t.check_update(0.0)
  t.check_update(ts.UPDATE_FIRST)
  t = ts.Tailscale(FakeParams(IsOffroad=True))
  t.state = {"status": "log in needed"}
  t.check_update(0.0)
  t.check_update(ts.UPDATE_FIRST)


def test_latest_release_parses_index_and_sha(monkeypatch):
  class R:
    def __init__(self, url):
      self.url = url
      self.text = "ab" * 32 + "  tailscale_1.200.0_arm64.tgz\n"

    def raise_for_status(self):
      pass

    def json(self):
      return {"TarballsVersion": "1.200.0"}
  monkeypatch.setattr(ts, "arch", lambda: "arm64")
  monkeypatch.setattr(ts.requests, "get", lambda url, **k: R(url))
  assert ts.latest_release() == ("1.200.0", "ab" * 32)


def test_broken_update_is_rolled_back(root, monkeypatch):
  fake_install(root, tailscale.VERSION, "99.0.0")
  monkeypatch.setattr(ts, "STATE_DIR", root / "state")
  monkeypatch.setattr(ts, "LOG", root / "log")
  started = []
  monkeypatch.setattr(ts.subprocess, "Popen", lambda args, **k: started.append(args[0]) or DeadProc())
  t = ts.Tailscale(FakeParams())
  now = 0.0
  for _ in range(2 * ts.ROLLBACK_DEATHS + 1):  # each death: one call sees it, a later one starts again
    t.ensure_daemon(now)
    now = max(now + 1, t.next_start)
  assert "99.0.0" in started[0] and ts.current() == tailscale.VERSION
  assert tailscale.VERSION in started[-1] and "99.0.0" in t.rolled_back
  for _ in range(10):  # the pinned version is never removed
    t.ensure_daemon(now)
    now = max(now + 1, t.next_start)
  assert ts.current() == tailscale.VERSION


def test_folder_is_private(root, monkeypatch):
  fake_install(root, tailscale.VERSION)
  monkeypatch.setattr(ts, "STATE_DIR", root / "state")
  monkeypatch.setattr(ts, "LOG", root / "log")
  monkeypatch.setattr(ts.subprocess, "Popen", lambda *a, **k: DeadProc())
  root.chmod(0o755)
  ts.Tailscale(FakeParams()).ensure_daemon(0.0)
  assert root.stat().st_mode & 0o777 == 0o700 and (root / "state").stat().st_mode & 0o777 == 0o700


def test_restarts_from_a_newly_installed_version(root, monkeypatch):
  fake_install(root, tailscale.VERSION)
  monkeypatch.setattr(ts, "STATE_DIR", root / "state")
  monkeypatch.setattr(ts, "LOG", root / "log")

  class LiveProc:
    returncode = None

    def poll(self):
      return self.returncode

    def terminate(self):
      self.returncode = 0

    def wait(self, timeout=None):
      return 0
  started = []
  monkeypatch.setattr(ts.subprocess, "Popen", lambda args, **k: started.append(args[0]) or LiveProc())
  monkeypatch.setattr(ts, "cli", StatusCli({"BackendState": "Running"}))
  params = FakeParams()  # driving: IsOffroad is not set
  t = ts.Tailscale(params)
  t.step(0.0)
  fake_install(root, "99.0.0")
  t.step(2.0)
  assert len(started) == 1, "no restart while driving"
  params.put("IsOffroad", True)
  t.step(4.0)
  assert len(started) == 2 and "99.0.0" in started[1]


def test_summary_for_sunnylink_never_has_the_login_url():
  t = ts.Tailscale(FakeParams())
  t.publish(status="log in needed", auth_url="https://login.tailscale.com/a/secret")
  assert t.params.values["TailscaleSummary"] == "log in needed"
  t.publish(status="connected", ip="100.1.2.3", name="comma-x.ts.net")
  assert t.params.values["TailscaleSummary"] == "connected · 100.1.2.3 · comma-x.ts.net"
  t.stop()
  assert "TailscaleSummary" not in t.params.values and "TailscaleState" not in t.params.values


def test_sunnylink_cannot_write_tailscale_params():
  from openpilot.sunnypilot.sunnylink.athena.params_guard import BLOCKED_PARAMS
  assert {"TailscaleEnabled", "TailscaleLogout", "TailscaleState", "TailscaleSummary"} <= BLOCKED_PARAMS
