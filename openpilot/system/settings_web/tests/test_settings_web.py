import ipaddress
import json
import socket
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from types import SimpleNamespace
from unittest import mock
import pytest

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
import openpilot.system.settings_web.settings_web as sw
from openpilot.system.ui.lib.wifi_manager import ConnectStatus

MAZDA_CAPS = {"brand": "mazda", "has_longitudinal_control": True, "alpha_long_available": True, "torque_allowed": True, "steer_control_type": "torque"}


class TestSettingsWeb(OpenpilotTestCase):
  def setup_method(self):
    sw.params = self.params = Params()
    self.params.put_bool("IsOffroad", True, block=True)
    self.params.put_bool("IsEngaged", False, block=True)
    sw.APP = self.app = sw.App()
    self.app.metadata()
    self.app._caps = dict(MAZDA_CAPS)
    self.app._caps_t = float("inf")  # keep the test caps

  def _car_on(self, engaged=False):
    # engaged = openpilot engaged or MADS steering, as App.watch_controls reports it
    self.params.put_bool("IsOffroad", False, block=True)
    self.params.put_bool("IsEngaged", engaged, block=True)
    self.app.engaged = lambda: engaged

  # ---- rules ----
  def test_rule_semantics(self):
    ctx = {"values": {"IsOffroad": False, "IsEngaged": True, "A": 2, "B": True}, "caps": {"brand": "mazda"}}
    assert not sw.eval_rule({"type": "offroad_only"}, ctx)
    assert not sw.eval_rule({"type": "not_engaged"}, ctx)
    assert sw.eval_rule({"type": "capability", "field": "brand", "equals": "mazda"}, ctx)
    assert sw.eval_rule({"type": "param", "key": "B", "equals": True}, ctx)
    assert sw.eval_rule({"type": "param_compare", "key": "A", "op": ">", "value": 0}, ctx)
    assert not sw.eval_rule({"type": "param_compare", "key": "Missing", "op": ">", "value": 0}, ctx)
    assert sw.eval_rule({"type": "not", "condition": {"type": "offroad_only"}}, ctx)
    assert sw.eval_rule({"type": "any", "conditions": [{"type": "offroad_only"}, {"type": "param", "key": "B", "equals": True}]}, ctx)
    assert not sw.eval_rule({"type": "all", "conditions": [{"type": "offroad_only"}, {"type": "param", "key": "B", "equals": True}]}, ctx)
    assert not sw.eval_rule({"type": "made_up"}, ctx)  # fail closed

  # ---- writes ----
  def test_toggle_write_offroad(self):
    ok, msg = self.app.set_value("MazdaTjaButton", True)
    assert ok, msg
    assert self.params.get_bool("MazdaTjaButton")
    ok, _ = self.app.set_value("MazdaTjaButton", False)
    assert ok and not self.params.get_bool("MazdaTjaButton")

  def test_remote_cache_bounded(self):
    sw._remote_cache.clear(); sw._key_locks.clear()
    for i in range(sw.CACHE_MAX * 2):
      assert sw._cached(("video", "svc", f"r{i}"), 60, lambda i=i: i) == i
    assert len(sw._remote_cache) <= sw.CACHE_MAX + 1 and len(sw._key_locks) <= sw.CACHE_MAX + 1
    assert sw._cached(("video", "svc", f"r{sw.CACHE_MAX * 2 - 1}"), 60, lambda: "refetched") == sw.CACHE_MAX * 2 - 1  # newest kept

  def test_update_request_only_via_software_page(self):
    for v in (1, 2, 3, 5):  # check / download / install / confirm: the Software page has the parked checks
      ok, msg = self.app.set_value("UpdateRequest", v)
      assert not ok and "Software" in msg

  def test_car_on_settings_changeable_while_driving(self):
    self._car_on(engaged=True)
    ok, msg = self.app.set_value("MazdaTjaButton", True)  # offroad_only on the C4 screen; the phone may
    assert ok, msg
    assert self.params.get_bool("MazdaTjaButton")

  def test_restart_and_control_settings_locked_while_engaged(self):
    self._car_on(engaged=True)
    for key in ("AlphaLongitudinalEnabled", "RecordFront", "OffroadModeRequested", "LateralManeuverMode", "LongitudinalManeuverMode"):
      ok, msg = self.app.set_value(key, True)
      assert not ok and "Disengage" in msg, (key, msg)
      assert not self.params.get_bool(key), key

  def test_offroad_mode_exit_with_car_on(self):
    # forced offroad with the ignition on: IsOffroad, and engaged() fails closed (no selfdriveState)
    self.params.put_bool("OffroadModeRequested", True, block=True)
    self.params.put_bool("IsOffroad", True, block=True)
    self.app.engaged = lambda: True
    ok, msg = self.app.set_value("OffroadModeRequested", True)  # entering again stays locked
    assert not ok, msg
    for bad in ("false", 0, None):  # only a real off request is let through
      assert not self.app.set_value("OffroadModeRequested", bad)[0], bad
    assert self.params.get_bool("OffroadModeRequested")
    ok, msg = self.app.set_value("OffroadModeRequested", False)
    assert ok, msg
    assert not self.params.get_bool("OffroadModeRequested")
    self._car_on(engaged=True)  # onroad and engaged: entering still refused
    ok, msg = self.app.set_value("OffroadModeRequested", True)
    assert not ok and "Disengage" in msg, msg

  def test_offroad_mode_request_withdrawn_while_engaged(self):
    # requested while driving, not applied yet (still onroad and engaged): the phone can take the request back
    self._car_on(engaged=True)
    self.params.put_bool("OffroadModeRequested", True, block=True)
    for bad in ("false", 0, None):
      assert not self.app.set_value("OffroadModeRequested", bad)[0], bad
    ok, msg = self.app.set_value("OffroadModeRequested", False)
    assert ok, msg
    assert not self.params.get_bool("OffroadModeRequested")
    ok, msg = self.app.set_value("OffroadModeRequested", True)  # asking again while engaged stays refused
    assert not ok and "Disengage" in msg, msg

  def test_restart_settings_allowed_car_on_not_engaged(self):
    self._car_on(engaged=False)
    ok, msg = self.app.set_value("RecordFront", True)
    assert ok, msg

  def test_engaged_fails_closed(self):
    app = sw.App()
    self.params.put_bool("IsOffroad", True, block=True)
    assert not app.engaged()
    self.params.put_bool("IsOffroad", False, block=True)
    assert app.engaged()  # car on, no fresh selfdriveState
    app._ctl_t, app._ctl_engaged = sw.time.monotonic(), False
    assert not app.engaged()
    app._ctl_t -= sw.ENGAGED_STALE_S + 1
    assert app.engaged()

  def test_policy_in_schema(self):
    txt = json.dumps(self.app._schema)
    assert '"offroad_only"' not in txt and '"blocked"' not in txt and "attestation" not in txt
    for key in ("LateralManeuverMode", "OffroadModeRequested", "AlphaLongitudinalEnabled"):
      item = self.app._index[key]["item"]
      assert {"type": "not_engaged"} in item["enablement"], key
    assert self.app._index["SshEnabled"]["item"]["confirm"]

  def test_capability_gate(self):
    self.app._caps = {**MAZDA_CAPS, "brand": "toyota"}
    ok, _ = self.app.set_value("MazdaTjaButton", True)
    assert not ok

  def test_rejects_unknown_blocked_info_and_bad_types(self):
    assert not self.app.set_value("DongleId", "x")[0]          # not in schema
    assert not self.app.set_value("UpdaterState", "idle")[0]   # info widget
    assert not self.app.set_value("MazdaTjaButton", 1)[0]      # toggle needs a bool
    assert not self.app.set_value("LongitudinalPersonality", 7)[0]  # not an option
    assert not self.app.set_value("LongitudinalPersonality", True)[0]

  def test_numeric_range_and_step(self):
    self.params.put_bool("BlinkerPauseLateralControl", True, block=True)
    assert not self.app.set_value("BlinkerMinLateralControlSpeed", 9999)[0]
    assert not self.app.set_value("BlinkerMinLateralControlSpeed", "abc")[0]
    ok, msg = self.app.set_value("BlinkerMinLateralControlSpeed", 22)
    assert ok, msg
    assert self.params.get("BlinkerMinLateralControlSpeed") == 20  # snapped to step 5

  def test_every_schema_item_is_indexed(self):
    keys = set()

    def walk(x):
      if isinstance(x, dict):
        if "key" in x and "widget" in x:
          keys.add(x["key"])
        for v in x.values():
          walk(v)
      elif isinstance(x, list):
        for v in x:
          walk(v)
    walk(self.app._schema)
    assert keys == set(self.app._index)

  def test_client_allowed(self):
    ifaces = [ipaddress.ip_interface("192.168.43.1/24")]  # hotspot only
    calls = []
    orig = sw.local_networks
    sw.local_networks = lambda: calls.append(1) or list(ifaces)
    try:
      sw.refresh_networks()
      assert sw.client_allowed("192.168.43.20")
      assert sw.client_allowed("127.0.0.1")
      assert not sw.client_allowed("8.8.8.8")
      assert not sw.client_allowed("100.64.1.1")  # CGNAT / tailscale
      n = len(calls)
      assert not sw.client_allowed("10.0.0.5") and len(calls) == n  # e.g. a carrier LTE peer; just checked: no new lookup
      # the C4 joins home Wi-Fi: a phone there gets in at once (not after the 30 s address check), at most one lookup per 3 s
      ifaces.append(ipaddress.ip_interface("192.168.1.254/24"))
      sw._nets_t -= sw.NETS_RECHECK_S + 1
      assert sw.client_allowed("192.168.1.30") and len(calls) == n + 1
      assert not sw.client_allowed("10.0.0.5") and len(calls) == n + 1
    finally:
      sw.local_networks = orig

  def test_host_allowed(self):
    for ok_host in ("192.168.43.1:8088", "localhost:8088", "comma-abc.local:8088", "[::1]:8088", "10.0.0.2"):
      assert sw.host_allowed(ok_host), ok_host
    for bad in ("evil.example.com", "evil.example.com:8088", "", None):
      assert not sw.host_allowed(bad), bad

  def test_remote_access_and_models_changeable(self):
    self.params.put_bool("ShowAdvancedControls", True, block=True)
    for key in ("EnableCopyparty", "AdbEnabled", "SshEnabled", "NeuralNetworkLateralControl"):
      ok, msg = self.app.set_value(key, True)
      assert ok, (key, msg)
      assert self.params.get_bool(key), key

  def test_review2_locks(self):
    self._car_on(engaged=True)
    for key in ("JoystickDebugMode", "TorqueParamsOverrideEnabled", "MadsUnifiedEngagementMode"):
      ok, msg = self.app.set_value(key, True)
      assert not ok and "Disengage" in msg, (key, msg)

  def test_exclusive_test_modes(self):
    self.app._caps = {**MAZDA_CAPS, "is_development": True}
    assert self.app.set_value("LateralManeuverMode", True)[0]
    assert self.app.set_value("JoystickDebugMode", True)[0]
    assert self.params.get_bool("JoystickDebugMode") and not self.params.get_bool("LateralManeuverMode")

  def test_adb_needs_car_off_and_startup_note(self):
    self._car_on(engaged=False)
    ok, msg = self.app.set_value("AdbEnabled", True)
    assert not ok and not self.params.get_bool("AdbEnabled")
    ok, msg = self.app.set_value("MazdaTjaButton", True)
    assert ok and msg == "Applies next drive"

  def test_tighten_negation(self):
    sch = {"panels": [{"sections": [{"items": [{"key": "X", "widget": "toggle", "enablement": [
      {"type": "offroad_only"}, {"type": "not", "condition": {"type": "offroad_only"}}]}]}]}]}
    sw.tighten(sch, set())
    rules = sch["panels"][0]["sections"][0]["items"][0]["enablement"]
    ctx = {"values": {"IsOffroad": False}, "caps": {}}
    assert sw.eval_rule(rules[0], ctx) and sw.eval_rule(rules[1], ctx)  # both mean "no restriction" now

  def test_software_refusals(self):
    sw._signal_updater = lambda sig: True
    self.params.put("UpdaterAvailableBranches", "", block=True)
    assert not sw.software_action({"action": "branch", "branch": ""})[0]
    self.params.put_bool("DisableUpdates", True, block=True)
    assert not sw.software_action({"action": "check"})[0]
    self.params.put_bool("DisableUpdates", False, block=True)
    self._car_on()
    assert sw.software_action({"action": "check"})[0]
    assert not sw.software_action({"action": "download"})[0]  # onroad: hotspot/cellular

  # ---- software update ----
  def test_software_actions(self):
    signals = []
    sw._signal_updater = lambda sig: signals.append(sig) or True
    self.params.put("UpdaterCommitList", [{"sha": "a" * 40, "date": "Dec 06", "title": "new"}, {"sha": "b" * 40, "date": "Dec 05", "title": "old"}], block=True)
    self.params.put("UpdaterAvailableBranches", "develop,master", block=True)
    assert sw.software_action({"action": "check"})[0] and signals[-1] == "SIGUSR1"
    assert sw.software_action({"action": "download"})[0] and signals[-1] == "SIGHUP"
    assert not sw.software_action({"action": "install"})[0]  # nothing downloaded
    self.params.put_bool("UpdateAvailable", True, block=True)
    self._car_on()
    ok, msg = sw.software_action({"action": "install"})
    assert not ok and "Park" in msg and not self.params.get_bool("DoReboot")
    assert not sw.software_action({"action": "rollback"})[0]
    self.params.put_bool("IsOffroad", True, block=True)
    assert sw.software_action({"action": "install"})[0] and self.params.get_bool("DoReboot")
    self.params.put_bool("DoReboot", False, block=True)
    self.params.put("UpdaterRollbackDescription", "x / develop / c477c44 / Dec 05 - not possible: no previous version", block=True)
    assert not sw.software_action({"action": "rollback"})[0] and not self.params.get_bool("DoReboot")
    assert not sw.software_action({"action": "pin", "sha": "c" * 40})[0]
    assert sw.software_action({"action": "pin", "sha": "b" * 40})[0] and self.params.get("UpdaterTargetCommit") == "b" * 40
    assert sw.software_action({"action": "latest"})[0] and not self.params.get("UpdaterTargetCommit")
    assert not sw.software_action({"action": "branch", "branch": "evil; rm -rf /"})[0]
    assert sw.software_action({"action": "branch", "branch": "master"})[0] and self.params.get("UpdaterTargetBranch") == "master"
    assert not sw.software_action({"action": "nope"})[0]

  def test_int_backed_toggle(self):
    ok, msg = self.app.set_value("BlinkerPauseLateralControl", True)
    assert ok, msg
    assert self.params.get("BlinkerPauseLateralControl") == 1
    ok, msg = self.app.set_value("BlinkerPauseLateralControl", False)
    assert ok, msg
    assert self.params.get("BlinkerPauseLateralControl") == 0

  # ---- http ----
  def test_http_flow(self):
    srv = ThreadingHTTPServer(("127.0.0.1", 0), sw.Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"
    try:
      def req(path, body=None, headers=None):
        h = {"Content-Type": "application/json", "X-C4": "1"} if body is not None else {}
        h.update(headers or {})
        r = urllib.request.Request(base + path, data=json.dumps(body).encode() if body is not None else None, headers=h)
        try:
          with urllib.request.urlopen(r) as resp:
            return resp.status, json.loads(resp.read() or b"{}"), resp.headers
        except urllib.error.HTTPError as e:
          raw = e.read()
          return e.code, (json.loads(raw) if raw.startswith(b"{") else {}), e.headers

      code, st, _ = req("/api/state")
      assert code == 200 and "MazdaTjaButton" in st["values"]
      code, _, _ = req("/api/network?tz=America%2FChicago")
      assert code == 200 and self.params.get("SettingsWebTimeZone") == "America/Chicago"
      # the app page goes compressed when the browser can take it (opens faster), plain otherwise; pictures as they are
      import gzip
      plain = open(sw.os.path.join(sw.STATIC_DIR, "index.html"), "rb").read().replace(b"__C4V__", sw.ui_version().encode())
      assert b"/app.js?v=" + sw.ui_version().encode() in plain and b"__C4V__" not in plain
      for hdrs, enc in (({"Accept-Encoding": "gzip, deflate, br"}, "gzip"), ({}, None)):
        with urllib.request.urlopen(urllib.request.Request(base + "/", headers=hdrs)) as resp:
          raw = resp.read()
          assert resp.headers.get("Content-Encoding") == enc and (gzip.decompress(raw) if enc else raw) == plain
          assert enc is None or len(raw) < len(plain) / 2
          assert resp.headers.get("X-C4-UI") == sw.ui_version() == st["ui"]  # the kept copy on the phone knows its version (sw.js)
      # the app's code: kept by the phone for good under its own version, never under an old one
      for v, cc in ((sw.ui_version(), "immutable"), ("old", "no-store")):
        with urllib.request.urlopen(urllib.request.Request(base + "/app.js?v=" + v, headers={"Accept-Encoding": "gzip"})) as resp:
          assert gzip.decompress(resp.read()).startswith(b'"use strict"') and cc in resp.headers.get("Cache-Control")
          assert resp.headers.get("X-C4-UI") == sw.ui_version()  # what it really is: sw.js keeps it only under that version
      with urllib.request.urlopen(urllib.request.Request(base + "/icon.png", headers={"Accept-Encoding": "gzip"})) as resp:
        assert resp.headers.get("Content-Encoding") is None and resp.read()[:4] == b"\x89PNG" and resp.headers.get("X-C4-UI") is None
      # drive page data: checked names, parked only
      assert req("/api/segdata?route=../x&seg=1")[0] == 400 and req("/api/segdata?route=0000000b--1234567890&seg=-1")[0] == 400
      assert req("/api/segdata?route=0000000b--1234567890&seg=1")[0] == 404 and req("/api/segdata?route=0000000b--1234567890")[0] == 404
      assert req("/api/tile/dark/3/1/x")[0] == 404 and req("/api/tile/dark/3/1")[0] == 404 and req("/api/tile/../../3/1/2")[0] == 404
      assert req("/api/local/0000000b--1234567890--1/qlog.zst")[0] == 404 and req("/api/local/..%2F..%2Fetc/rlog.zst")[0] == 404
      self.params.put_bool("IsOffroad", False, block=True)
      assert req("/api/segdata?route=0000000b--1234567890&seg=1")[0] == 409
      code, lists, _ = req("/api/segdata?route=0000000b--1234567890&only=segs")  # the video's segment list works while driving
      assert code == 200 and lists == {"segs": [], "vsegs": []}
      assert req("/api/local/0000000b--1234567890--1/rlog.zst")[0] == 409  # no 50 MB log reads while driving
      self.params.put_bool("IsOffroad", True, block=True)
      # missing CSRF header
      assert req("/api/set", {"key": "MazdaTjaButton", "value": True}, headers={"X-C4": "0"})[0] == 403
      code, r, _ = req("/api/set", {"key": "MazdaTjaButton", "value": True})
      assert code == 200 and r["ok"] and r["state"]["values"]["MazdaTjaButton"] is True
      # wrong Host (DNS rebinding)
      assert req("/api/session", headers={"Host": "evil.example.com"})[0] == 403

      # a rejected POST's body must not run as a second keep-alive request
      inner = "POST /api/set HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Type: application/json\r\nX-C4: 1\r\nContent-Length: 16\r\n\r\n{\"key\":\"x\",\"v\":1}"
      outer = (f"POST /api/set HTTP/1.1\r\nHost: 127.0.0.1\r\nContent-Type: text/plain\r\nContent-Length: {len(inner)}\r\n\r\n{inner}")
      with socket.create_connection(srv.server_address, timeout=3) as sock:
        sock.sendall(outer.encode())
        data = b""
        try:
          while True:
            chunk = sock.recv(65536)
            if not chunk:
              break
            data += chunk
        except TimeoutError:
          pass
      assert data.count(b"HTTP/1.1 ") == 1, data
    finally:
      srv.shutdown()
      srv.server_close()

  def test_scan_drives_and_konik_switch(self):
    import os
    import tempfile
    root = tempfile.mkdtemp()
    for seg in range(2):
      d = os.path.join(root, f"00000007--8d2a24e49b--{seg}")
      os.makedirs(d)
      for n in ("qlog.zst", "qcamera.ts", "rlog.zst"):
        with open(os.path.join(d, n), "wb") as f:
          f.write(b"x" * 10)
    os.setxattr(os.path.join(root, "00000007--8d2a24e49b--0", "qlog.zst"), "user.upload", b"1")
    os.setxattr(os.path.join(root, "00000007--8d2a24e49b--0", "qlog.zst"), "user.konik.upload", b"1")
    os.environ["LOG_ROOT"] = root
    sw._drives_cache = (-1e9, [])
    try:
      (d,) = sw.scan_drives()
    finally:
      del os.environ["LOG_ROOT"]
    assert d["route"] == "00000007--8d2a24e49b" and d["segments"] == 2 and d["bytes"] == 60
    now = os.stat(os.path.join(root, "00000007--8d2a24e49b--0")).st_mtime
    assert abs(now - d["start"] - 60) < 1 and abs(now - d["end"]) < 1  # a folder's time is the end of its minute
    assert (d["comma_qlog_done"], d["konik_done"], d["konik_total"]) == (1, 1, 6)
    assert sw.cloud_action({"action": "konik_backups", "enabled": True})[0] and self.params.get_bool("KonikUploadsEnabled")
    assert not sw.cloud_action({"action": "konik_backups", "enabled": "yes"})[0]
    assert not sw.cloud_action({"action": "pair", "service": "evil"})[0]
    sw._paired["comma"] = (sw.time.monotonic(), True)
    ok, msg, _ = sw.cloud_action({"action": "pair", "service": "comma"})
    assert not ok and "Already paired" in msg

  def test_pair_unknown_state_checks_first(self, monkeypatch):
    sw._paired.pop("comma", None)
    monkeypatch.setattr(sw, "_api", lambda svc, path, user=False: (_ for _ in ()).throw(RuntimeError("offline")))
    ok, msg, _ = sw.cloud_action({"action": "pair", "service": "comma"})
    assert not ok and "Can't check" in msg  # unknown: no link handed out
    monkeypatch.setattr(sw, "_api", lambda svc, path, user=False: {"is_paired": True})
    ok, msg, _ = sw.cloud_action({"action": "pair", "service": "comma"})
    assert not ok and "Already paired" in msg and sw._paired["comma"][1] is True

  def test_token_with_jwt_prefix(self):
    ok, msg, _ = sw.cloud_action({"action": "token", "service": "konik", "token": " JWT eyJhbGciOi.abc.def "})
    assert ok, msg
    assert self.params.get("SettingsWebKonikToken") == "eyJhbGciOi.abc.def"
    assert not sw.cloud_action({"action": "token", "service": "konik", "token": "two words"})[0]

  def test_sensitive_params_not_logged(self):
    dont_log = set(self.params.all_keys(0x20))  # DONT_LOG (common/params.h); logger.cc copies every other param into initData
    for k in ("SettingsWebNetRequest", "SettingsWebNetStatus", "SettingsWebKonikToken", "SettingsWebCommaToken", "MapboxToken"):
      assert k.encode() in dont_log or k in dont_log, k

  # ---- network / hotspot ----
  def test_usage_day_in_phone_time_zone(self):
    # the C4 clock is UTC: Mon 2026-12-07 23:00 CST = Tue 05:00 UTC must count as Monday
    t = 1796706000.0
    assert sw.local_day(t) == time.strftime("%Y-%m-%d", time.localtime(t))  # no zone sent yet: C4 local time
    sw.set_time_zone("America/Chicago")
    assert self.params.get("SettingsWebTimeZone") == "America/Chicago"
    assert sw.local_day(t) == "2026-12-07" and sw.local_day(t + 3600) == "2026-12-08"  # midnight CST
    assert sw.local_day(1783051200.0) == "2026-07-02"  # 2026-07-02 23:00 CDT (daylight time)
    for bad in ("", "Not/AZone", "../../etc/passwd", "/etc/localtime", "x" * 80):
      sw.set_time_zone(bad)
      assert self.params.get("SettingsWebTimeZone") == "America/Chicago"
    m = sw.UsageMeter("SettingsWebDataUsage")
    m.sample(0, 0, False, sw.local_day(t), "b")
    m.sample(100, 50, False, sw.local_day(t), "b")
    assert m.days() == {"2026-12-07": [100, 50, 0, 0]}

  def test_network_action_and_bridge(self):
    from openpilot.selfdrive.ui.mici.layouts.settings.network import phone_bridge
    assert not sw.network_action({"op": "tethering", "value": True})[0]  # C4 UI bridge not up yet
    self.params.put("SettingsWebNetStatus", {"active": False}, block=True)
    assert not sw.network_action({"op": "password", "value": "short"})[0]
    assert not sw.network_action({"op": "band", "value": "6g"})[0]
    assert not sw.network_action({"op": "metered", "value": True})[0]
    assert not sw.network_action({"op": "password", "value": "pässwörd-éé"})[0]  # WPA needs plain ASCII
    assert sw.network_action({"op": "band", "value": "a"})[0]
    assert sw.network_action({"op": "password", "value": "longenough"})[0]
    queue = self.params.get("SettingsWebNetRequest")
    assert [r["op"] for r in queue] == ["band", "password"] and queue[0]["id"] < queue[1]["id"]  # both kept, in order
    req = queue[0]

    calls = []

    class FakeWM:
      def set_ipv4_forward(self, v): calls.append(("f", v))
      def set_tethering_active(self, v): calls.append(("t", v))
      def set_tethering_band(self, v): calls.append(("b", v))
      def set_tethering_password(self, v): calls.append(("p", v))
      def set_current_network_metered(self, v): calls.append(("m", int(v)))
    wm = FakeWM()
    assert phone_bridge.apply_request(wm, req) and calls == [("b", "a")]
    assert phone_bridge.apply_request(wm, {"op": "password", "value": "longenough"})
    assert not phone_bridge.apply_request(wm, {"op": "password", "value": "x"})
    assert not phone_bridge.apply_request(wm, {"op": "evil", "value": 1})
    assert not phone_bridge.apply_request(wm, {"op": "password", "value": "émojis🙂🙂🙂"})
    calls.clear()
    assert phone_bridge.apply_request(wm, {"op": "tethering", "value": True})
    assert calls[0][0] == "f" and calls[1] == ("t", True)  # forwarding set before the hotspot starts
    assert phone_bridge.apply_request(wm, {"op": "metered", "value": 1}) and calls[-1] == ("m", 1)

  def test_bluetooth_switch(self):
    from openpilot.sunnypilot.sunnylink.athena.params_guard import remote_write_refusal
    for on in (False, True):
      assert sw.network_action({"op": "bluetooth", "value": on})[0]  # needs no C4 screen
      assert self.params.get_bool("BluetoothAllowed") is on and sw.network_state(True)["bluetooth"]["on"] is on
    for bad in (0, 1, "false", None):
      assert not sw.network_action({"op": "bluetooth", "value": bad})[0]
    assert self.params.get_bool("BluetoothAllowed")
    assert remote_write_refusal(self.params, "BluetoothAllowed")  # still not for sunnylink

  def test_bluetooth_connect_phone(self):
    from openpilot.sunnypilot.system.ble import connect_phone as cp
    def wait_for(f):
      end = time.monotonic() + 3
      while not f():
        assert time.monotonic() < end
        time.sleep(0.01)

    def act(op, v=None):
      return sw.network_action({"op": op, "value": v})[0]

    def req():
      return self.params.get(cp.REQUEST_KEY)

    def win(seq, **k):
      window = {"seq": seq, "state": "open", "code": "12344321", "deadline": time.monotonic() + 60, "held": False}
      self.params.put(cp.WINDOW_KEY, window | k, block=True)

    self.params.put_bool("BluetoothAllowed", False, block=True)
    assert not act("bt_connect") and req() is None
    self.params.put_bool("BluetoothAllowed", True, block=True)
    win(5)  # opened on the C4 screen: not shown, not taken over, not cancelled
    assert not act("bt_connect") and sw.bluetooth_state()["window"] is None
    assert act("bt_cancel") and req() is None
    self.params.remove(cp.WINDOW_KEY)
    assert act("bt_connect")
    wait_for(lambda: req() and req()["action"] == "open")
    seq = req()["seq"]
    self.params.remove(cp.REQUEST_KEY)
    win(seq)
    w = sw.bluetooth_state()["window"]
    assert w["code"] == "12344321" and 55 <= w["left"] <= 60 and w["check"] == ""
    assert not act("bt_allow", "") and req() is None  # nobody waits yet
    win(seq, held=True, prompt={"step": "allow", "check": "123 456"})
    assert not act("bt_allow", "999 999") and req() is None  # another phone's code
    assert act("bt_allow", "123 456")
    wait_for(lambda: req() and req()["action"] == "allow")
    self.params.remove(cp.REQUEST_KEY)
    assert act("bt_cancel")
    wait_for(lambda: req() and req()["action"] == "cancel")

  def test_bluetooth_phones(self):
    from openpilot.sunnypilot.system.ble import connect_phone as cp, grants
    grants.save(self.params, [{"spki": k, "static": "s", "name": n, "added": 1, "last_seen": 2} for k, n in (("a", "Phone A"), ("b", "Phone B"))])
    self.params.put(cp.STATUS_KEY, {"enabled": True, "connected": 1, "phones": 2, "connected_phones": ["b"]}, block=True)
    self.params.put_bool("BluetoothAllowed", True, block=True)

    def names():
      return [(p["name"], p["connected"]) for p in sw.bluetooth_state()["phones"]]

    assert names() == [("Phone A", False), ("Phone B", True)]
    self.params.put_bool("BluetoothAllowed", False, block=True)
    assert names() == [("Phone A", False), ("Phone B", False)]  # a status left from before it was turned off
    assert not sw.network_action({"op": "bt_remove", "value": "zz"})[0]
    assert sw.network_action({"op": "bt_remove", "value": "a"})[0] and [n for n, _ in names()] == ["Phone B"]

  def test_wifi_scan_list(self):
    from openpilot.selfdrive.ui.mici.layouts.settings.network import phone_bridge
    from openpilot.system.ui.lib.wifi_manager import Network, SecurityType
    nets = [Network("cafe", 70, SecurityType.OPEN, False), Network("home", 80, SecurityType.WPA, False),
            Network("office", 60, SecurityType.UNSUPPORTED, False), Network("own", 100, SecurityType.WPA, True)]
    assert phone_bridge.scan_wifi(SimpleNamespace(scan=lambda: nets)) == [{"ssid": "home", "signal": 80, "secure": True},
                                                                         {"ssid": "cafe", "signal": 70, "secure": False}]

  def _picker(self, works=(), saved=("home", "phone"), current="home", on_station=False):
    from openpilot.selfdrive.ui.mici.layouts.settings.network import phone_bridge
    from openpilot.system.ui.lib.wifi_manager import ConnectStatus, WifiState

    class FakeWM:
      _tethering_ssid = "own"

      def __init__(self):
        self.calls, self.saved = [], set(saved)
        self.ready = threading.Event()
        self.ready.set()
        self.wifi_state = WifiState(current, ConnectStatus.CONNECTED if current else ConnectStatus.DISCONNECTED)

      @property
      def connected_ssid(self): return self.wifi_state.ssid if self.wifi_state.status == ConnectStatus.CONNECTED else None
      def is_connection_saved(self, ssid): return ssid in self.saved
      def tethering_on_station(self): return on_station
      def _go(self, ssid):
        self.wifi_state = WifiState(ssid, ConnectStatus.CONNECTING)
        end = WifiState(ssid, ConnectStatus.CONNECTED) if ssid in works else WifiState()
        threading.Timer(0.03, lambda: setattr(self, "wifi_state", end)).start()
      def activate_connection(self, ssid):
        self.calls.append(("activate", ssid))
        self._go(ssid)
      def connect_to_network(self, ssid, password):
        self.calls.append(("connect", ssid, password))
        self.saved.add(ssid)
        self._go(ssid)
      def forget_connection(self, ssid):
        self.calls.append(("forget", ssid))
        self.saved.discard(ssid)
    wm = FakeWM()
    return wm, phone_bridge.WifiPicker(wm, join_timeout=1.0, poll=0.01)

  def _join(self, picker, ssid, password=""):
    ok = picker.request({"op": "join", "value": {"ssid": ssid, "password": password}})
    t0 = time.monotonic()
    while ok and picker.join["state"] == "joining" and time.monotonic() - t0 < 5:
      time.sleep(0.01)
    return ok

  def test_wifi_join(self):
    wm, p = self._picker(works=("home", "phone", "new"))
    assert self._join(p, "new", "longenough") and p.join == {"ssid": "new", "state": "joined"} and wm.calls == [("connect", "new", "longenough")]
    wm, p = self._picker(works=("home", "phone"))
    assert self._join(p, "phone", "typed-anyway") and p.join["state"] == "joined"
    assert wm.calls == [("activate", "phone")]  # a saved profile is never deleted and added again
    wm, p = self._picker()
    assert self._join(p, "home") and p.join["state"] == "joined" and wm.calls == []  # already on it

  def test_wifi_join_fails_goes_back(self):
    wm, p = self._picker(works=("home",))
    assert self._join(p, "new", "wrongpassword")
    assert p.join == {"ssid": "new", "state": "failed"} and wm.connected_ssid == "home"
    assert wm.calls == [("connect", "new", "wrongpassword"), ("forget", "new"), ("activate", "home")]
    wm, p = self._picker(works=("home",))
    assert self._join(p, "phone") and wm.connected_ssid == "home"
    assert wm.calls == [("activate", "phone"), ("activate", "home")] and "phone" in wm.saved  # out of range: stays saved
    wm, p = self._picker(current=None)
    assert self._join(p, "phone") and p.join == {"ssid": "phone", "state": "failed"}

  def test_wifi_join_during_scan(self):
    from openpilot.selfdrive.ui.mici.layouts.settings.network import phone_bridge
    wm, p = self._picker(works=("phone",))
    go = threading.Event()
    with mock.patch.object(phone_bridge, "scan_wifi", side_effect=lambda wm: go.wait(5) and []):
      assert p.request({"op": "scan"}) and p.request({"op": "join", "value": {"ssid": "phone", "password": ""}})
      assert not p.request({"op": "join", "value": {"ssid": "home", "password": ""}})
      assert p.state()["join"]["state"] == "joining" and wm.calls == []  # shown at once, runs after the scan
      go.set()
      t0 = time.monotonic()
      while p.join["state"] == "joining" and time.monotonic() - t0 < 5:
        time.sleep(0.01)
    assert p.join == {"ssid": "phone", "state": "joined"} and wm.calls == [("activate", "phone")]

  def test_wifi_join_never_ends(self):
    from openpilot.system.ui.lib.wifi_manager import WifiState
    wm, p = self._picker(works=("home",))
    go = wm._go
    wm._go = lambda ssid: setattr(wm, "wifi_state", WifiState("new", ConnectStatus.CONNECTING)) if ssid == "new" else go(ssid)
    assert self._join(p, "new", "longenough") and p.join["state"] == "failed"  # the time is up
    assert wm.calls[1:] == [("forget", "new"), ("activate", "home")] and wm.connected_ssid == "home"

  def test_wifi_join_refused(self):
    from openpilot.selfdrive.ui.mici.layouts.settings.network import phone_bridge
    _, p = self._picker(works=("new",))
    assert not self._join(p, "own") and p.join["state"] == "failed"  # a refusal shows too
    assert not p.request({"op": "join", "value": "new"})
    with mock.patch.object(phone_bridge, "_onroad", return_value=True):
      assert not self._join(p, "new")
    assert p.request({"op": "join", "value": {"ssid": "new", "password": ""}}) and not p.request({"op": "scan"})  # one job at a time
    while p.join["state"] == "joining" or p._busy.locked():
      time.sleep(0.01)
    with mock.patch.object(phone_bridge, "scan_wifi", side_effect=TimeoutError("no scan results")):
      assert p.request({"op": "scan"})  # free again after a job
      while p._busy.locked():
        time.sleep(0.01)
    assert p.state()["scan_failed"] and not p.scanning and p.state()["nets"] is None
    assert not self._join(self._picker(on_station=True)[1], "phone")

  def test_wifi_join_action(self, monkeypatch):
    monkeypatch.setattr(sw, "JOIN_SCRUB_S", 0.1)

    def join(ssid="new", password="longenough"):
      return sw.network_action({"op": "join", "value": {"ssid": ssid, "password": password}})
    self.params.put("SettingsWebNetStatus", {"active": False, "on_station": False, "wifi": {"join": None}}, block=True)
    assert sw.network_action({"op": "scan"})[0] and not sw.network_action({"op": "scan", "value": 1})[0]
    assert not join(ssid="")[0] and not join(ssid="x" * 33)[0] and not join(password="short")[0]
    assert not sw.network_action({"op": "join", "value": {"ssid": "new"}})[0]
    assert join()[0] and self.params.get("SettingsWebNetRequest")[-1]["value"]["password"] == "longenough"
    t0 = time.monotonic()
    while any(r["op"] == "join" for r in self.params.get("SettingsWebNetRequest")) and time.monotonic() - t0 < 5:
      time.sleep(0.05)
    assert [r["op"] for r in self.params.get("SettingsWebNetRequest")] == ["scan"]  # the password is gone, the rest stays
    monkeypatch.setattr(sw, "JOIN_SCRUB_S", 60.0)
    assert join(ssid="a")[0] and join(ssid="b")[0]
    sw._scrub_joins(self.params.get("SettingsWebNetRequest")[1]["id"])  # only its own, a newer join stays
    assert [r["value"]["ssid"] for r in self.params.get("SettingsWebNetRequest")[1:]] == ["b"]
    sw._scrub_joins()  # at start: left over from before
    assert [r["op"] for r in self.params.get("SettingsWebNetRequest")] == ["scan"]
    self.params.put("SettingsWebNetStatus", {"on_station": True}, block=True)
    assert "hotspot" in join()[1]
    self.params.put("SettingsWebNetStatus", {"on_station": False, "wifi": {"join": {"state": "joining"}}}, block=True)
    assert not join()[0]
    self.params.put("SettingsWebNetStatus", {"on_station": False}, block=True)
    self._car_on()
    assert "Park" in join()[1]

  def test_tab_icon(self):
    html = sw.static_file("index.html", False).decode()
    assert '<link rel="icon" type="image/png" href="icon.png">' in html and "/icon.png" in sw.STATIC_FILES

  def test_auto_hotspot(self):
    from openpilot.selfdrive.ui.mici.layouts.settings.network import phone_bridge
    clock = [1000.0]
    A = phone_bridge.AutoHotspot(now=lambda: clock[0])
    def tick(auto=True, onroad=False, hold=False, active=False, dt=2.0):
      clock[0] += dt
      return A.step(auto, onroad, hold, active)

    assert tick() is None  # parked at boot: stays off
    assert tick(onroad=True) is True  # drive starts: on
    assert tick(onroad=True, active=True) is None
    assert tick(active=True) is None  # parked: kept on for 10 min
    assert tick(active=True, dt=590) is None
    assert tick(active=True, dt=20) is False  # 10 min after parking: off
    assert tick() is None
    # a start that didn't take is retried, not every tick
    assert tick(onroad=True) is True and tick(onroad=True) is None and tick(onroad=True, dt=30) is True
    # switched off by hand while driving: stays off for the drive and after it, until the next drive starts
    A.manual(False)
    assert tick(onroad=True) is None and tick() is None and tick(dt=100) is None
    assert tick(onroad=True) is True
    # switched on by hand while parked: stays on past 10 min, until the next drive starts
    tick(active=True, dt=700)
    A.manual(True)
    assert tick(active=True, dt=700) is None
    # Wake (Jetson hold) while parked: on, then off 10 min after the hold ends (the Jetson is asleep by then)
    assert tick(onroad=True, active=True) is None and tick(active=True, dt=700) is False
    assert tick(hold=True) is True and tick(hold=True, active=True, dt=500) is None
    assert tick(active=True, dt=590) is None and tick(active=True, dt=20) is False
    # Wake clears a hand switch-off
    A.manual(False)
    assert tick(hold=True) is True
    tick(active=True, dt=700)
    # Auto off: the drive does nothing; Wake still turns it on and off again
    B = phone_bridge.AutoHotspot(now=lambda: clock[0])
    assert B.step(False, True, False, False) is None
    clock[0] += 2
    assert B.step(False, False, True, False) is True
    clock[0] += 700
    assert B.step(False, False, False, True) is False
    # Auto off, hotspot already on by hand: Wake never turns it off afterwards
    B.manual(True)
    clock[0] += 2
    assert B.step(False, False, True, True) is None
    clock[0] += 700
    assert B.step(False, False, False, True) is None
    # review 2026-12-06: UI restart while parked with the hotspot on: kept as found until the next drive
    D = phone_bridge.AutoHotspot(now=lambda: clock[0])
    assert D.step(True, False, False, True) is None
    clock[0] += 700
    assert D.step(True, False, False, True) is None
    # UI restart while driving: normal Auto
    E = phone_bridge.AutoHotspot(now=lambda: clock[0])
    assert E.step(True, True, False, False) is True
    # Auto turned on while the hotspot is on by hand: stays on 10 more min, then off
    F = phone_bridge.AutoHotspot(now=lambda: clock[0])
    F.step(False, False, False, False)
    F.manual(True)
    clock[0] += 2
    assert F.step(True, False, False, True) is None
    clock[0] += 590
    assert F.step(True, False, False, True) is None
    clock[0] += 20
    assert F.step(True, False, False, True) is False
    # Auto turned off mid-drive: the hotspot stays as it is, also after the drive
    G = phone_bridge.AutoHotspot(now=lambda: clock[0])
    assert G.step(True, True, False, False) is True
    clock[0] += 2
    assert G.step(False, True, False, True) is None
    clock[0] += 700
    assert G.step(False, False, False, True) is None
    # Auto turned off during a Wake: the hold still turns it off afterwards
    H = phone_bridge.AutoHotspot(now=lambda: clock[0])
    assert H.step(True, False, True, False) is True
    clock[0] += 2
    assert H.step(False, False, True, True) is None
    clock[0] += 700
    assert H.step(False, False, False, True) is False
    # its own switches are not remembered and not hand overrides
    calls = []
    wm = SimpleNamespace(set_tethering_active=lambda v, **kw: calls.append((v, kw)))
    C = phone_bridge.AutoHotspot(now=lambda: clock[0])
    self.params.put_bool("SettingsWebHotspotOn", False, block=True)
    phone_bridge.remember_hotspot(wm, self.params, C)
    wm.set_tethering_active(True, _auto=True)
    assert calls == [(True, {})] and C.override is None and not self.params.get_bool("SettingsWebHotspotOn")
    wm.set_tethering_active(False)
    assert C.override is False
    # the phone sets Auto without the C4 screen
    assert sw.network_action({"op": "auto", "value": False})[0] and not self.params.get_bool("SettingsWebHotspotAuto")
    assert not sw.network_action({"op": "auto", "value": 1})[0]
    assert sw.network_action({"op": "auto", "value": True})[0] and self.params.get_bool("SettingsWebHotspotAuto")

  def test_hotspot_survives_restart(self):
    from openpilot.selfdrive.ui.mici.layouts.settings.network import phone_bridge
    calls = []

    class FakeWM:
      def __init__(self, ready=True, active=False, comes_up=True):
        self.ready, self.active, self.comes_up = threading.Event(), active, comes_up
        self.wifi_state = SimpleNamespace(status=ConnectStatus.CONNECTED)
        if ready:
          self.ready.set()
      def is_tethering_active(self): return self.active
      def set_ipv4_forward(self, v): calls.append(("f", v))
      def set_tethering_active(self, v, **kw):
        calls.append(("t", v, kw))
        self.active = v and self.comes_up

    def saved(v):  # the bridge saves without blocking the UI thread
      for _ in range(100):
        if self.params.get_bool("SettingsWebHotspotOn") == v:
          return True
        time.sleep(0.01)
      return False

    # any switch (C4 screen or phone) is remembered
    wm = FakeWM()
    phone_bridge.remember_hotspot(wm, self.params)
    wm.set_tethering_active(True)
    assert saved(True) and calls == [("t", True, {})]
    wm.set_tethering_active(False)
    assert saved(False)

    # left off: nothing at boot
    calls.clear()
    assert not phone_bridge.restore_hotspot(FakeWM(), self.params) and calls == []
    # Auto (the default) decides instead of the last switch
    self.params.put_bool("SettingsWebHotspotOn", True, block=True)
    assert self.params.get_default_value("SettingsWebHotspotAuto")  # manager writes it at start
    self.params.put_bool("SettingsWebHotspotAuto", True, block=True)
    assert not phone_bridge.restore_hotspot(FakeWM(), self.params) and calls == []
    self.params.put_bool("SettingsWebHotspotAuto", False, block=True)
    # left on: turned back on once Wi-Fi setup is done, with forwarding first
    self.params.put_bool("SettingsWebHotspotOn", True, block=True)
    assert phone_bridge.restore_hotspot(FakeWM(), self.params)
    assert calls[0][0] == "f" and calls[1] == ("t", True, {})
    # hotspot can't start next to home Wi-Fi: retried, then left off (networkd never takes wlan0 from it)
    calls.clear()
    assert not phone_bridge.restore_hotspot(FakeWM(comes_up=False), self.params, settle=0, tries=2, try_wait=0.05)
    assert [c for c in calls if c[0] == "t"] == [("t", True, {})] * 2
    # home Wi-Fi in range but not joined yet: never started (the wlan0 hotspot would block it)
    calls.clear()
    wm = FakeWM()
    wm.wifi_state = SimpleNamespace(status=ConnectStatus.DISCONNECTED)
    wm.is_connection_saved = lambda ssid: ssid == "home"
    wm.scan = lambda: [SimpleNamespace(ssid="cafe"), SimpleNamespace(ssid="home")]
    assert not phone_bridge.restore_hotspot(wm, self.params, settle=0, tries=2, try_wait=0.05) and calls == []
    wm.scan = mock.Mock(side_effect=TimeoutError("no scan results"))  # unsure: home Wi-Fi kept
    assert not phone_bridge.restore_hotspot(wm, self.params, settle=0, tries=1, try_wait=0.05) and calls == []
    # only unknown networks around (away from home): started, wlan0 allowed
    wm.scan = lambda: [SimpleNamespace(ssid="cafe")]
    assert phone_bridge.restore_hotspot(wm, self.params, settle=0, tries=2, try_wait=0.05)
    # already up (only the UI restarted): left alone
    calls.clear()
    assert not phone_bridge.restore_hotspot(FakeWM(active=True), self.params) and calls == []
    # Wi-Fi setup never finishes: gives up, never starts it with default band/password
    assert not phone_bridge.restore_hotspot(FakeWM(ready=False), self.params, timeout=0.05) and calls == []
    # switched off while waiting for Wi-Fi setup: stays off
    wm = FakeWM(ready=False)
    threading.Timer(0.05, lambda: (self.params.put_bool("SettingsWebHotspotOn", False, block=True), wm.ready.set())).start()
    assert not phone_bridge.restore_hotspot(wm, self.params, timeout=2) and calls == []

  # ---- vehicle ----
  def test_vehicle_actions(self):
    assert not sw.vehicle_action({"action": "set", "name": "Not A Car"})[0]
    ok, _ = sw.vehicle_action({"action": "set", "name": "Mazda CX-5 2017-21"})
    assert ok and self.params.get("CarPlatformBundle")["name"] == "Mazda CX-5 2017-21"
    self._car_on(engaged=True)
    assert not sw.vehicle_action({"action": "clear"})[0]
    self._car_on(engaged=False)
    assert sw.vehicle_action({"action": "clear"})[0] and self.params.get("CarPlatformBundle") is None

  # ---- models ----
  def test_models_actions(self):
    assert not sw.models_action({"action": "select", "source": "qcom", "ref": "nope"})[0]
    assert sw.models_action({"action": "favorite", "ref": "abc"})[0] and self.params.get("ModelManager_Favs") == "abc"
    assert sw.models_action({"action": "favorite", "ref": "abc"})[0] and not self.params.get("ModelManager_Favs")
    assert sw.models_action({"action": "refresh"})[0] and self.params.get("ModelManager_LastSyncTime") == 0
    self._car_on()
    ok, msg = sw.models_action({"action": "refresh"})
    assert not ok and "Park" in msg

  def test_models_state_names_the_jetsons_model(self):
    # a pick made in Jetlink runs on the Jetson while the C4's list still holds the old one
    jl = SimpleNamespace(enabled=True, active_model="Impala Model v1.3 (December 17, 2026)", default_model=None, runnable=True, active=False)
    with mock.patch("openpilot.sunnypilot.jetlink_adapter.status", return_value=jl):
      big = next(s for s in sw.models_state()["sources"] if s["source"] == "chestnut")
      small = next(s for s in sw.models_state()["sources"] if s["source"] == "qcom")
    assert big["jetson"] == "Impala Model v1.3 (December 17, 2026)" and small["jetson"] is None
    with mock.patch("openpilot.sunnypilot.jetlink_adapter.status", return_value=SimpleNamespace(**{**vars(jl), "enabled": False})):
      assert next(s for s in sw.models_state()["sources"] if s["source"] == "chestnut")["jetson"] is None
    with mock.patch("openpilot.sunnypilot.jetlink_adapter.status", return_value=None):
      assert next(s for s in sw.models_state()["sources"] if s["source"] == "chestnut")["jetson"] is None

  def test_models_state_the_jetsons_model_drives(self):
    # get_active_source knows only comma's chestnut: with the Jetson the page said "small model" while the big one drove
    def driving(**kw):
      jl = SimpleNamespace(**{"enabled": True, "active_model": "Impala v1.3", "default_model": None, "runnable": True, "active": False, **kw})
      with mock.patch("openpilot.sunnypilot.jetlink_adapter.status", return_value=jl):
        return next(s["source"] for s in sw.models_state()["sources"] if s["active"])
    self.params.put_bool("IsOffroad", True, block=True)
    assert driving() == "chestnut"  # parked: a built big model drives next
    assert driving(runnable=False) == "qcom"
    assert driving(enabled=False) == "qcom"
    self.params.put_bool("IsOffroad", False, block=True)
    assert driving() == "qcom"  # on the road only the live record counts: the Jetson missing, the small one drives
    assert driving(active=True) == "chestnut"

  # ---- device power ----
  def test_device_power(self):
    assert not sw.device_action({"action": "format"})[0]
    self._car_on()
    ok, msg = sw.device_action({"action": "reboot"})
    assert not ok and "car off" in msg and not self.params.get_bool("DoReboot")
    self.params.put_bool("IsOffroad", True, block=True)
    assert sw.device_action({"action": "reboot"})[0] and self.params.get_bool("DoReboot")
    assert sw.device_action({"action": "poweroff"})[0] and self.params.get_bool("DoShutdown")

  def test_forced_offroad_with_ignition_is_not_parked(self):
    # offroad mode while driving: IsOffroad is true but the ignition is on
    self.params.put_bool("IsOffroad", True, block=True)
    self.app.device_stats = {"t": sw.time.monotonic(), "ignition": True}
    assert not sw.parked() and self.app.engaged()  # no selfdriveState in offroad mode: fail closed
    assert not sw.device_action({"action": "reboot"})[0] and not self.params.get_bool("DoReboot")
    self.params.put_bool("UpdateAvailable", True, block=True)
    assert not sw.software_action({"action": "install"})[0] and not self.params.get_bool("DoReboot")
    ok, msg = self.app.set_value("JoystickDebugMode", True)
    assert not ok and "car off" in msg and not self.params.get_bool("JoystickDebugMode")
    assert not self.app.set_value("AdbEnabled", True)[0]
    self.app.device_stats["ignition"] = False
    assert sw.parked() and not self.app.engaged()
    assert self.app.set_value("JoystickDebugMode", True)[0]
    self.app.device_stats["t"] -= sw.IGNITION_STALE_S + 1  # unknown ignition: IsOffroad decides
    assert sw.parked()

  # ---- diagnostics ----
  def test_recent_errors(self, monkeypatch):
    import tempfile
    from pathlib import Path
    from openpilot.common.hardware.hw import Paths
    tmp_path = Path(tempfile.mkdtemp())
    monkeypatch.setattr(Paths, "swaglog_root", staticmethod(lambda: str(tmp_path)))

    def rec(lvl, msg, t):
      return json.dumps({"levelnum": lvl, "level": "ERROR", "module": "athenad", "msg$s": msg, "created": t, "exc_info": "Traceback\nboom"})
    (tmp_path / "swaglog.0000000001").write_text("\n".join([rec(40, "old", 1), "not json"]) + "\n")
    (tmp_path / "swaglog.0000000002").write_text("\n".join([rec(30, "warn only", 2), rec(40, "same", 3), rec(40, "same", 4), rec(50, "newest", 5)]) + "\n")
    out = sw.recent_errors()
    assert [e["msg"] for e in out] == ["newest", "same", "old"]  # newest first, warnings skipped
    reads = []
    real_open = open
    import builtins
    monkeypatch.setattr(builtins, "open", lambda f, *a, **k: (reads.append(str(f)), real_open(f, *a, **k))[1])
    assert [e["msg"] for e in sw.recent_errors()] == ["newest", "same", "old"]
    assert not any("swaglog" in r for r in reads)  # unchanged files come from the cache
    with real_open(tmp_path / "swaglog.0000000002", "a") as fh:
      fh.write(rec(40, "appended", 6) + "\n")
    assert sw.recent_errors()[0]["msg"] == "appended" and [r for r in reads if "swaglog" in r] == [str(tmp_path / "swaglog.0000000002")]
    monkeypatch.setattr(builtins, "open", real_open)
    assert out[1]["count"] == 2 and out[0]["exc"].endswith("boom")
    self.app.procs = (sw.time.monotonic(), [{"name": "ui", "running": True, "should": True, "exit": 0},
                                             {"name": "navd", "running": False, "should": True, "exit": 1}])
    st = sw.logs_state()
    assert st["procs_live"] and [p["name"] for p in st["down"]] == ["navd"]

  # ---- drive timeline + thumbnails ----
  def test_remote_timeline(self, monkeypatch):
    import requests
    route = {"fullname": "0123456789abcdef|0000003c--c56c36c84d", "url": "https://blob.example/x", "segment_numbers": [0, 1],
             "start_time_utc_millis": 0, "end_time_utc_millis": 120000}
    assert sw._segments_route(route)["thumb"] == "https://blob.example/x/1/sprite.jpg"
    assert sw._thumb({"url": "http://insecure/x"}) is None
    assert sw.remote_timeline("comma", route["fullname"]) is None  # not in the server's list: never fetched
    events = {0: [{"type": "state", "route_offset_millis": 5000, "data": {"enabled": True}}, {"type": "event", "route_offset_millis": 6000, "data": {}}],
              1: [{"type": "state", "route_offset_millis": 70000, "data": {"enabled": False}},
                  {"type": "state", "route_offset_millis": 100000, "data": {"enabled": True}}]}
    seen = []

    class R:
      def __init__(self, j):
        self.status_code, self._j = (200, j) if j is not None else (404, None)

      def json(self):
        return self._j

    def fake_get(url, timeout):
      seen.append(url)
      return R(events.get(int(url.split("/")[-2])))
    monkeypatch.setattr(requests, "get", fake_get)
    sw._remote_cache[("routes", "comma")] = (sw.time.monotonic(), [route])
    tl = sw.remote_timeline("comma", route["fullname"])
    assert tl == {"duration": 120000, "engaged": [[5000, 70000], [100000, 120000]]}
    assert all(u.startswith("https://blob.example/x/") for u in seen)
    assert sw.remote_timeline("comma", "bad|name/../x") is None

  # ---- live card + model download ----
  def test_live_and_model_paused(self):
    self.app.live = {"t": sw.time.monotonic(), "speed": 10.0}
    assert self.app.state()["live"] is None  # parked: no live card
    self.params.put_bool("IsOffroad", False, block=True)
    assert self.app.state()["live"]["speed"] == 10.0
    self.app.live["t"] -= 10
    assert self.app.state()["live"] is None  # stale
    self.app.model_progress, self.app.model_t = {"ref": "a", "progress": 0.4}, sw.time.monotonic()
    assert sw._model_progress_now()["paused"]  # car on: manager stopped
    self.params.put_bool("IsOffroad", True, block=True)
    assert not sw._model_progress_now()["paused"]
    self.app.model_t -= 60
    assert sw._model_progress_now()["paused"]

  def test_logs_redact_secrets(self):
    rec = sw._log_record(json.dumps({"levelnum": 40, "module": "athenad", "created": 1,
                                     "msg$s": "Max retries exceeded with url: /up?sv=2020&sig=SECRETSIG&se=2026 token=abc123 " +
                                     "Authorization: JWT eyJhbGciOiJIUzI1NiJ9.eyJpZGVudGl0eSI6IngifQ.SIGPART",
                                     "exc_info": "requests.exceptions.HTTPError: 403 for url: https://api.mapbox.com/x?access_token=pk.MAPBOXSECRET"}))
    blob = rec["msg"] + rec["exc"]
    for secret in ("SECRETSIG", "abc123", "SIGPART", "MAPBOXSECRET", "eyJpZGVudGl0eSI6IngifQ"):
      assert secret not in blob, (secret, blob)
    assert "Max retries exceeded" in rec["msg"] and "sig=•••" in rec["msg"]

  def test_remote_timeline_miss_is_cached(self, monkeypatch):
    import requests
    route = {"fullname": "0123456789abcdef|0000003d--c56c36c84d", "url": "https://blob.example/y", "maxqlog": 40}
    calls = []

    class R:
      status_code = 404

    def fake_get(url, timeout):
      calls.append(url)
      return R()
    monkeypatch.setattr(requests, "get", fake_get)
    sw._remote_cache[("routes", "konik")] = (sw.time.monotonic(), [route])
    assert sw.remote_timeline("konik", route["fullname"]) is None
    assert sw.remote_timeline("konik", route["fullname"]) is None
    assert calls == ["https://blob.example/y/0/events.json"]  # one probe, then the miss is remembered

  def test_tailscale_address(self):
    self.params.put("TailscaleState", {"status": "connected", "ip": "100.109.188.59", "name": "c4"}, block=True)
    assert sw.tailscale_ip() == "100.109.188.59"
    assert sw.refresh_networks().endswith("100.109.188.59:8088 (Tailscale)")
    assert sw.client_allowed("127.0.0.1") and sw.host_allowed("100.109.188.59:8088")  # tailscaled hands tailnet connections over loopback
    self.params.put("TailscaleState", {"status": "log in needed", "ip": "100.109.188.59"}, block=True)
    assert sw.tailscale_ip() == ""

  def test_stats_without_login_and_location(self, monkeypatch):
    def fake_api(svc, path, user=False):
      if user:
        raise RuntimeError("needs your Konik login")
      return {"all": {"distance": 1187.3, "minutes": 2864, "routes": 280}}
    monkeypatch.setattr(sw, "_api", fake_api)
    sw._remote_cache.clear()
    d = sw.remote_drives("konik")
    assert not d["ok"] and d["error"] == "needs your Konik login" and d["stats"]["all"]["routes"] == 280
    assert sw.device_location() is None or isinstance(sw.device_location(), dict)
    self.params.put("LastGPSPositionFused", json.dumps({"latitude": 42.971130510113824, "longitude": -87.89397334697198}), block=True)
    loc = self.app.state()["location"]
    assert loc["lat"] == 42.97113 and loc["lng"] == -87.89397 and 0 <= loc["age"] < 60
    self.params.put("LastGPSPositionFused", json.dumps({"latitude": 0, "longitude": 0}), block=True)
    assert sw.device_location() is None

  def test_drive_start(self, monkeypatch):
    import os
    import random
    import tempfile
    T, route, old = 1_798_766_700, "0000009e--27524817dd", 1_792_079_901  # old: the clock the C4 can start with

    def scan(segs, report=None, lock=False, folder=None):  # segs: {number: when its logs were last written}; folder: another time for the last folder
      root = tempfile.mkdtemp()
      for seg, t in segs.items():
        d, last = os.path.join(root, f"{route}--{seg}"), seg == max(segs)
        os.makedirs(d)
        for n in ("rlog.zst", "qlog.zst") + (("rlog.lock",) if lock and last else ()):
          open(os.path.join(d, n), "w").close()
          os.utime(os.path.join(d, n), (t, t))
        made = folder if folder and last else t
        os.utime(d, (made, made))
      monkeypatch.setattr(sw.drive_report, "summary", lambda r: report)
      monkeypatch.setattr(sw.drive_report, "full", lambda r: {**(report or {}), "start": 5.0, "path": [1]})
      sw._drives_cache = (-1e9, [])
      os.environ["LOG_ROOT"] = root
      try:
        (d,) = sw.scan_drives()
        rep = sw.report_view(route)
      finally:
        del os.environ["LOG_ROOT"]
        sw._drives_cache = (-1e9, [])
      assert d["end"] == max(segs.values())
      assert rep["start"] == d["start"] and rep["start_wall"] is None and "path" not in rep  # the report and the lists never differ
      return d["start"] - T
    full = {n: T + 60 * (n + 1) for n in range(12)}
    assert scan(full) == 0
    assert scan(full, {"start_wall": T - 1.5, "duration_s": 720}) == -1.5  # the log's own clock is exact
    assert scan(full, {"start_wall": old, "duration_s": 720}) == 0  # it had not been set yet
    assert scan({0: T + 40}, lock=True, folder=T) == 0 and scan({0: T + 60, 1: T + 90}, lock=True, folder=T + 60) == 0  # recording
    assert scan({0: T + 18}, {"start_wall": old, "duration_s": 18}) == 0  # under a minute
    assert scan({0: T + 18}, {"start_wall": T, "duration_s": 18}, folder=T + 36000) == 0  # power cut: the next boot removed the lock
    assert scan(full, folder=T + 36000) == 0
    rnd = random.Random(1)
    for _ in range(150):  # any length, first minutes deleted, clock set late, power cut, log clock right or old
      n = rnd.randint(2, 150)
      gone, set_in = rnd.randrange(n - 1), rnd.randrange(n - 1)  # the clock is right from the end of segment set_in on
      slow = rnd.choice((0, 0, 5))  # segments that run long
      end = (60 + slow) * (n - 1) + rnd.uniform(1, 60)
      segs = {i: (T if i >= set_in else old) + min((60 + slow) * (i + 1), end) for i in range(gone, n)}
      wall = rnd.choice((old, T, None))
      got = scan(segs, {"start_wall": wall, "duration_s": end}, folder=rnd.choice((None, T + 36000)))
      late = 0 if wall == T else slow * (max(gone, set_in) + 1)  # without the log's clock: by what the missing minutes ran long
      assert abs(got - late) < 1e-3, (n, gone, set_in, slow, wall, got)

  def test_konik_end_from_the_c4(self, monkeypatch):
    dongle, names = "0123456789abcdef", ["00000001--c56c36c84d", "00000002--c56c36c84d", "00000003--c56c36c84d"]
    routes = [{"fullname": f"{dongle}|{n}", "start_time_utc_millis": 1000_000 * (i + 1), "end_time_utc_millis": 1000_000 * (i + 1) + 60_000}
              for i, n in enumerate(names)]
    monkeypatch.setattr(sw, "_api", lambda svc, path, user=False: {} if "stats" in path else routes)
    local = [{"route": names[2], "end": 3300.0, "recording": True}, {"route": names[1], "end": 2780.0, "recording": False}]
    monkeypatch.setattr(sw, "scan_drives", lambda: local)
    for svc, second in (("konik", 2780), ("comma", 2060)):
      for every in (False, True):
        sw._remote_cache.clear()
        for _ in range(2):  # fetched, then from the cache
          assert [d["end"] for d in sw.remote_drives(svc, every)["drives"]] == [3060, second, 1060]  # recording, on the C4, only in the cloud

  def test_every_konik_drive(self, monkeypatch):
    routes = [{"fullname": f"0123456789abcdef|{i:08x}--c56c36c84d", "start_time_utc_millis": 1000 * i, "end_time_utc_millis": 1000 * i + 500}
              for i in range(1, 501)]
    asked = []

    def fake_api(svc, path, user=False):
      if "stats" in path:
        return {}
      asked.append(int(path.rpartition("limit=")[2]))
      return routes[-asked[-1]:]
    monkeypatch.setattr(sw, "_api", fake_api)
    old, new = routes[0]["fullname"], routes[-1]["fullname"]
    monkeypatch.setattr(sw.drive_report, "rings", lambda: {old.split("|")[1]: {"both": 9}})
    sw._remote_cache.clear()
    d = sw.remote_drives("konik", every=True)["drives"]
    assert len(d) == 500 and d[0]["fullname"] == new and d[0]["ring"] is None and d[-1]["ring"] == {"both": 9}
    assert len(sw.remote_drives("konik")["drives"]) == 60 and asked == [sw.ALL_DRIVES, 60]  # the Drive tab's list stays short
    for i in range(sw.CACHE_MAX + 5):  # scrolling through hundreds of drives
      sw._remote_cache[("timeline", "konik", i)] = (sw.time.monotonic(), None)
    with sw._remote_lock:
      sw._prune_cache()
    assert len(sw._remote_cache) <= sw.CACHE_MAX // 2 + 1
    assert {r["fullname"] for r in sw._remote_cache[("routes", "konik")][1]} == {r["fullname"] for r in routes}  # an old drive still opens
    sw._remote_cache.clear()

  def test_maps_token_and_drive_places(self, monkeypatch):
    assert not sw.maps_action({"token": "sk.eyJ1.secret"})[0]
    assert sw.mapbox_token() == "" and self.app.state()["maps"] is False
    assert sw.maps_action({"token": " pk.eyJ1IjoieCJ9.abc_DEF-1 "})[0] and sw.mapbox_token() == "pk.eyJ1IjoieCJ9.abc_DEF-1"
    assert self.app.state()["maps"] is True
    route = {"fullname": "0123456789abcdef|0000003e--c56c36c84d", "start_lat": 42.9738, "start_lng": -87.8966, "end_lat": 42.5156, "end_lng": -87.9482}
    sw._remote_cache[("routes", "comma")] = (sw.time.monotonic(), [route])
    asked = []
    monkeypatch.setattr(sw, "place_name", lambda lat, lng: asked.append((lat, lng)) or f"P{len(asked)}")
    monkeypatch.setattr(sw, "remote_timeline", lambda svc, name: None)
    assert sw.drive_info("comma", route["fullname"]) == {"timeline": None, "places": {"start": "P1", "end": "P2"}}
    assert asked == [(42.9738, -87.8966), (42.5156, -87.9482)]  # only the server's own coordinates
    monkeypatch.setattr(sw, "remote_timeline", lambda *a: pytest.fail("places-only lookup fetched the timeline"))
    assert sw.drive_info("comma", route["fullname"], timeline=False)["places"]  # places only: no events.json downloads
    monkeypatch.setattr(sw, "remote_timeline", lambda svc, name: None)
    assert sw.drive_info("comma", "0123456789abcdef|unknown") is None
    assert sw.maps_action({"token": ""})[0] and sw.mapbox_token() == ""
    assert sw.drive_info("comma", route["fullname"])["places"] is None  # no token: no Mapbox requests

  def test_cached_single_fetch(self):
    calls, gate = [], threading.Event()

    def slow():
      calls.append(1)
      gate.wait(2)
      return "v"
    out = []
    ts = [threading.Thread(target=lambda: out.append(sw._cached(("t", "x"), 60, slow))) for _ in range(4)]
    [t.start() for t in ts]
    time.sleep(0.2)
    gate.set()
    [t.join() for t in ts]
    assert out == ["v"] * 4 and len(calls) == 1


def _ts(pts_list: list[int]) -> bytes:
  """MPEG-TS packets, one video PES start each with the given 90 kHz PTS."""
  out = b""
  for pts in pts_list:
    b = bytes([0x21 | ((pts >> 29) & 0x0E), (pts >> 22) & 0xFF, ((pts >> 14) & 0xFE) | 1, (pts >> 7) & 0xFF, ((pts << 1) & 0xFE) | 1])
    pes = b"\x00\x00\x01\xe0\x00\x00\x80\x80\x05" + b
    out += (b"\x47\x41\x00\x10" + pes).ljust(188, b"\xff")
  return out


def test_ts_duration_and_short_last_segment(tmp_path, monkeypatch):
  # the drive's last minute is cut short at key-off: the playlist says its real length, the others 60 s
  route = "0000000b--1234567890"
  for n, secs in ((0, 60.0), (1, 60.0), (2, 3.5)):
    d = tmp_path / f"{route}--{n}"
    d.mkdir()
    (d / "qcamera.ts").write_bytes(_ts([90000 * 10, int(90000 * (10 + secs / 2)), int(90000 * (10 + secs))]))
  assert abs(sw.ts_duration(str(tmp_path / f"{route}--2" / "qcamera.ts")) - 3.55) < 0.01
  assert sw.ts_duration(str(tmp_path / "missing.ts")) is None
  from openpilot.common.hardware.hw import Paths
  monkeypatch.setattr(Paths, "log_root", staticmethod(lambda: str(tmp_path)))
  pl = sw.local_playlist(route)
  assert pl.count("#EXTINF:60.0,") == 2 and "#EXTINF:3.550," in pl and pl.index("#EXTINF:3.550,") > pl.rindex("#EXTINF:60.0,")


def test_network_today_only_and_wlan_station(monkeypatch):
  sw.params = Params()
  meter = SimpleNamespace(days=lambda: {"2026-12-01": [1, 2, 3, 4], sw.local_day(): [5, 6, 7, 8]})
  assert sw._usage_days(meter, True) == {sw.local_day(): [5, 6, 7, 8]} and len(sw._usage_days(meter, False)) == 2
  assert sw._usage_days(None, True) == {}
  # Wi-Fi bytes count unless the hotspot runs on wlan0 (on_station), from the UI's status without asking networkd
  monkeypatch.setattr(sw, "networkd_state", lambda: pytest.fail("networkd asked"))
  cases = (({"active": True, "on_station": True}, False), ({"active": True, "on_station": False}, True), ({"active": False, "on_station": False}, True))
  for st, station in cases:
    sw.params.put("SettingsWebNetStatus", st, block=True)
    assert sw._wlan_is_station() is station, st


def test_network_state(monkeypatch):
  from openpilot.system.ui.lib.wifi_manager import NO_STATE
  sw.params = Params()
  home = {**NO_STATE, "ssid": "home", "connected": True}
  cases = ((NO_STATE, "", False, None), (home, "home", False, None), ({**home, "connected": False}, "", False, None),
           ({**home, "hotspot": True, "hotspot_up": True}, "home", True, ("ap0",)), ({**home, "hotspot": True}, "home", False, None),
           ({**home, "ssid": "own", "hotspot": True, "hotspot_up": True, "on_station": True}, "", True, ("wlan0",)))
  for state, ssid, on, iface in cases:
    asked = []
    monkeypatch.setattr(sw, "networkd_state", lambda s=state: s)
    monkeypatch.setattr(sw, "_hotspot_clients", lambda ifaces, a=asked: a.append(ifaces) or 2)
    ns = sw.network_state(today_only=True)
    assert ns["wifi"]["ssid"] == ssid and ns["wifi"]["connected"] == bool(ssid) and ns["hotspot"]["on"] is on
    assert ns["hotspot"]["clients"] == (2 if on else 0) and asked == ([iface] if on else [])


def test_jetlink_sweep_only_when_allowed(monkeypatch):
  from openpilot.system.settings_web import jetlink_web
  jl = jetlink_web.Jetlink()
  monkeypatch.setattr(jl, "_nets", lambda: ([], []))
  monkeypatch.setattr(jl, "candidates", lambda nets=None: ([], [f"192.168.43.{i}" for i in range(2, 10)]))
  swept = []
  monkeypatch.setattr(jl, "_first", lambda hosts, timeout, check=None: swept.append(len(hosts)) and None)
  assert jl.find(sweep_ok=False) is None and swept == [0]  # likely list only (empty), no sweep
  assert jl.find(sweep_ok=True) is None and swept == [0, 0, 8]  # parked / the Jetlink page: the sweep runs
