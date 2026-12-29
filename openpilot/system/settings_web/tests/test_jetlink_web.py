"""Jetlink page proxied by the phone app: sign-in kept on the C4, cookies never reach the phone, framing only same-origin."""
import json
import tempfile
import threading
import time
import urllib.error
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from unittest import mock

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
import openpilot.system.settings_web.settings_web as sw
from openpilot.system.settings_web import jetlink_web

PASSWORD = "right-password"


class FakeJetlink(BaseHTTPRequestHandler):
  """The parts of the Jetson's page server the proxy relies on."""
  cookie = "jetlink_session=v1.abc"
  seen: list = []
  logins = 0
  throttle = False
  protocol_version = "HTTP/1.1"

  def log_message(self, *a):
    pass

  def _out(self, code, obj, headers=None, ctype="application/json"):
    body = obj if isinstance(obj, bytes) else json.dumps(obj).encode()
    self.send_response(code)
    self.send_header("Content-Type", ctype)
    self.send_header("Content-Length", str(len(body)))
    for k, v in (headers or {}).items():
      self.send_header(k, v)
    self.end_headers()
    self.wfile.write(body)

  def _signed(self):
    return self.headers.get("Cookie") == FakeJetlink.cookie

  def do_GET(self):
    FakeJetlink.seen.append(("GET", self.path, dict(self.headers)))
    if self.path == "/":
      return self._out(200, b"<html>jetlink</html>", {"Content-Security-Policy": "default-src 'self'; frame-ancestors 'none'", "X-Frame-Options": "DENY",
                                                       "ETag": '"e1"'}, "text/html")
    if self.path == "/api/session":
      return self._out(200, {"auth": "required", "signed_in": self._signed()})
    if self.path == "/api/system":
      if not self._signed():
        return self._out(401, {"error": "Sign in first."})
      return self._out(200, {"installed": True, "version": "v0.10.3", "platform": "Orin Nano"})
    if self.path == "/events":
      self.send_response(200)
      self.send_header("Content-Type", "text/event-stream")
      self.end_headers()
      for ev in ({"event": "link", "state": "connected", "medium": "usb3", "client": "modeld"}, {"event": "engine", "state": "ready", "sha256": "ab" * 32},
                 {"event": "inventory", "models": [{"sha256": "ab" * 32, "name": "Big Model"}], "disk": {"free_bytes": 5e9}},
                 {"event": "stats", "fps": 20.0, "served_ms": {"mean": 17.4, "p99": 18.0}}):
        self.wfile.write(b"data: " + json.dumps(ev).encode() + b"\n\n")
        self.wfile.flush()
      time.sleep(0.3)
      self.close_connection = True
      return
    self._out(404, {"error": "not found"})

  def do_POST(self):
    n = int(self.headers.get("Content-Length") or 0)
    body = json.loads(self.rfile.read(n) or b"{}")
    FakeJetlink.seen.append(("POST", self.path, dict(self.headers), body))
    if self.headers.get("X-Jetlink") != "1":
      return self._out(403, {"error": "Requests come from the page."})
    if self.path == "/api/login":
      FakeJetlink.logins += 1
      if FakeJetlink.throttle:
        return self._out(429, {"error": "Too many tries. Wait 40 s.", "retry_after": 40})
      if body.get("password") == PASSWORD:
        return self._out(200, {"ok": True}, {"Set-Cookie": FakeJetlink.cookie + "; Max-Age=2592000; Path=/; HttpOnly; SameSite=Strict"})
      return self._out(401, {"error": "That password is not right."})
    if not self._signed():
      return self._out(401, {"error": "Sign in first."})
    if self.path == "/api/command":
      return self._out(200, {"ok": True, "cmd": body.get("cmd")})
    if self.path == "/api/password":
      return self._out(200, {"ok": True}, {"Set-Cookie": "jetlink_session=v1.new; Max-Age=2592000; Path=/"})
    self._out(404, {"error": "not found"})


class JetlinkCase(OpenpilotTestCase):
  def setup_method(self):
    sw.params = jetlink_web.params = self.params = Params()
    self.params.remove(jetlink_web.PASSWORD_KEY)
    FakeJetlink.seen = []
    FakeJetlink.logins, FakeJetlink.throttle = 0, False
    FakeJetlink.cookie = "jetlink_session=v1.abc"
    self.fake = ThreadingHTTPServer(("127.0.0.1", 0), FakeJetlink)
    threading.Thread(target=self.fake.serve_forever, daemon=True).start()
    jl = jetlink_web.JETLINK = jetlink_web.Jetlink(port=self.fake.server_address[1])
    jl.host, jl.seen = "127.0.0.1", time.monotonic() + 1e6  # found: no network search in tests
    self.app = ThreadingHTTPServer(("127.0.0.1", 0), sw.Handler)
    threading.Thread(target=self.app.serve_forever, daemon=True).start()
    self.base = f"http://127.0.0.1:{self.app.server_address[1]}"

  def teardown_method(self):
    self.app.shutdown()
    self.fake.shutdown()
    self.params.remove(jetlink_web.PASSWORD_KEY)

  def req(self, path, body=None, headers=None, method=None):
    hd = {"Host": "127.0.0.1"} | (headers or {})
    data = json.dumps(body).encode() if body is not None else None
    r = urllib.request.Request(self.base + path, data=data, headers=hd, method=method or ("POST" if data is not None else "GET"))
    try:
      with urllib.request.urlopen(r, timeout=10) as resp:
        return resp.status, dict(resp.headers), resp.read()
    except urllib.error.HTTPError as e:
      return e.code, dict(e.headers), e.read()

  def post(self, path, body, **hd):
    return self.req(path, body, {"Content-Type": "application/json", "X-Jetlink": "1"} | hd)


class TestJetlinkWeb(JetlinkCase):
  def test_page_framed_same_origin_only(self):
    code, hd, body = self.req("/jetlink/")
    assert code == 200 and body == b"<html>jetlink</html>"
    assert "frame-ancestors 'self'" in hd["Content-Security-Policy"] and "'none'" not in hd["Content-Security-Policy"]
    assert hd["X-Frame-Options"] == "SAMEORIGIN" and hd["ETag"] == '"e1"'
    assert self.req("/jetlink")[0] in (200, 302)  # redirect to the slash

  def test_only_known_paths(self):
    assert self.req("/jetlink/etc/passwd")[0] == 404
    assert self.post("/jetlink/api/anything", {})[0] == 404

  def test_login_kept_on_c4_and_cookie_never_reaches_phone(self):
    code, hd, _ = self.post("/jetlink/api/login", {"password": "wrong-password"})
    assert code == 401 and not self.params.get(jetlink_web.PASSWORD_KEY)
    code, hd, _ = self.post("/jetlink/api/login", {"password": PASSWORD})
    assert code == 200 and "Set-Cookie" not in hd
    assert self.params.get(jetlink_web.PASSWORD_KEY) == PASSWORD
    code, hd, body = self.req("/jetlink/api/system")
    assert code == 200 and json.loads(body)["version"] == "v0.10.3" and "Set-Cookie" not in hd

  def test_phone_cookie_not_forwarded(self):
    self.req("/jetlink/api/session", headers={"Cookie": "c4auth=secret; jetlink_session=forged"})
    sent = [s for s in FakeJetlink.seen if s[1] == "/api/session"][-1][2]
    assert "c4auth" not in sent.get("Cookie", "") and "forged" not in sent.get("Cookie", "")

  def test_signs_in_again_after_jetson_forgets(self):
    self.params.put(jetlink_web.PASSWORD_KEY, PASSWORD, block=True)
    FakeJetlink.cookie = "jetlink_session=v1.rotated"  # e.g. "sign out everywhere" or a Jetson restart with a new key
    code, _, body = self.post("/jetlink/api/command", {"cmd": "inventory"})
    assert code == 200 and json.loads(body)["cmd"] == "inventory"
    assert any(s[1] == "/api/login" for s in FakeJetlink.seen)

  def test_post_needs_page_header(self):
    self.params.put(jetlink_web.PASSWORD_KEY, PASSWORD, block=True)
    assert self.req("/jetlink/api/command", {"cmd": "inventory"}, {"Content-Type": "application/json"})[0] == 403  # no X-Jetlink
    assert self.post("/jetlink/api/command", {"cmd": "inventory"}, **{"Sec-Fetch-Site": "cross-site"})[0] == 403
    assert not any(s[0] == "POST" and s[1] == "/api/command" for s in FakeJetlink.seen)

  def test_password_change_and_logout_update_c4(self):
    self.post("/jetlink/api/login", {"password": PASSWORD})
    assert self.post("/jetlink/api/password", {"current": PASSWORD, "new": "another-password"})[0] == 200
    assert self.params.get(jetlink_web.PASSWORD_KEY) == "another-password"
    assert self.post("/jetlink/api/logout", {})[0] == 200
    assert not self.params.get(jetlink_web.PASSWORD_KEY) and not jetlink_web.JETLINK.cookie

  def test_event_stream_relayed(self):
    code, hd, body = self.req("/jetlink/events")
    assert code == 200 and hd["Content-Type"] == "text/event-stream" and body.count(b"data: ") == 4

  def test_status_card(self):
    st = json.loads(self.req("/api/jetlink")[2])
    assert st["found"] and st["signed_in"] is False and st["auth"] == "required" and "link" not in st
    self.params.put(jetlink_web.PASSWORD_KEY, PASSWORD, block=True)
    jetlink_web.JETLINK._status = None
    st = json.loads(self.req("/api/jetlink")[2])  # /api/session says signed out: signs in with the kept password first
    assert st["signed_in"] and st["system"]["version"] == "v0.10.3"
    assert st["link"] == {"state": "connected", "medium": "usb3", "client": "modeld"}
    assert st["engine"]["model"] == "Big Model" and st["stats"]["ms"] == 17.4

  def test_not_found(self):
    jl = jetlink_web.JETLINK
    jl.host, jl.seen, jl.swept = None, 0.0, time.monotonic()
    jl.candidates = lambda nets=None: ([], [])
    assert json.loads(self.req("/api/jetlink")[2])["found"] is False
    code, _, body = self.req("/jetlink/")
    assert code == 502 and b"Jetson not found" in body

  def test_stale_password_forgotten_not_retried(self):
    self.params.put(jetlink_web.PASSWORD_KEY, "old-password", block=True)  # e.g. changed on the Jetson, or an old backup
    for _ in range(3):
      jetlink_web.JETLINK._status = None
      self.req("/api/jetlink")
      self.req("/jetlink/api/system")
    assert FakeJetlink.logins == 1 and not self.params.get(jetlink_web.PASSWORD_KEY)
    assert self.req("/jetlink/api/system")[0] == 401  # the page asks for the password itself

  def test_too_many_tries_waited_out(self):
    self.params.put(jetlink_web.PASSWORD_KEY, PASSWORD, block=True)
    FakeJetlink.throttle = True
    for _ in range(3):
      self.req("/jetlink/api/system")
    assert FakeJetlink.logins == 1 and self.params.get(jetlink_web.PASSWORD_KEY) == PASSWORD
    assert jetlink_web.JETLINK.hold_until > time.monotonic() + 30

  def test_typed_login_clears_hold(self):
    jetlink_web.JETLINK.hold_until = time.monotonic() + 100
    assert self.post("/jetlink/api/login", {"password": PASSWORD})[0] == 200
    assert jetlink_web.JETLINK.hold_until == 0.0

  def test_malformed_cookie(self):
    assert jetlink_web._split_cookie("garbage") == ("", False)
    assert jetlink_web._split_cookie("") == ("", False)
    assert jetlink_web._split_cookie("a=; Max-Age=0") == ("a=", True)

  def test_head(self):
    code, hd, body = self.req("/jetlink/", method="HEAD")
    assert code == 200 and body == b"" and hd["Content-Length"] == str(len(b"<html>jetlink</html>"))

  def test_discovery_hotspot_only(self):
    import ipaddress
    jl = jetlink_web.Jetlink()
    jl._local = lambda: [("ap0", ipaddress.ip_interface("192.168.43.1/24")), ("wlan0", ipaddress.ip_interface("192.168.1.254/24"))]
    jl._neighbors = lambda iface: {"ap0": ["192.168.43.87"], "wlan0": ["192.168.1.74"]}[iface]
    jl._wlan_hotspot = lambda: False
    jl._leases = lambda: ["192.168.1.80", "192.168.43.90"]
    likely, sweep = jl.candidates()
    assert likely == ["192.168.43.90", "192.168.43.87"]
    assert sweep and all(h.startswith("192.168.43.") for h in sweep) and "192.168.43.1" not in sweep

  def test_discovery_wlan0_hotspot(self):
    import ipaddress
    jl = jetlink_web.Jetlink()
    jl._wlan_hotspot = lambda: True  # hotspot fell back onto wlan0: that is the C4's own network now
    jl._local = lambda: [("wlan0", ipaddress.ip_interface("192.168.43.1/24"))]
    jl._neighbors = lambda iface: ["192.168.43.87"]
    jl._leases = list
    likely, sweep = jl.candidates()
    assert likely == ["192.168.43.87"] and sweep and "192.168.43.1" not in sweep

  def test_discovery_from_networkd(self):
    from openpilot.system import networkd
    from openpilot.system.ui.lib.wifi_manager import NO_STATE
    assert jetlink_web.LEASE_GLOBS == (str(networkd.RUN / "dnsmasq.leases"),)
    lease = Path(tempfile.mkdtemp()) / "dnsmasq.leases"
    lease.write_text("1798500000 f0:68:e3:10:b9:7f 192.168.43.87 jetson 01:f0:68:e3:10:b9:7f\n")
    with mock.patch.object(jetlink_web, "LEASE_GLOBS", (str(lease),)):
      assert jetlink_web.Jetlink._leases() == ["192.168.43.87"]
    for on in (True, False):
      with mock.patch.object(jetlink_web, "networkd_state", return_value={**NO_STATE, "on_station": on}):
        assert jetlink_web.Jetlink._wlan_hotspot() is on

  def _home(self, mac_of, up=("192.168.1.73", "192.168.1.80")):
    import ipaddress
    jl = jetlink_web.Jetlink(port=self.fake.server_address[1])
    jl._wlan_hotspot = lambda: False
    jl._local = lambda: [("ap0", ipaddress.ip_interface("192.168.43.1/24")), ("wlan0", ipaddress.ip_interface("192.168.1.254/24"))]
    jl._neighbors = lambda iface: {"ap0": [], "wlan0": ["192.168.1.73", "192.168.1.80"]}[iface]
    jl._leases = list
    jl._mac = lambda iface, ip: mac_of.get(ip, "")
    jl.probe = lambda host, timeout=0.8: host in up  # each answers like Jetlink
    return jl

  def test_wifi_search_needs_learned_address(self):
    self.params.remove(jetlink_web.MAC_KEY)
    jl = self._home({"192.168.1.73": "f0:68:e3:10:b9:7f"})
    assert jl.wifi_candidates() == ([], [], None)
    assert jl.find() is None

  def test_wifi_only_the_jetsons_address(self):
    self.params.put(jetlink_web.MAC_KEY, "F0:68:E3:10:B9:7F", block=True)
    jl = self._home({"192.168.1.73": "aa:bb:cc:dd:ee:ff", "192.168.1.80": "f0:68:e3:10:b9:7f"})  # .73 poses as Jetlink
    assert jl.find() == "192.168.1.80" and jl.host_shared
    jl._mac = lambda iface, ip: "aa:bb:cc:dd:ee:ff"  # the address now belongs to another device, seconds later
    assert jl.find(sweep_ok=False) is None and jl.host is None and jl.host_check is None
    self.params.remove(jetlink_web.MAC_KEY)

  def test_wifi_sweep_checks_address(self):
    self.params.put(jetlink_web.MAC_KEY, "f0:68:e3:10:b9:7f", block=True)
    jl = self._home({"192.168.1.90": "f0:68:e3:10:b9:7f", "192.168.1.73": "aa:bb:cc:dd:ee:ff", "192.168.1.80": "aa:bb:cc:dd:ee:fe"})
    jl.probe = lambda host, timeout=0.8: host in ("192.168.1.73", "192.168.1.80", "192.168.1.90")
    assert jl.find(sweep_ok=False) is None  # no sweep while driving
    jl.swept = -1e9
    assert jl.find() == "192.168.1.90"
    self.params.remove(jetlink_web.MAC_KEY)

  def test_hotspot_find_learns_address(self):
    self.params.remove(jetlink_web.MAC_KEY)
    jl = self._home({"192.168.43.87": "f0:68:e3:10:b9:7f"}, up=("192.168.43.87", "192.168.1.73"))
    jl._neighbors = lambda iface: {"ap0": ["192.168.43.87"], "wlan0": []}[iface]
    assert jl.find() == "192.168.43.87" and not jl.host_shared
    assert jl.pinned_mac() == "f0:68:e3:10:b9:7f"
    self.params.remove(jetlink_web.MAC_KEY)

  def test_hotspot_wins_over_wifi(self):
    self.params.put(jetlink_web.MAC_KEY, "f0:68:e3:10:b9:7f", block=True)
    jl = self._home({"192.168.43.87": "f0:68:e3:10:b9:7f", "192.168.1.73": "f0:68:e3:10:b9:7f"}, up=("192.168.43.87", "192.168.1.73"))
    jl._neighbors = lambda iface: {"ap0": ["192.168.43.87"], "wlan0": ["192.168.1.73"]}[iface]
    assert jl.find() == "192.168.43.87" and not jl.host_shared
    self.params.remove(jetlink_web.MAC_KEY)

  def test_mac_parse(self):
    import subprocess as sp
    real = sp.run
    try:
      sp.run = lambda *a, **k: sp.CompletedProcess(a, 0, "192.168.1.73 lladdr F0:68:E3:10:B9:7F STALE\n", "")
      assert jetlink_web.Jetlink._mac("wlan0", "192.168.1.73") == "f0:68:e3:10:b9:7f"
      sp.run = lambda *a, **k: sp.CompletedProcess(a, 0, "192.168.1.73 FAILED\n", "")
      assert jetlink_web.Jetlink._mac("wlan0", "192.168.1.73") == ""
    finally:
      sp.run = real


FAKE_HOLD = """import json, signal, subprocess, sys
open(sys.argv[0] + ".args", "w").write(json.dumps(sys.argv[1:]))
child = subprocess.Popen(sys.argv[sys.argv.index("--") + 1:])
signal.signal(signal.SIGTERM, lambda *a: (child.terminate(), sys.exit(0)))
sys.exit(child.wait())
"""


class TestJetlinkHold(JetlinkCase):
  def setup_method(self):
    JetlinkCase.openpilot_setup_method(self)
    import tempfile
    from pathlib import Path
    self.tmp = Path(tempfile.mkdtemp())
    script = self.tmp / "fake_hold_xq.py"
    script.write_text(FAKE_HOLD)
    self.old = jetlink_web.HOLD_SCRIPT, jetlink_web.HOLD_PATTERN, jetlink_web.HOLD, sw.parked
    jetlink_web.HOLD_SCRIPT, jetlink_web.HOLD_PATTERN, jetlink_web.HOLD = script, "[f]ake_hold_xq.py", jetlink_web.Hold()
    self.parked = True
    sw.parked = lambda: self.parked
    self.params.put_bool("IsOffroad", True, block=True)

  def teardown_method(self):
    jetlink_web.HOLD.release()
    jetlink_web.HOLD_SCRIPT, jetlink_web.HOLD_PATTERN, jetlink_web.HOLD, sw.parked = self.old
    self.params.remove("IsOffroad")
    JetlinkCase.openpilot_teardown_method(self)

  def act(self, action, **hd):
    code, _, body = self.req("/api/jetlink", {"action": action}, {"Content-Type": "application/json", "X-C4": "1"} | hd)
    return code, json.loads(body)

  def hold(self):
    return json.loads(self.req("/api/jetlink")[2])["hold"]

  def test_wake_and_release(self):
    assert self.hold()["running"] is False
    code, r = self.act("wake")
    assert code == 200 and r["ok"]
    for _ in range(50):
      if (self.tmp / "fake_hold_xq.py.args").exists():
        break
      time.sleep(0.1)
    args = json.loads((self.tmp / "fake_hold_xq.py.args").read_text())
    assert args[0] == "--" and args[-1] == "600" and "IsOffroad" in args[-2]
    hd = self.hold()
    assert hd["running"] and 590 <= hd["left"] <= 600 and 0 <= hd["age"] <= 10
    jetlink_web.HOLD.started -= 100  # the app shows "No answer" once a hold runs 90 s without the Jetson connecting
    assert 100 <= self.hold()["age"] <= 110
    code, r = self.act("release")
    assert code == 200 and r["message"].startswith("Released")
    assert self.hold()["running"] is False and self.hold()["age"] is None
    assert self.act("release")[1]["message"] == "No hold was running"

  def test_usb_port_reported(self):
    old, jetlink_web.USB_PORT = jetlink_web.USB_PORT, str(self.tmp / "typec_mode")
    try:
      assert self.hold()["plugged"] is None  # no such file: can't tell
      for text, want in (("Nothing attached\n", False), ("Source attached (default current)\n", True)):
        (self.tmp / "typec_mode").write_text(text)
        assert self.hold()["plugged"] is want
    finally:
      jetlink_web.USB_PORT = old

  def test_wake_refused_while_driving(self):
    self.parked = False
    code, r = self.act("wake")
    assert code == 409 and "Park" in r["error"] and self.hold()["running"] is False

  def test_hold_ends_when_car_goes_onroad(self):
    assert self.act("wake")[0] == 200
    time.sleep(0.5)
    self.params.put_bool("IsOffroad", False, block=True)
    for _ in range(50):
      if not self.hold()["running"]:
        break
      time.sleep(0.1)
    assert self.hold()["running"] is False

  def test_bad_requests(self):
    assert self.act("reboot")[0] == 400
    assert self.req("/api/jetlink", {"action": "wake"}, {"Content-Type": "application/json"})[0] == 403  # no X-C4
    assert self.hold()["running"] is False

  def test_failed_hold_reported(self):
    jetlink_web.HOLD_SCRIPT.write_text("import sys\nsys.exit(1)\n")  # like no jetlinkd to borrow from
    code, r = self.act("wake")
    assert code == 409 and "Couldn't wake" in r["error"] and self.hold()["running"] is False


class TestJetsonProgress(JetlinkCase):
  """The Jetson's big-model work reaches the app's Models and Jetlink pages."""
  def setup_method(self):
    JetlinkCase.openpilot_setup_method(self)
    self.params.remove("AcceleratorProgress")
    self.params.remove("JetlinkLink")

  def test_reported(self):
    self.params.put("JetlinkLink", 1, block=True)
    self.params.put("AcceleratorProgress", {"stage": "download", "frac": 0.4, "msg": "jetson downloading 300 of 766 MB", "code": "download"}, block=True)
    p = sw.jetson_progress()
    assert p["stage"] == "download" and p["frac"] == 0.4 and p["msg"].startswith("jetson downloading") and p["code"] == "download" and p["age"] <= 5
    assert json.loads(self.req("/api/jetlink")[2])["progress"]["stage"] == "download"

  def test_link_off_or_nothing(self):
    self.params.put("AcceleratorProgress", {"stage": "build", "frac": 0.5, "msg": ""}, block=True)
    self.params.put("JetlinkLink", 0, block=True)
    assert sw.jetson_progress() is None
    self.params.put("JetlinkLink", 1, block=True)
    self.params.remove("AcceleratorProgress")
    assert sw.jetson_progress() is None

  def test_odd_record(self):
    self.params.put("JetlinkLink", 1, block=True)
    self.params.put("AcceleratorProgress", {"stage": "load", "frac": True}, block=True)
    p = sw.jetson_progress()
    assert p["frac"] is None and p["msg"] == "" and p["code"] == ""
    self.params.put("AcceleratorProgress", {"frac": 0.5}, block=True)
    assert sw.jetson_progress() is None


class TestJetlinkReuse(JetlinkCase):
  def test_hotspot_host_rechecked_on_reuse(self):
    import ipaddress
    jl = jetlink_web.Jetlink(port=self.fake.server_address[1])
    self.params.remove(jetlink_web.MAC_KEY)
    nets = {"ap": True}
    jl._wlan_hotspot = lambda: nets["ap"]
    jl._local = lambda: [("wlan0", ipaddress.ip_interface("192.168.43.1/24"))]
    jl._neighbors = lambda iface: ["192.168.43.87"]
    jl._leases = list
    jl._mac = lambda iface, ip: "f0:68:e3:10:b9:7f"
    jl.probe = lambda host, timeout=0.8: True
    assert jl.find() == "192.168.43.87" and not jl.host_shared
    nets["ap"] = False  # wlan0 joined a Wi-Fi on the same subnet: no longer the C4's own network
    jl._mac = lambda iface, ip: "aa:bb:cc:dd:ee:ff"  # another device holds the IP there
    jl.seen = 0.0
    assert jl.find(sweep_ok=False) is None
    self.params.remove(jetlink_web.MAC_KEY)

