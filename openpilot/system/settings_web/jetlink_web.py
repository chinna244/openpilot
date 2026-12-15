"""Jetlink inside the phone app: finds the Jetson's web page on the C4's networks, signs in to it once, and serves
the whole page under /jetlink/ (same origin as the app, so it also works through the app's remote link).

The Jetson's page only uses relative URLs, so its own HTML, API and event stream pass through unchanged. The C4
holds the Jetlink sign-in: the phone never gets Jetlink's cookie, and the password typed once into the page is kept
on the C4 (JetlinkWebPassword). Jetlink itself still refuses heavy or interrupting actions while the car drives on it.
"""
from __future__ import annotations

import http.client
import ipaddress
import json
import os
import socket
import subprocess
import sys
import threading
import time
from concurrent.futures import ThreadPoolExecutor
from glob import glob
from pathlib import Path

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

PAGE_PORT = int(os.getenv("JETLINK_PAGE_PORT", "5600"))
PASSWORD_KEY = "JetlinkWebPassword"
MAC_KEY = "JetlinkWifiMac"  # the Jetson's Wi-Fi address, learned on the C4's own hotspot
PREFIX = "/jetlink"
GET_PATHS = ("/", "/api/session", "/events", "/logs", "/api/system", "/api/task")
POST_PATHS = ("/api/login", "/api/logout", "/api/logout-all", "/api/password", "/api/command", "/api/settings", "/api/action")
LEASE_GLOBS = ("/var/lib/NetworkManager/dnsmasq-*.leases", "/var/lib/misc/dnsmasq*.leases", "/tmp/dnsmasq*.leases")
CELLULAR_PREFIXES = ("rmnet", "wwan", "ppp", "ccmni")
MAX_STREAMS = 4
SEEN_FRESH = 20.0  # s a found Jetson is trusted without a new probe
SWEEP_EVERY = 60.0  # s between network sweeps while nothing is found
STATUS_FRESH = 4.0

params = Params()


def _split_cookie(set_cookie: str) -> tuple[str, bool]:
  """'name=value; Max-Age=..' -> ('name=value', cleared)."""
  parts = [p.strip() for p in set_cookie.split(";")]
  pair = parts[0] if parts and "=" in parts[0] else ""
  if not pair:
    return "", False
  cleared = not pair.split("=", 1)[1] or any(p.lower() == "max-age=0" for p in parts[1:])
  return pair, cleared


def _frame_policy(value: str) -> str:
  """The Jetson's page forbids every frame; served from the app's own origin, the app may frame it."""
  return value.replace("frame-ancestors 'none'", "frame-ancestors 'self'")


class Jetlink:
  def __init__(self, port: int = PAGE_PORT):
    self.port = port
    self.lock = threading.Lock()
    self.find_lock = threading.Lock()
    self.host: str | None = None
    self.host_check = None  # checked at each reuse: still on the hotspot, or (shared Wi-Fi) still the Jetson's address
    self.host_shared = False  # found on the Wi-Fi the C4 joined, not on its own hotspot
    self.seen = 0.0
    self.swept = -1e9
    self._status_swept = False  # the kept status was made with the sweep allowed
    self.cookie = ""
    self.login_lock = threading.Lock()
    self.hold_until = 0.0  # the Jetson said "too many tries": no automatic sign-in before this
    self.streams = threading.Semaphore(MAX_STREAMS)
    self._status: dict | None = None
    self._status_t = 0.0
    self.status_lock = threading.Lock()

  # ---------- password (kept on the C4) ----------
  @staticmethod
  def password() -> str:
    try:
      v = params.get(PASSWORD_KEY)
    except Exception:
      return ""
    return v if isinstance(v, str) else (v.decode() if isinstance(v, bytes) else "")

  @staticmethod
  def save_password(pw: str | None):
    if pw:
      params.put(PASSWORD_KEY, pw, block=True)
    else:
      params.remove(PASSWORD_KEY)

  # ---------- low level ----------
  def _conn(self, host: str, timeout: float) -> http.client.HTTPConnection:
    return http.client.HTTPConnection(host, self.port, timeout=timeout)

  def _headers(self, host: str, extra: dict | None = None, cookie: bool = True) -> dict:
    hd = {"Host": f"{host}:{self.port}", "Accept": "*/*"}
    if cookie and self.cookie:
      hd["Cookie"] = self.cookie
    hd.update(extra or {})
    return hd

  def _take_cookies(self, resp: http.client.HTTPResponse):
    for sc in resp.headers.get_all("Set-Cookie") or []:
      pair, cleared = _split_cookie(sc)
      if pair:
        with self.lock:
          self.cookie = "" if cleared else pair

  def probe(self, host: str, timeout: float = 0.8) -> bool:
    c = self._conn(host, timeout)
    try:
      c.request("GET", "/api/session", headers={"Host": f"{host}:{self.port}"})
      r = c.getresponse()
      return r.status == 200 and "auth" in json.loads(r.read(4096) or b"{}")
    except Exception:
      return False
    finally:
      c.close()

  # ---------- finding the Jetson ----------
  @staticmethod
  def _local() -> list[tuple[str, ipaddress.IPv4Interface]]:
    out = []
    try:
      text = subprocess.run(["ip", "-4", "-o", "addr", "show"], capture_output=True, text=True, timeout=2).stdout
    except Exception:
      return out
    for line in text.splitlines():
      parts = line.split()
      if "inet" not in parts or len(parts) < 2:
        continue
      iface = parts[1].split("@")[0]
      try:
        ifc = ipaddress.ip_interface(parts[parts.index("inet") + 1])
      except ValueError:
        continue
      if iface != "lo" and not iface.startswith(CELLULAR_PREFIXES) and ifc.ip.is_private:
        out.append((iface, ifc))
    return out

  @staticmethod
  def _neighbors(iface: str) -> list[str]:
    try:
      text = subprocess.run(["ip", "-4", "neigh", "show", "dev", iface], capture_output=True, text=True, timeout=2).stdout
    except Exception:
      return []
    return [ln.split()[0] for ln in text.splitlines() if ln.split() and "lladdr" in ln and "FAILED" not in ln]

  @staticmethod
  def _wlan_hotspot() -> bool:
    try:
      text = subprocess.run(["nmcli", "-t", "-f", "DEVICE,CONNECTION", "device"], capture_output=True, text=True, timeout=3).stdout
    except Exception:
      return False
    return "wlan0:Hotspot" in text.splitlines()

  @staticmethod
  def _leases() -> list[str]:
    ips = []
    for pattern in LEASE_GLOBS:
      for fp in glob(pattern):
        try:
          with open(fp) as f:
            ips += [ln.split()[2] for ln in f if len(ln.split()) >= 3]
        except OSError:
          pass
    return ips

  @staticmethod
  def _mac(iface: str, ip: str) -> str:
    try:
      parts = subprocess.run(["ip", "-4", "neigh", "show", ip, "dev", iface], capture_output=True, text=True, timeout=2).stdout.split()
    except Exception:
      return ""
    return parts[parts.index("lladdr") + 1].lower() if "lladdr" in parts and "FAILED" not in parts else ""

  @staticmethod
  def pinned_mac() -> str:
    try:
      v = params.get(MAC_KEY)
    except Exception:
      return ""
    v = v.decode() if isinstance(v, bytes) else v
    return v.strip().lower() if isinstance(v, str) else ""

  def _nets(self) -> tuple[list[tuple[str, ipaddress.IPv4Interface]], list[tuple[str, ipaddress.IPv4Interface]]]:
    """(the C4's own hotspot, the Wi-Fi the C4 joined)."""
    wlan_hotspot = self._wlan_hotspot()  # the hotspot falls back onto wlan0 when it can't run next to a Wi-Fi client
    own, shared = [], []
    for iface, ifc in self._local():
      if iface.startswith("ap") or (iface == "wlan0" and wlan_hotspot):
        own.append((iface, ifc))
      elif iface == "wlan0":
        shared.append((iface, ifc))
    return own, shared

  def _on_hotspot_check(self, nets):
    """For a host found on the hotspot: is it still on one of the hotspot's networks (read fresh at the check)?"""
    def check(host: str) -> bool:
      a = ipaddress.ip_address(host)
      return any(a in ifc.network for _, ifc in self._nets()[0])
    return check

  def candidates(self, nets=None) -> tuple[list[str], list[str]]:
    """(likely hosts, hosts to sweep), on the C4's own hotspot: the C4 serves the found page on the app's origin and
    sends it the Jetlink password, so a device on a shared Wi-Fi must not be able to pose as the Jetson."""
    local = (nets or self._nets())[0]
    own = {str(ifc.ip) for _, ifc in local}
    nets = [ifc.network for _, ifc in local]
    seen, likely = set(), []
    for ip in self._leases() + [ip for iface, _ in local for ip in self._neighbors(iface)]:
      try:
        a = ipaddress.ip_address(ip)
      except ValueError:
        continue
      if ip not in seen and ip not in own and any(a in n for n in nets):
        seen.add(ip)
        likely.append(ip)
    sweep = []
    for _, ifc in local:
      if ifc.network.prefixlen >= 24:
        sweep += [str(h) for h in ifc.network.hosts() if str(h) not in own and str(h) not in seen]
    return likely, sweep

  def wifi_candidates(self, nets=None) -> tuple[list[str], list[str], object]:
    """(likely hosts, hosts to sweep, check) on the Wi-Fi the C4 joined (home): only the Jetson's own Wi-Fi address,
    learned on the hotspot, is taken there (check). Nothing is searched before that address is known."""
    mac = self.pinned_mac()
    shared = (nets or self._nets())[1] if mac else []
    if not shared:
      return [], [], None
    likely, sweep = [], []
    for iface, ifc in shared:
      near = [ip for ip in self._neighbors(iface) if ip != str(ifc.ip) and ipaddress.ip_address(ip) in ifc.network]
      likely += near
      if ifc.network.prefixlen >= 24:
        sweep += [str(h) for h in ifc.network.hosts() if h != ifc.ip and str(h) not in near]

    def check(host: str) -> bool:
      a = ipaddress.ip_address(host)
      return any(a in ifc.network and self._mac(iface, host) == mac for iface, ifc in shared)
    return likely, sweep, check

  def _learn_mac(self, host: str, nets=None):
    """Found on the C4's own hotspot: keep its Wi-Fi address, so it is also found on the home Wi-Fi."""
    a = ipaddress.ip_address(host)
    for iface, ifc in (nets or self._nets())[0]:
      if a in ifc.network:
        mac = self._mac(iface, host)
        if mac and mac != self.pinned_mac():
          params.put(MAC_KEY, mac, block=True)
          cloudlog.info(f"settings_web.jetlink learned the Jetson's Wi-Fi address {mac}")
        return

  def _first(self, hosts: list[str], timeout: float, check=None) -> str | None:
    if not hosts:
      return None
    with ThreadPoolExecutor(max_workers=min(32, len(hosts))) as ex:
      def ok_of(x: str) -> bool:
        return self.probe(x, timeout) and (check is None or check(x))  # probe first: it puts the host in the neighbor table
      for host, ok in zip(hosts, ex.map(ok_of, hosts), strict=True):
        if ok:
          return host
    return None

  def _fresh(self) -> str | None:
    """The found host while it is still fresh. One found on a shared Wi-Fi has its address checked at every reuse:
    another device may take its IP the moment it leaves."""
    with self.lock:
      host, check, shared, seen = self.host, self.host_check, self.host_shared, self.seen
    if not host or time.monotonic() - seen >= SEEN_FRESH:
      return None
    return host if not shared or check is None or check(host) else None

  def find(self, sweep_ok: bool = True) -> str | None:
    """sweep_ok False: no 254-host sweep (the app's C4 tab while driving); the Jetlink page and parked checks still sweep."""
    if host := self._fresh():
      return host
    with self.find_lock:  # one search at a time; others wait for its answer
      if host := self._fresh():
        return host
      now = time.monotonic()
      check, shared = self.host_check, self.host_shared
      host = self.host if self.host and self.probe(self.host, 2.0) and (check is None or check(self.host)) else None
      if not host:
        nets = self._nets()  # read once: a wlan0 that turns from hotspot into client mid-search must not mix both
        likely, sweep = self.candidates(nets)  # fresh each time: a shared Wi-Fi must never inherit the hotspot's list
        h_check = self._on_hotspot_check(nets)
        host, check, shared = self._first(likely, 0.8), h_check, False
        w_likely, w_sweep, w_check = self.wifi_candidates(nets)
        if not host and w_likely:
          host, check, shared = self._first(w_likely, 0.8, w_check), w_check, True
        if not host and (sweep or w_sweep) and sweep_ok and now - self.swept > SWEEP_EVERY:
          self.swept = now
          host, check, shared = self._first(sweep, 0.5), h_check, False
          if not host and w_sweep:
            host, check, shared = self._first(w_sweep, 0.5, w_check), w_check, True
        if host and not shared:
          self._learn_mac(host, nets)
      with self.lock:
        if host != self.host:
          self.cookie = ""  # a cookie is the old Jetson's
          if host:
            cloudlog.info(f"settings_web.jetlink found the page at {host}:{self.port}")
        self.host = host
        self.host_check = check if host else None
        self.host_shared = shared if host else False
        self.seen = time.monotonic() if host else 0.0
      return host

  def lost(self):
    with self.lock:
      self.seen = 0.0

  # ---------- signing in ----------
  def login(self, host: str, pw: str) -> tuple[int, dict]:
    body = json.dumps({"password": pw}).encode()
    c = self._conn(host, 6)
    try:
      c.request("POST", "/api/login", body=body, headers=self._headers(host, {"Content-Type": "application/json", "X-Jetlink": "1",
                                                                            "Content-Length": str(len(body))}, cookie=False))
      r = c.getresponse()
      data = r.read(65536)
      if r.status == 200:
        self._take_cookies(r)
      try:
        obj = json.loads(data or b"{}")
      except ValueError:
        obj = {}
      return r.status, obj if isinstance(obj, dict) else {}
    finally:
      c.close()

  def auto_login(self, host: str, used_cookie: str) -> bool:
    """Signs in again with the kept password, one sign-in at a time. A wrong password is forgotten (the page then asks)
    and "too many tries" is waited out, so automatic tries never keep the Jetson's throttle from letting the user in."""
    with self.login_lock:
      if self.cookie and self.cookie != used_cookie:
        return True  # another request already signed in again
      pw = self.password()
      if not pw or time.monotonic() < self.hold_until:
        return False
      status, obj = self.login(host, pw)
      if status == 200:
        if not self.password():  # signed out on the page meanwhile
          with self.lock:
            self.cookie = ""
          return False
        return True
      if status == 401:
        cloudlog.warning("settings_web.jetlink the kept password is no longer right; forgetting it")
        Jetlink.save_password(None)
      elif status == 429:
        wait = obj.get("retry_after")
        self.hold_until = time.monotonic() + (wait if isinstance(wait, (int, float)) and 0 < wait <= 600 else 30)
      return False

  def request(self, method: str, path: str, body: bytes = b"", headers: dict | None = None, timeout: float = 35.0,
              retry: bool = True) -> tuple[http.client.HTTPConnection, http.client.HTTPResponse]:
    """One request to the Jetson with the C4's sign-in. Signs in again (once) when the Jetson forgot the session."""
    host = self.find()
    if not host:
      raise ConnectionError("no jetlink")
    used_cookie = self.cookie
    hd = self._headers(host, headers)
    if body:
      hd["Content-Length"] = str(len(body))
    c = self._conn(host, timeout)
    try:
      c.request(method, path, body=body or None, headers=hd)
      r = c.getresponse()
    except OSError:
      c.close()
      self.lost()
      raise
    self._take_cookies(r)
    if r.status == 401 and retry and self.password() and path not in ("/api/login", "/api/password"):
      r.read()
      c.close()
      # signed in again: repeat it; otherwise repeat it unsigned so the page gets its own 401 and asks for the password
      self.auto_login(host, used_cookie)
      return self.request(method, path, body, headers, timeout, retry=False)
    return c, r

  # ---------- status card ----------
  def _events(self, seconds: float = 1.5) -> dict:
    """The latest state events the page is given first (link, engine, inventory, server, stats)."""
    got: dict = {}
    try:
      c, r = self.request("GET", "/events", headers={"Accept": "text/event-stream"}, timeout=seconds)
    except Exception:
      return got
    end = time.monotonic() + seconds
    try:
      if r.status != 200:
        return got
      while time.monotonic() < end:
        line = r.fp.readline(1 << 20)
        if not line:
          break
        if line.startswith(b"data: "):
          try:
            ev = json.loads(line[6:])
          except ValueError:
            continue
          if isinstance(ev, dict) and ev.get("event"):
            got[ev["event"]] = ev
          if all(k in got for k in ("link", "engine", "inventory", "stats")):
            break
    except Exception:
      pass
    finally:
      c.close()
    return got

  def status(self, sweep_ok: bool = True) -> dict:
    with self.status_lock:
      fresh = self._status and time.monotonic() - self._status_t < STATUS_FRESH
      if fresh and (self._status.get("found") or self._status_swept or not sweep_ok):  # the Jetlink page doesn't take a no-sweep miss
        return self._status
      self._status, self._status_swept = self._make_status(sweep_ok), sweep_ok
      self._status_t = time.monotonic()
      return self._status

  def _json(self, path: str) -> tuple[int, dict]:
    c, r = self.request("GET", path, timeout=4)
    try:
      data = r.read(1 << 20)
      obj = json.loads(data or b"{}")
      return r.status, obj if isinstance(obj, dict) else {}
    except ValueError:
      return r.status, {}
    finally:
      c.close()

  def _make_status(self, sweep_ok: bool = True) -> dict:
    host = self.find(sweep_ok)
    out: dict = {"found": bool(host), "host": host or "", "port": self.port, "password_saved": bool(self.password())}
    if not host:
      return out
    try:
      _, sess = self._json("/api/session")
      if sess.get("auth") == "required" and not sess.get("signed_in") and self.password() and self.auto_login(host, self.cookie):
        _, sess = self._json("/api/session")
      out["auth"] = sess.get("auth", "")
      out["signed_in"] = bool(sess.get("signed_in"))
      if out["signed_in"]:
        _, sysinfo = self._json("/api/system")
        out["system"] = {k: sysinfo.get(k) for k in ("installed", "jetson", "platform", "version", "server_version", "awake")}
        out["task"] = (sysinfo.get("task") or {}).get("state", "")
      ev = self._events() if out["signed_in"] or out["auth"] == "none" else {}
      if not ev:
        return out
      link, eng, inv, stats = ev.get("link") or {}, ev.get("engine") or {}, ev.get("inventory") or {}, ev.get("stats") or {}
      names = {m.get("sha256"): m.get("name") for m in inv.get("models") or [] if isinstance(m, dict)}
      sha = eng.get("sha256") or inv.get("loaded")
      out["link"] = {"state": link.get("state", ""), "medium": link.get("medium", ""), "client": link.get("client", "")}
      out["engine"] = {"state": eng.get("state", ""), "model": names.get(sha) or (sha[:12] if sha else ""), "frac": eng.get("frac")}
      if stats:
        out["stats"] = {"fps": stats.get("fps"), "ms": (stats.get("served_ms") or {}).get("mean"), "p99": (stats.get("served_ms") or {}).get("p99"),
                        "t": stats.get("t")}
      if inv.get("disk"):
        out["free_bytes"] = inv["disk"].get("free_bytes")
    except Exception:
      cloudlog.exception("settings_web.jetlink.status")
      out["error"] = "The Jetson stopped answering"
    return out


JETLINK = Jetlink()


# ---------- wake / release: the same hold as the PC's `jetlink wake` / `jetlink release` ----------
REPO = Path(__file__).resolve().parents[3]
HOLD_SCRIPT = REPO / "jetlink_repo" / "scripts" / "comma" / "jetlink_hold.py"
HOLD_PATTERN = "[j]etlink_hold.py"  # ours and one started from the PC; the [j] keeps pgrep/pkill off themselves
HOLD_SECS = 600
USB_PORT = "/sys/class/power_supply/usb/typec_mode"  # "Nothing attached" with no live device on the C4's USB-C port
# the loan keeps modeld off the Jetson, so the hold's child ends it as soon as the car goes onroad
UNTIL_ONROAD = """import sys, time
from openpilot.common.params import Params
p, end = Params(), time.monotonic() + float(sys.argv[1])
while time.monotonic() < end and p.get_bool('IsOffroad'):
  time.sleep(1)
"""


class Hold:
  def __init__(self):
    self.lock = threading.Lock()
    self.proc: subprocess.Popen | None = None
    self.until = 0.0
    self.started = 0.0

  def _ours(self) -> bool:
    return self.proc is not None and self.proc.poll() is None

  def state(self) -> dict:
    with self.lock:
      ours = self._ours()
      running = ours or subprocess.run(["pgrep", "-f", HOLD_PATTERN], capture_output=True).returncode == 0
    usb = ""
    for f in glob("/sys/class/udc/*/state"):
      try:
        usb = open(f).read().strip()
      except OSError:
        pass
    try:
      plugged = open(USB_PORT).read().strip() != "Nothing attached"
    except OSError:
      plugged = None  # can't tell
    now = time.monotonic()
    # age: how long our hold has run, so the app can say the Jetson never answered (powered off can't be woken)
    return {"running": running, "left": max(0, round(self.until - now)) if ours else None, "age": round(now - self.started) if ours else None, "usb": usb, "plugged": plugged}

  def wake(self, parked: bool, secs: int = HOLD_SECS) -> tuple[bool, str]:
    if not parked:
      return False, "Park the car first (the hold would keep the driving model off the Jetson)"
    with self.lock:
      self._release()
      env = {**os.environ, "PYTHONPATH": os.pathsep.join(filter(None, (str(REPO), os.environ.get("PYTHONPATH"))))}
      self.proc = subprocess.Popen([sys.executable, str(HOLD_SCRIPT), "--", sys.executable, "-c", UNTIL_ONROAD, str(secs)], cwd=REPO, env=env,
                                   stdin=subprocess.DEVNULL, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, start_new_session=True)
      try:
        self.proc.wait(timeout=1.5)  # no owner (jetlinkd down) or the loan refused: it gives up at once
        self.proc, self.until = None, 0.0
        return False, "Couldn't wake the Jetson (is Jetlink running on the C4?)"
      except subprocess.TimeoutExpired:
        self.started = time.monotonic()
        self.until = self.started + secs
    return True, f"Waking the Jetson; it stays up {secs // 60} min"

  def release(self) -> tuple[bool, str]:
    with self.lock:
      had = self._release()
    return True, "Released; the Jetson sleeps in about 5 min" if had else "No hold was running"

  def _release(self) -> bool:
    had = subprocess.run(["pkill", "-f", HOLD_PATTERN], capture_output=True).returncode == 0
    if self.proc is not None:
      try:
        self.proc.wait(timeout=5)
      except subprocess.TimeoutExpired:
        os.killpg(self.proc.pid, 9)  # the hold leads its own session: its child goes too
        self.proc.wait()
      self.proc = None
    self.until = 0.0
    return had


HOLD = Hold()


# ---------- the proxy, called from settings_web's handler ----------
NOT_FOUND_PAGE = b"""<!doctype html><meta name=viewport content="width=device-width,initial-scale=1"><style>
body{font:17px -apple-system,system-ui,sans-serif;background:#000;color:#fff;display:flex;min-height:90vh;
align-items:center;justify-content:center;text-align:center;padding:24px}
p{color:#8e8e93;font-size:15px}</style><div><h2>Jetson not found</h2><p>The C4 can't see the Jetlink page. Wake the Jetson and put it on the C4's
hotspot (or the same Wi-Fi as the C4), then pull to refresh.</p></div>"""


def _plain(handler, code: int, body: bytes, ctype: str = "application/json"):
  handler.send_response(code)
  handler.send_header("Content-Type", ctype)
  handler.send_header("Content-Length", str(len(body)))
  handler.send_header("Cache-Control", "no-store")
  handler.send_header("X-Content-Type-Options", "nosniff")
  handler.send_header("Referrer-Policy", "no-referrer")
  handler.send_header("X-Frame-Options", "SAMEORIGIN")
  handler.end_headers()
  if handler.command != "HEAD":
    handler.wfile.write(body)


def _err(handler, code: int, msg: str):
  _plain(handler, code, json.dumps({"error": msg}).encode())


PASS_HEADERS = ("Content-Type", "ETag", "Cache-Control", "Retry-After", "X-Content-Type-Options", "Referrer-Policy")
# a phone that drops off the network mid-stream is noticed in ~30 s, so it doesn't keep one of the few stream slots
STREAM_SOCKOPTS = [(socket.SOL_SOCKET, socket.SO_KEEPALIVE, 1)] + [(socket.IPPROTO_TCP, getattr(socket, n), v) for n, v in
                   (("TCP_KEEPIDLE", 15), ("TCP_KEEPINTVL", 5), ("TCP_KEEPCNT", 3), ("TCP_USER_TIMEOUT", 30000)) if hasattr(socket, n)]


def serve(handler, method: str, path: str, raw: bytes | None = None):
  """GET/POST {PREFIX}/... from the phone. `raw` is the already-read POST body."""
  sub = path[len(PREFIX):] or "/"
  allowed = GET_PATHS if method in ("GET", "HEAD") else POST_PATHS
  if sub not in allowed:
    return _err(handler, 404, "not found")
  extra = {}
  if method == "POST":
    hd = handler.headers
    site = hd.get("Sec-Fetch-Site")
    if hd.get("X-Jetlink") != "1" or "application/json" not in (hd.get("Content-Type") or "") or (site and site not in ("same-origin", "none")):
      return _err(handler, 403, "Requests come from the page.")
    if raw is None:
      return _err(handler, 413, "The body is too large.")
    extra = {"Content-Type": "application/json", "X-Jetlink": "1"}
    if sub == "/api/logout":  # signing out on the page = the C4 forgets the Jetlink password
      Jetlink.save_password(None)
      with JETLINK.lock:
        JETLINK.cookie = ""
      return _plain(handler, 200, b'{"ok":true}')
  else:
    if handler.headers.get("If-None-Match"):
      extra["If-None-Match"] = handler.headers["If-None-Match"]
    if sub == "/events":
      extra["Accept"] = "text/event-stream"
  stream = sub == "/events"
  if stream and not JETLINK.streams.acquire(blocking=False):
    return _err(handler, 503, "Too many open Jetlink pages.")
  try:
    try:
      if sub == "/api/login":
        return _login(handler, raw or b"")
      c, r = JETLINK.request("GET" if method == "HEAD" else method, sub, body=raw or b"", headers=extra, timeout=60 if stream else 35)
    except (ConnectionError, OSError, http.client.HTTPException):
      if sub == "/":
        return _plain(handler, 502, NOT_FOUND_PAGE, "text/html; charset=utf-8")
      return _err(handler, 502, "The C4 can't reach the Jetson.")
    try:
      if sub == "/api/password" and r.status == 200:
        try:
          new = json.loads(raw or b"{}").get("new")
        except (ValueError, AttributeError):
          new = None
        if isinstance(new, str) and new:
          Jetlink.save_password(new)
      _relay(handler, r, stream)
    except http.client.HTTPException:  # the Jetson's reply broke off: drop the phone's connection rather than send half of it
      handler.close_connection = True
    finally:
      c.close()
  finally:
    if stream:
      JETLINK.streams.release()


def _login(handler, raw: bytes):
  try:
    pw = json.loads(raw or b"{}").get("password")
  except (ValueError, AttributeError):
    pw = None
  if not isinstance(pw, str) or not pw:
    return _err(handler, 400, "Type the password.")
  host = JETLINK.find()
  if not host:
    return _err(handler, 502, "The C4 can't reach the Jetson.")
  try:
    status, obj = JETLINK.login(host, pw)
  except (OSError, http.client.HTTPException):
    JETLINK.lost()
    return _err(handler, 502, "The C4 can't reach the Jetson.")
  if status == 200:
    JETLINK.hold_until = 0.0
    Jetlink.save_password(pw)
    cloudlog.info("settings_web.jetlink signed in; password kept on the C4")
  _plain(handler, status, json.dumps(obj or {"ok": status == 200}).encode())


def _relay(handler, r: http.client.HTTPResponse, stream: bool):
  handler.send_response(r.status)
  for k in PASS_HEADERS:
    if r.headers.get(k) and not (stream and k == "Cache-Control"):
      handler.send_header(k, r.headers[k])
  if r.headers.get("Content-Security-Policy"):
    handler.send_header("Content-Security-Policy", _frame_policy(r.headers["Content-Security-Policy"]))
  handler.send_header("X-Frame-Options", "SAMEORIGIN")
  if stream:
    handler.send_header("Cache-Control", "no-store")
    handler.send_header("X-Accel-Buffering", "no")
    handler.send_header("Connection", "close")
    handler.end_headers()
    handler.close_connection = True
    try:
      for opt in STREAM_SOCKOPTS:
        handler.connection.setsockopt(*opt)
    except OSError:
      pass
    try:
      while chunk := r.read1(65536):
        handler.wfile.write(chunk)
        handler.wfile.flush()
    except (OSError, TimeoutError):
      pass  # the phone left, or the Jetson went quiet: the page reconnects
    return
  body = r.read(16 << 20)
  if r.status != 304:
    handler.send_header("Content-Length", str(len(body)))
  handler.end_headers()
  if handler.command != "HEAD":
    handler.wfile.write(body)
