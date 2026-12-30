"""Phone notifications (Web Push) sent by the C4 itself: update ready, C4 problem, drive report ready.

The iPhone app subscribes from https://comma4.duckdns.org (Web Push needs a secure page added to the home screen).
Messages are encrypted for each phone (RFC 8291, aes128gcm) and signed with the C4's own VAPID key (RFC 8292);
Apple's/Google's push service can't read them. Keys and subscriptions live in push.json (owner-only file).
"""
import base64
import json
import os
import threading
import time
from urllib.parse import urlsplit

from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.car import tire_pressure
from openpilot.system.settings_web import drive_report, storage

FILE = "push.json"
EVENTS = ("update", "problem", "report")
MAX_SUBS = 10
JWT_TTL_S = 3600
SEND_TIMEOUT_S = 5  # the app's "Send Test" waits 6 s
PUSH_HOSTS = ("web.push.apple.com", "fcm.googleapis.com", "updates.push.services.mozilla.com", "notify.windows.com")
PROBLEM_CONFIRM_S = 60.0  # a process must stay down this long before it counts
THERMAL_REPEAT_S = 1800.0
STORAGE_REPEAT_S = 86400.0
STORAGE_LOW_PCT = 10
REPORT_RECENT_S = 6 * 3600  # don't buzz for old drives the report worker catches up on
BACKOFF_MAX_S = 3600.0
TIRE_CLEAR_PSI = 1.0  # a tire is only told about again after it was this far above the limit
BATTERY_WARN_V = 0.15  # parked drain is ~0.1 V/h (C4 logs 2026-12-08): about 1.5 h of warning


def b64u(b: bytes) -> str:
  return base64.urlsafe_b64encode(b).rstrip(b"=").decode()


def unb64u(s: str) -> bytes:
  return base64.urlsafe_b64decode(s + "=" * (-len(s) % 4))


def _hkdf(salt: bytes, ikm: bytes, info: bytes, length: int) -> bytes:
  from cryptography.hazmat.primitives import hashes
  from cryptography.hazmat.primitives.kdf.hkdf import HKDF
  return HKDF(algorithm=hashes.SHA256(), length=length, salt=salt, info=info).derive(ikm)


def _pub_bytes(priv) -> bytes:
  from cryptography.hazmat.primitives import serialization
  return priv.public_key().public_bytes(serialization.Encoding.X962, serialization.PublicFormat.UncompressedPoint)


def encrypt(payload: bytes, ua_public: bytes, auth_secret: bytes, as_private=None, salt: bytes | None = None) -> bytes:
  """RFC 8291 message body (one aes128gcm record). as_private/salt are only passed by the test vector."""
  from cryptography.hazmat.primitives.asymmetric import ec
  from cryptography.hazmat.primitives.ciphers.aead import AESGCM
  as_private = as_private or ec.generate_private_key(ec.SECP256R1())
  as_public = _pub_bytes(as_private)
  ecdh = as_private.exchange(ec.ECDH(), ec.EllipticCurvePublicKey.from_encoded_point(ec.SECP256R1(), ua_public))
  ikm = _hkdf(auth_secret, ecdh, b"WebPush: info\x00" + ua_public + as_public, 32)
  salt = salt or os.urandom(16)
  cek = _hkdf(salt, ikm, b"Content-Encoding: aes128gcm\x00", 16)
  nonce = _hkdf(salt, ikm, b"Content-Encoding: nonce\x00", 12)
  ct = AESGCM(cek).encrypt(nonce, payload + b"\x02", None)  # 0x02: last (only) record
  return salt + (4096).to_bytes(4, "big") + bytes([len(as_public)]) + as_public + ct


def push_payload(title: str, body: str, url: str, tag: str, origin: str) -> bytes:
  """title/body/url/tag for sw.js, plus a declarative push (WebKit, iOS 18.4+): the phone shows it itself and opens
  `navigate` when it's tapped, with no service worker in between (iOS drops taps on an app in the background,
  WebKit bug 282935, and ignores showNotification's navigate). Not mutable: the worker isn't asked to change it.
  Other browsers ignore web_push and sw.js shows title/body/url as before. navigate must be absolute (the app's https origin)."""
  d = {"title": title, "body": body, "url": url, "tag": tag}
  if origin.startswith("https://") and url.startswith("/"):
    d.update(web_push=8030, notification={"title": title, "body": body, "navigate": origin.rstrip("/") + url, "tag": tag})
  return json.dumps(d).encode()


def vapid_header(priv, endpoint: str, sub: str, now: float | None = None) -> str:
  from cryptography.hazmat.primitives import hashes
  from cryptography.hazmat.primitives.asymmetric import ec
  from cryptography.hazmat.primitives.asymmetric.utils import decode_dss_signature
  u = urlsplit(endpoint)
  claims = {"aud": f"{u.scheme}://{u.netloc}", "exp": int((now or time.time()) + JWT_TTL_S), "sub": sub}  # noqa: TID251 - wall clock (timestamps the phone shows / JWT expiry)
  signing = b64u(json.dumps({"typ": "JWT", "alg": "ES256"}, separators=(",", ":")).encode()) + "." + \
            b64u(json.dumps(claims, separators=(",", ":")).encode())
  r, s = decode_dss_signature(priv.sign(signing.encode(), ec.ECDSA(hashes.SHA256())))
  jwt = signing + "." + b64u(r.to_bytes(32, "big") + s.to_bytes(32, "big"))
  return f"vapid t={jwt}, k={b64u(_pub_bytes(priv))}"


class Notes:
  """The last notifications a phone took, each unread until its page was opened in the app. iOS often only brings an app from
  the background to the front when a notification is tapped, without its link (WebKit bug 268797): the app then asks for the
  newest one here."""
  FILE, KEEP, SHOW_S, FRESH_S = "notes.json", 30, 86400, 300

  def __init__(self):
    self._lock = threading.Lock()
    data = storage.load_json(self.FILE, [])
    keys = {"id", "t", "title", "body", "url", "tag", "read"}
    self._notes = [n for n in data if isinstance(n, dict) and keys <= n.keys()] if isinstance(data, list) else []

  def add(self, title: str, body: str, url: str, tag: str) -> None:
    with self._lock:
      now = time.time()  # noqa: TID251 - wall clock (timestamps the phone shows / JWT expiry)
      for n in self._notes:  # a newer one of the same kind replaces it
        n["read"] = n["read"] or n["tag"] == tag
      last = self._notes[-1]["id"] if self._notes else 0
      self._notes.append({"id": max(last + 1, int(now * 1000)), "t": now, "title": title, "body": body,
                          "url": url.removeprefix("/"), "tag": tag, "read": False})
      del self._notes[:-self.KEEP]
      storage.save_json(self.FILE, self._notes)

  def read(self, link: str | int, key: str = "url") -> bool:
    """link: a page (every notification for it) or one notification's id."""
    with self._lock:
      hit = [n for n in self._notes if not n["read"] and link == n["id" if isinstance(link, int) else key]]
      for n in hit:
        n["read"] = True
      if hit:
        storage.save_json(self.FILE, self._notes)
      return bool(hit)

  def _view(self, n: dict) -> dict:
    return {**n, "age": round(time.time() - n["t"], 1)}  # noqa: TID251 - wall clock (timestamps the phone shows / JWT expiry)

  def newest(self) -> dict | None:
    """The newest one while it is unread and from the last day, and how many unread ones came in the last minutes ("fresh": a
    lost tap can be any of them). None with a clock that is behind it (the C4 just started)."""
    with self._lock:
      n = self._view(self._notes[-1]) if self._notes and not self._notes[-1]["read"] else None
      if n:
        n["fresh"] = sum(not x["read"] and n["t"] + n["age"] - x["t"] < self.FRESH_S for x in self._notes)
    return n if n and 0 <= n["age"] < self.SHOW_S else None

  def all(self) -> list[dict]:
    with self._lock:
      return [self._view(n) for n in reversed(self._notes)]


class Push:
  def __init__(self):
    self._lock = threading.Lock()
    self.notes = Notes()
    data = storage.load_json(FILE, {})
    self._data = data if isinstance(data, dict) else {}
    self._priv = None
    self._backoff: dict[str, tuple[int, float]] = {}  # endpoint -> (failures in a row, next try, monotonic)

  def _save(self):
    storage.save_json(FILE, self._data)

  def _key(self):
    from cryptography.hazmat.primitives import serialization
    from cryptography.hazmat.primitives.asymmetric import ec
    if self._priv is None:
      pem = self._data.get("vapid")
      if pem:
        self._priv = serialization.load_pem_private_key(pem.encode(), password=None)
      else:
        self._priv = ec.generate_private_key(ec.SECP256R1())
        self._data["vapid"] = self._priv.private_bytes(serialization.Encoding.PEM, serialization.PrivateFormat.PKCS8,
                                                       serialization.NoEncryption()).decode()
        self._save()
    return self._priv

  def public_key(self) -> str:
    with self._lock:
      return b64u(_pub_bytes(self._key()))

  def _subs(self) -> list:
    return self._data.setdefault("subs", [])

  def find(self, endpoint: str) -> dict | None:
    with self._lock:
      s = next((s for s in self._subs() if s["endpoint"] == endpoint), None)
      return {"events": s["events"]} if s else None

  def subscribe(self, sub, events, origin: str) -> tuple[bool, str]:
    try:
      endpoint, keys = sub["endpoint"], sub["keys"]
      p256dh, auth = unb64u(keys["p256dh"]), unb64u(keys["auth"])
      u = urlsplit(endpoint)
      host_ok = any(u.hostname == h or (u.hostname or "").endswith("." + h) for h in PUSH_HOSTS)
      ok = u.scheme == "https" and host_ok and len(p256dh) == 65 and len(auth) == 16
    except (KeyError, TypeError, ValueError, AttributeError):
      ok = False
    if not ok:
      return False, "That phone subscription isn't valid"
    events = [e for e in events if e in EVENTS] if isinstance(events, list) else list(EVENTS)
    with self._lock:
      self._key()
      subs = [s for s in self._subs() if s["endpoint"] != endpoint]
      subs.append({"endpoint": endpoint, "p256dh": keys["p256dh"], "auth": keys["auth"], "events": events,
                   "origin": origin, "added": time.time()})  # noqa: TID251 - wall clock (timestamps the phone shows / JWT expiry)
      self._data["subs"] = subs[-MAX_SUBS:]
      self._save()
    return True, "Notifications on"

  def set_events(self, endpoint: str, events) -> bool:
    with self._lock:
      s = next((s for s in self._subs() if s["endpoint"] == endpoint), None)
      if not s or not isinstance(events, list):
        return False
      s["events"] = [e for e in events if e in EVENTS]
      self._save()
    return True

  def unsubscribe(self, endpoint: str) -> None:
    with self._lock:
      self._data["subs"] = [s for s in self._subs() if s["endpoint"] != endpoint]
      self._save()

  def send(self, event: str | None, title: str, body: str, url: str = "/", tag: str = "", endpoint: str | None = None, urgent: bool = False) -> int:
    """Encrypt + POST to every subscribed phone (or just one endpoint). Returns how many accepted it.
    urgent: also to phones in backoff (the last chance before a power-off)."""
    import requests
    with self._lock:
      priv = self._key()
      now = time.monotonic()
      subs = [dict(s) for s in self._subs() if (endpoint is None or s["endpoint"] == endpoint) and (event is None or event in s["events"])
              and (endpoint is not None or urgent or self._backoff.get(s["endpoint"], (0, 0.0))[1] <= now)]  # a Test always tries
      if urgent:  # working phones first (hardwared waits at most 10 s)
        subs.sort(key=lambda s: self._backoff.get(s["endpoint"], (0, 0.0))[1] > now)
    ok, gone = 0, []
    for s in subs:
      try:
        sub_claim = s.get("origin") if (s.get("origin") or "").startswith("https://") else "mailto:c4@localhost"
        payload = push_payload(title, body, url, tag or event or "c4", s.get("origin") or "")
        r = requests.post(s["endpoint"], data=encrypt(payload, unb64u(s["p256dh"]), unb64u(s["auth"])), timeout=(3, SEND_TIMEOUT_S - 3),
                          headers={"TTL": "86400", "Urgency": "normal", "Content-Encoding": "aes128gcm",
                                   "Content-Type": "application/octet-stream", "Authorization": vapid_header(priv, s["endpoint"], sub_claim)})
        if r.status_code in (404, 410):
          gone.append(s["endpoint"])  # the phone removed the app or turned notifications off
        elif r.ok:
          ok += 1
          if ok == 1:  # at once: the phone may already be opening it
            try:
              self.notes.add(title, body, url, tag or event or "c4")
            except OSError:
              cloudlog.exception("settings_web.notes")
          self._backoff.pop(s["endpoint"], None)
        else:
          self._failed(s["endpoint"])
          cloudlog.warning(f"settings_web.push {r.status_code} {r.text[:200]}")
      except Exception as e:
        self._failed(s["endpoint"])
        cloudlog.warning(f"settings_web.push failed: {type(e).__name__}")
    for ep in gone:
      self.unsubscribe(ep)
    return ok

  def _failed(self, endpoint: str) -> None:
    """Wait 30 s, 1 min, 2 min ... up to an hour before trying a failing phone again (offline C4, clock not set yet)."""
    n = self._backoff.get(endpoint, (0, 0.0))[0] + 1
    self._backoff[endpoint] = (n, time.monotonic() + min(BACKOFF_MAX_S, 30.0 * 2 ** (n - 1)))

  def has_subs(self) -> bool:
    with self._lock:
      return bool(self._subs())

  def wants(self, event: str) -> bool:
    with self._lock:
      return any(event in s["events"] for s in self._subs())

  def state(self, key: str, default=None):
    with self._lock:
      return self._data.get("sent", {}).get(key, default)

  def set_state(self, key: str, value) -> None:
    with self._lock:
      self._data.setdefault("sent", {})[key] = value
      self._save()


def _duration(s: float) -> str:  # like the app's fmtDur
  m = round(s / 60)
  return f"{m} min" if m < 60 else f"{m // 60} h {m % 60} min"


class Notifier:
  """Turns C4 state into notifications, each sent once (or at most every so often)."""

  def __init__(self, push: Push):
    self.push = push
    self._down_since: dict[str, float] = {}
    self._sent_down: set[str] = set()  # per boot
    self._thermal_t = -1e9

  def check(self, update_desc: str | None, procs: list | None, device: dict | None, now: float | None = None) -> list[str]:
    now = time.monotonic() if now is None else now
    sent = []
    # each one is remembered only once a phone took it, so a failed send (offline) is tried again next time
    if update_desc and update_desc != self.push.state("update"):
      version = update_desc.split(" / ")[0]
      if self.push.send("update", "Update ready", f"{version} is downloaded. Tap to install.", url="/#/p/software", tag="update"):
        self.push.set_state("update", update_desc)
        sent.append("update")
    if procs is not None:
      down = {p["name"] for p in procs if p.get("should") and not p.get("running")}
      self._down_since = {n: self._down_since.get(n, now) for n in down}
      self._sent_down &= down  # back up: a later failure alerts again
      for n, t in self._down_since.items():
        if n not in self._sent_down and now - t >= PROBLEM_CONFIRM_S:
          if self.push.send("problem", "C4 problem", f"{n} stopped and isn't coming back.", url="/#/d/logs", tag=f"proc-{n}"):
            self._sent_down.add(n)
            sent.append(f"proc:{n}")
    if device:
      if device.get("thermal") in ("red", "danger") and now - self._thermal_t > THERMAL_REPEAT_S:
        if self.push.send("problem", "C4 is overheating", f"{device.get('temp')} °C. openpilot may slow down or stop.", url="/#/d/logs", tag="thermal"):
          self._thermal_t = now
          sent.append("thermal")
      free = device.get("storage_free")
      wall = time.time()  # noqa: TID251 - wall clock (timestamps the phone shows / JWT expiry)
      if free is not None and free < STORAGE_LOW_PCT and wall - (self.push.state("storage", 0) or 0) > STORAGE_REPEAT_S:
        if self.push.send("problem", "C4 storage almost full", f"{free}% free. Old drives get deleted first.", url="/#/t/drive", tag="storage"):
          self.push.set_state("storage", wall)
          sent.append("storage")
    return sent

  def installed(self, commit: str, branch: str) -> bool:
    """Once the C4 runs a commit it didn't run before (an update finished installing and building).
    The first commit ever seen is only remembered."""
    last = self.push.state("running")
    if not commit or commit == last:
      return False
    if last is None or not self.push.wants("update"):  # nobody to tell: remembered, so turning alerts on later can't announce an old one
      self.push.set_state("running", commit)
      return False
    if self.push.send("update", "Update installed", f"Now running {commit[:10]}" + (f" ({branch})." if branch else "."), url="/#/p/software", tag="installed"):
      self.push.set_state("running", commit)
      return True
    return False

  def battery(self, median: float | None, hours: float | None, limit: float | None, driving: bool) -> bool:
    """Once per parking, when the parked car battery is within BATTERY_WARN_V of the C4's shutdown voltage."""
    if driving:
      if self.push.state("battery_warned"):
        self.push.set_state("battery_warned", False)  # charged on the drive: warn again on the next parking
      return False
    if median is None or limit is None or self.push.state("battery_warned") or median > limit + BATTERY_WARN_V:
      return False
    when = "soon" if hours is None else (f"in about {round(hours * 60)} min" if hours < 1 else f"in about {hours:.1f} h")
    body = f"Car battery {median:.2f} V. The C4 turns off at {limit:.1f} V, {when} at this rate."
    if self.push.send("problem", "Car battery getting low", body, url="/#/d/battery", tag="battery"):
      self.push.set_state("battery_warned", True)
      return True
    return False

  def tires(self, saved, rotation=None) -> bool:
    """Once per tire that falls below VERY_LOW_PSI (the TirePressures and TireRotation params), again only after it was
    filled. Remembered by tire number, which stays when a rotation moves the tire."""
    view = tire_pressure.view(saved, rotation)
    wheels = {view["tire"][w]: x | {"name": tire_pressure.name(w, view["unsure"])} for w, x in view["wheels"].items()}
    told = self.push.state("tires_low") or []
    keep = [w for w in told if w in wheels and (wheels[w]["psi"] is None or wheels[w]["psi"] < tire_pressure.VERY_LOW_PSI + TIRE_CLEAR_PSI)]
    if keep != told:
      self.push.set_state("tires_low", keep)
    low = [w for w, x in wheels.items() if x["level"] == "very_low"]
    if not set(low) - set(keep):
      return False
    body = ", ".join(f"{wheels[w]['name'].capitalize()} {wheels[w]['psi']:.1f} psi" for w in low) + ". Add air when you can."
    if self.push.send("problem", "Low tire pressure", body, url="/#/x/vehicle", tag="tires"):
      self.push.set_state("tires_low", sorted({*keep, *low}))
      return True
    return False

  def report_ready(self, rep: dict) -> bool:
    end = rep.get("end") or 0
    if time.time() - end > REPORT_RECENT_S:  # noqa: TID251 - wall clock (timestamps the phone shows / JWT expiry)
      return False
    n = len(rep.get("disengagements") or [])
    fuel = rep.get("fuel") or {}
    parts = [f"{rep.get('miles', 0)} mi", _duration(rep.get("duration_s") or 0)]
    if fuel.get("mpg") is not None:
      parts.append(f"{fuel['mpg']} mpg")
    if fuel.get("end") is not None:
      parts.append(f"fuel {fuel['end']}%")
    body = " · ".join([*parts, f"openpilot {drive_report.openpilot_pct(rep) or 0}%", f"{n} disengagement{'s' if n != 1 else ''}"])
    hb = len(rep.get("hard_brakes") or [])
    if hb:
      body += f" · {hb} hard brake{'s' if hb != 1 else ''}"
    self.push.send("report", "Drive report", body, url=f"/#/r/{rep['route']}", tag=f"report-{rep['route']}")
    return True
