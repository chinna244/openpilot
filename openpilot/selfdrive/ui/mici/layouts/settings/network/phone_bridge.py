"""Runs the Wi-Fi / hotspot changes the phone settings app (system/settings_web) asks for, on the UI's own WifiManager.

The hotspot (concurrent ap0 or fallback on wlan0), its band and password belong to this process's WifiManager; a
second WifiManager in another process would fight it. The phone app writes SettingsWebNetRequest; this applies it and
publishes the state back in SettingsWebNetStatus.
"""
import os
import re
import subprocess
import threading
import time

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.lib.wifi_manager import ConnectStatus, MeteredType, WifiState

POLL_S = 0.5
STATUS_S = 2.0
HOTSPOT_KEY = "SettingsWebHotspotOn"
AUTO_KEY = "SettingsWebHotspotAuto"
AUTO_OFF_AFTER_S = 600.0  # hotspot stays on this long after the drive / the Jetson hold ends
AUTO_RETRY_S = 30.0  # a start or stop that didn't take is tried again after this
HOLD_PATTERN = "[j]etlink_hold.py"  # the app's Wake (or the PC's); the [j] keeps pgrep off itself
READY_TIMEOUT_S = 120.0  # WifiManager setup at boot
SETTLE_S = 30.0  # at boot, time for the client radio to join a known Wi-Fi before the hotspot starts
TRIES, TRY_WAIT_S = 3, 20.0
JOIN_TIMEOUT_S = 30.0  # joining a network, and going back to the previous one after a failed join
JOIN_QUEUE_S = 120.0  # hotspot changes asked for before the join run first
JOIN_GONE_S = 2.0  # not joining any more for this long: the join failed


def _full_prime() -> bool:
  try:
    from openpilot.selfdrive.ui.ui_state import ui_state
    return ui_state.prime_state.is_full_prime()
  except Exception:
    return False


def apply_request(wm, req: dict) -> bool:
  op, v = req.get("op"), req.get("value")
  if op == "tethering" and isinstance(v, bool):
    # what the network page sets while it's on screen; without it a hotspot started from here gets forwarding
    # turned off 5 s later and its clients have no internet
    wm.set_ipv4_forward(not _full_prime())
    wm.set_tethering_active(v)
  elif op == "band" and v in ("bg", "a"):
    wm.set_tethering_band(v)
  elif op == "password" and isinstance(v, str) and 8 <= len(v) <= 63 and v.isascii() and v.isprintable():  # WPA passphrase
    wm.set_tethering_password(v)
  elif op == "metered" and v in (0, 1, 2):
    wm.set_current_network_metered(MeteredType(v))
    wm._current_network_metered = MeteredType(v)  # only refreshed while the network page is open; the phone reads it back
  else:
    return False
  return True


def status(wm) -> dict:
  return {"active": wm.is_tethering_active(), "band": wm.tethering_band, "password": wm.tethering_password,
          "ssid": getattr(wm, "_tethering_ssid", ""), "metered": int(wm.current_network_metered), "on_station": wm.tethering_on_station()}


class AutoHotspot:
  """Auto (SettingsWebHotspotAuto): on while driving, off AUTO_OFF_AFTER_S after parking.
  The app's Wake (Jetson hold) also turns it on, in Auto or not, and it goes off AUTO_OFF_AFTER_S after the hold ends
  (with Auto off, only if the hold turned it on). A switch by hand (C4 screen or phone) wins until the next drive start,
  the next Wake, or Auto being turned on."""

  def __init__(self, now=time.monotonic):
    self.now = now
    self.override: bool | None = None
    self.ours = False  # the hotspot is on because of this (not by hand)
    self.last_onroad: bool | None = None  # None until the first step (boot or UI restart)
    self.last_hold = False
    self.last_auto = False
    self.drive_t = float("-inf")  # last time a drive wanted it (counts only in Auto)
    self.hold_t = float("-inf")  # last time the Jetson hold wanted it (counts in any mode)
    self.tried: tuple[bool | None, float] = (None, float("-inf"))

  def manual(self, active: bool) -> None:
    self.override, self.ours = bool(active), False

  def step(self, auto: bool, onroad: bool, hold: bool, active: bool) -> bool | None:
    """The hotspot state to set now, or None to leave it."""
    t = self.now()
    if self.last_onroad is None:  # first step (boot or UI restart): Auto was not just switched
      self.last_auto = auto
      if active and not onroad:
        self.override = True  # parked and already on: keep it as found until the next drive
    if (onroad and self.last_onroad is False) or (hold and not self.last_hold):
      self.override = None
    if auto and not self.last_auto:  # Auto turned on: takes over, an already-on hotspot gets the usual 10 min
      self.override = None
      if active:
        self.drive_t, self.ours = t, True
    if hold:
      self.hold_t = t
    if not auto and self.last_auto and t - self.hold_t >= AUTO_OFF_AFTER_S:
      self.ours = False  # Auto turned off: the hotspot stays as it is
    self.last_onroad, self.last_hold, self.last_auto = onroad, hold, auto
    if auto and onroad:
      self.drive_t = t
    if self.override is not None:
      return None
    want = (auto and t - self.drive_t < AUTO_OFF_AFTER_S) or t - self.hold_t < AUTO_OFF_AFTER_S
    if not auto and not want and not self.ours:
      return None  # Auto off: only undo what the hold turned on
    if want == active:
      if not want:
        self.ours = False
      return None
    if self.tried[0] == want and t - self.tried[1] < AUTO_RETRY_S:
      return None
    self.tried = (want, t)
    self.ours = want
    return want


def remember_hotspot(wm, params, auto: AutoHotspot | None = None) -> None:
  """Every hotspot switch (C4 screen or phone) goes through set_tethering_active; keep the last choice for the next boot.
  A switch by AutoHotspot passes _auto=True: not remembered, and not a manual override."""
  orig = wm.set_tethering_active

  def set_and_remember(active: bool, _auto: bool = False, **kw):
    if not _auto:
      params.put_bool(HOTSPOT_KEY, bool(active))
      if auto is not None:
        auto.manual(active)
    orig(active, **kw)
  wm.set_tethering_active = set_and_remember


def _onroad() -> bool:
  try:
    from openpilot.selfdrive.ui.ui_state import ui_state
    return bool(ui_state.started)
  except Exception:
    return False


def _hold_running() -> bool:
  return subprocess.run(["pgrep", "-f", HOLD_PATTERN], capture_output=True, timeout=5).returncode == 0


def auto_step(wm, params, auto: AutoHotspot) -> bool | None:
  if not wm.ready.is_set():  # until setup has read the saved band and password
    return None
  onroad = _onroad()
  want = auto.step(params.get_bool(AUTO_KEY), onroad, not onroad and _hold_running(), wm.is_tethering_active())
  if want is not None:
    cloudlog.info(f"phone_bridge: auto hotspot {'on' if want else 'off'}")
    if want:
      wm.set_ipv4_forward(not _full_prime())
    wm.set_tethering_active(want, _auto=True, keep_station=want)  # never takes wlan0 off home Wi-Fi
  return want


def scan_wifi(own_ssid: str) -> list[dict]:
  """Networks around the C4 that it can join, strongest first. Asks NetworkManager directly: WifiManager only scans while
  the C4's network page is open. Company logins (802.1X), WEP and WPA3-only are left out, WifiManager can't join them."""
  out = subprocess.run(["nmcli", "-t", "-f", "SIGNAL,SECURITY,SSID", "device", "wifi", "list", "ifname", "wlan0", "--rescan", "yes"],
                       capture_output=True, text=True, errors="replace", timeout=30, check=True,
                       env={**os.environ, "LC_ALL": "C.UTF-8"}).stdout  # nmcli alters names with a curly apostrophe (iPhones) in the C locale
  nets: dict[str, dict] = {}
  for line in out.splitlines():
    signal, _, rest = line.partition(":")
    security, _, ssid = rest.partition(":")
    ssid = re.sub(r"\\(.)", r"\1", ssid)  # nmcli -t escapes ':' and '\'
    kinds = set(security.split()) - {"--"}
    if not ssid or ssid == own_ssid or not signal.isdigit() or "802.1X" in kinds or (kinds and not kinds & {"WPA1", "WPA2"}):
      continue
    if ssid not in nets or int(signal) > nets[ssid]["signal"]:
      nets[ssid] = {"ssid": ssid, "signal": int(signal), "secure": bool(kinds)}
  return sorted(nets.values(), key=lambda n: -n["signal"])


class WifiPicker:
  """The phone app's network list: scan, and join with a way back to the previous network. One job at a time."""

  def __init__(self, wm, join_timeout=JOIN_TIMEOUT_S, gone=JOIN_GONE_S, poll=POLL_S):
    self.wm, self.join_timeout, self.gone, self.poll = wm, join_timeout, gone, poll
    self.nets: list[dict] | None = None  # None until the first scan
    self.scanning = False
    self.scan_failed = False
    self.join: dict | None = None  # {"ssid", "state": joining | joined | failed}
    self._busy = threading.Lock()

  def state(self) -> dict:
    nets = None if self.nets is None else [{**n, "saved": self.wm.is_connection_saved(n["ssid"])} for n in self.nets]
    return {"nets": nets, "scanning": self.scanning, "scan_failed": self.scan_failed, "join": self.join, "current": self.wm.connected_ssid}

  def request(self, req: dict) -> bool:
    op, v = req.get("op"), req.get("value")
    if op == "scan":
      job, args = self._scan, ()
    elif op == "join" and isinstance(v, dict) and isinstance(v.get("ssid"), str) and v["ssid"] and isinstance(v.get("password"), str):
      if self.join is not None and self.join["state"] == "joining":
        return False  # the phone sees the join that runs
      if _onroad() or v["ssid"] == self.wm._tethering_ssid or self.wm.tethering_on_station() or not self.wm.ready.is_set():
        self.join = {"ssid": v["ssid"], "state": "failed"}
        return False
      job, args = self._join, (v["ssid"], v["password"])
    else:
      return False
    if op == "scan":
      if not self.wm.ready.is_set() or not self._busy.acquire(blocking=False):
        return False
      self.scanning = True
    else:
      self.join = {"ssid": v["ssid"], "state": "joining"}

    def run():
      if op == "join":
        self._busy.acquire()  # opening the list starts a scan: a join tapped meanwhile waits for it
      try:
        job(*args)
      except Exception:
        cloudlog.exception(f"phone_bridge {op}")
        if op == "join":
          self.join = {"ssid": v["ssid"], "state": "failed"}
      finally:
        self.scanning = False
        self._busy.release()
    threading.Thread(target=run, daemon=True, name=f"phone_bridge_{op}").start()
    return True

  def _scan(self) -> None:
    self.scan_failed = True  # until it worked
    self.nets = scan_wifi(self.wm._tethering_ssid)
    self.scan_failed = False

  def _wait_joined(self, ssid: str) -> bool:
    started = threading.Event()  # WifiManager runs requests one by one: the time counts from when this one ran
    self.wm._requests.put(started.set)
    if not started.wait(JOIN_QUEUE_S):
      return False
    t0 = t_joining = time.monotonic()
    while self.wm.connected_ssid != ssid:
      t = time.monotonic()
      if self.wm.wifi_state.status == ConnectStatus.CONNECTING and self.wm.wifi_state.ssid in (ssid, None):
        t_joining = t
      if t - t0 > self.join_timeout or t - t_joining > self.gone:
        try:
          self.wm._init_wifi_state()  # a missed signal must not undo a join that worked: ask NetworkManager
        except Exception:  # still goes back to the previous network
          cloudlog.exception("phone_bridge Wi-Fi state")
        if t - t0 > self.join_timeout or self.wm.wifi_state != WifiState(ssid, ConnectStatus.CONNECTING):
          return self.wm.connected_ssid == ssid
        t_joining = t  # still joining: the state was left over from the previous network
      time.sleep(self.poll)
    return True

  def _join(self, ssid: str, password: str) -> None:
    wm = self.wm
    prev = wm.wifi_state.ssid  # also one it is still connecting to
    saved = wm.is_connection_saved(ssid)
    if wm.connected_ssid != ssid:
      if saved:  # connect_to_network deletes the saved profile first (its password and metered setting): never for a saved one
        wm.activate_connection(ssid)
      else:
        wm.connect_to_network(ssid, password)
      if not self._wait_joined(ssid):
        if not saved:
          wm.forget_connection(ssid)  # or the wrong password would count as a saved network
        if not wm._active:  # else "wrong password" shows up when the C4's network page is opened some day
          wm._callback_queue = []
        if prev and prev != ssid:  # even if it looks connected: a join that ran late may still take it off
          wm.activate_connection(prev)
          self._wait_joined(prev)
        self.join = {"ssid": ssid, "state": "failed"}
        cloudlog.warning(f"phone_bridge: Wi-Fi join failed, back on the previous network: {prev is not None and wm.connected_ssid == prev}")
        return
    self.join = {"ssid": ssid, "state": "joined"}


def _wait(cond, timeout: float) -> bool:
  t0 = time.monotonic()
  while not cond():
    if time.monotonic() - t0 > timeout:
      return False
    time.sleep(0.5)
  return True


def _saved_wifi_in_range(wm) -> bool:
  """Not joined, yet a saved network (not our own hotspot) is visible: the wlan0 hotspot would block it."""
  if wm.wifi_state.status == ConnectStatus.CONNECTED:
    return False
  try:
    own = getattr(wm, "_tethering_ssid", "")
    return any(ssid != own and wm.is_connection_saved(ssid) for ssid in _visible_ssids(wm))
  except Exception:
    return True  # unsure: fail toward keeping home Wi-Fi


def _visible_ssids(wm) -> set[str]:
  # WifiManager only scans while the network page is open (inactive at boot), so ask NetworkManager directly
  nets = {n.ssid for n in wm.networks if not n.is_tethering}
  if nets:
    return nets
  out = subprocess.run(["nmcli", "-t", "-f", "SSID", "device", "wifi", "list"], capture_output=True, text=True, timeout=15, check=True).stdout
  return {line.replace("\\:", ":").replace("\\\\", "\\") for line in out.splitlines() if line}


def restore_hotspot(wm, params, timeout=READY_TIMEOUT_S, settle=SETTLE_S, tries=TRIES, try_wait=TRY_WAIT_S) -> bool:
  """At boot the hotspot is off (nothing in NetworkManager starts it); turn it back on if it was left on.
  It never takes wlan0 off home Wi-Fi: the client gets time to join first, and a failed start next to it is retried, not
  moved onto wlan0 (that would block home Wi-Fi on every boot). With no Wi-Fi around, the wlan0 hotspot is still used."""
  if not params.get_bool(HOTSPOT_KEY) or params.get_bool(AUTO_KEY):  # in Auto, AutoHotspot decides
    return False
  # after WifiManager setup has read the saved band, password and hotspot state, or they'd be overwritten with defaults
  if not wm.ready.wait(timeout):
    cloudlog.warning("phone_bridge: Wi-Fi not ready, hotspot not restored")
    return False
  if wm.is_tethering_active() or not params.get_bool(HOTSPOT_KEY):  # still up (only the UI restarted), or switched off meanwhile
    return False
  _wait(lambda: wm.wifi_state.status == ConnectStatus.CONNECTED, settle)
  for i in range(tries):
    if wm.is_tethering_active() or not params.get_bool(HOTSPOT_KEY):
      return False
    if _saved_wifi_in_range(wm):  # a known Wi-Fi is around but not joined yet: wait, never take wlan0 from it
      cloudlog.info("phone_bridge: known Wi-Fi in range but not joined, hotspot restore waits")
      if not _wait(lambda: wm.wifi_state.status == ConnectStatus.CONNECTED, try_wait):
        continue
    cloudlog.info(f"phone_bridge: turning the hotspot back on (left on before restart), try {i + 1}")
    wm.set_ipv4_forward(not _full_prime())
    wm.set_tethering_active(True, keep_station=True)
    if _wait(wm.is_tethering_active, try_wait):
      return True
  cloudlog.warning("phone_bridge: hotspot not restored, Wi-Fi left as it is")
  return False


def _restore(wm):
  try:
    restore_hotspot(wm, Params())
  except Exception:
    cloudlog.exception("phone_bridge restore")


def _loop(wm, auto: AutoHotspot):
  params = Params()
  # requests are a short list with rising ids, so two quick changes (band, then password) both apply
  pending = params.get("SettingsWebNetRequest") or []
  last_id = max((r.get("id", 0) for r in pending if isinstance(r, dict)), default=0)  # never replay one from before this start
  last_status, status_t = None, 0.0
  picker = WifiPicker(wm)
  while True:
    try:
      for req in sorted((r for r in (params.get("SettingsWebNetRequest") or []) if isinstance(r, dict)), key=lambda r: r.get("id", 0)):
        if req.get("id", 0) > last_id:
          last_id = req["id"]
          cloudlog.info(f"phone_bridge {req.get('op')} applied={picker.request(req) if req.get('op') in ('scan', 'join') else apply_request(wm, req)}")
          status_t = 0.0
      if time.monotonic() - status_t > STATUS_S:
        status_t = time.monotonic()
        try:
          auto_step(wm, params, auto)
        except Exception:  # never stops the status the phone reads
          cloudlog.exception("phone_bridge auto hotspot")
        cur = {**status(wm), "wifi": picker.state()}
        if cur != last_status:  # write only on change
          params.put("SettingsWebNetStatus", cur)
          last_status = cur
    except Exception:
      cloudlog.exception("phone_bridge")
    time.sleep(POLL_S)


def start(wifi_manager) -> None:
  auto = AutoHotspot()
  remember_hotspot(wifi_manager, Params(), auto)
  threading.Thread(target=_restore, args=(wifi_manager,), daemon=True, name="phone_bridge_restore").start()  # phone requests keep flowing meanwhile
  threading.Thread(target=_loop, args=(wifi_manager, auto), daemon=True, name="phone_bridge").start()
