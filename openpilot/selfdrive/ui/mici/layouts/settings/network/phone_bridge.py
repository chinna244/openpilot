"""Runs the Wi-Fi / hotspot changes the phone settings app (system/settings_web) asks for.

networkd owns Wi-Fi and the hotspot (on ap0, or on wlan0 as fallback) and serves several WifiManagers: this has its own, since
the UI's only follows networkd while the C4's network page is open. The phone app writes SettingsWebNetRequest; this applies it
and publishes the state back in SettingsWebNetStatus.
"""
import subprocess
import threading
import time

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.lib.wifi_manager import ConnectStatus, MeteredType, Network, SecurityType, WifiManager

POLL_S = 0.5
STATUS_S = 2.0
HOTSPOT_KEY = "SettingsWebHotspotOn"
AUTO_KEY = "SettingsWebHotspotAuto"
AUTO_OFF_AFTER_S = 600.0  # hotspot stays on this long after the drive / the Jetson hold ends
AUTO_RETRY_S = 30.0  # a start or stop that didn't take is tried again after this
HOLD_PATTERN = "[j]etlink_hold.py"  # the app's Wake (or the PC's); the [j] keeps pgrep off itself
READY_TIMEOUT_S = 120.0  # until networkd is up at boot
SETTLE_S = 30.0  # at boot, time for the client radio to join a known Wi-Fi before the hotspot starts
TRIES, TRY_WAIT_S = 3, 20.0
JOIN_TIMEOUT_S = 35.0  # joining a network, and going back to the previous one after a failed join. networkd gives up after 30
SCAN_TIMEOUT_S = 20.0


class BridgeWifiManager(WifiManager):
  """Shared by the threads here. _loop() keeps it up to date"""

  def __init__(self):
    super().__init__()
    self._active = False
    self._lock = threading.RLock()
    self.ready = threading.Event()  # once networkd has sent the hotspot's band, password and state

  def _request(self, *request, **state):
    with self._lock:
      super()._request(*request, **state)

  def process_callbacks(self):
    with self._lock:
      super().process_callbacks()

  def _update(self, state):
    super()._update(state)
    if self._sock is not None:
      self.ready.set()

  def is_tethering_active(self) -> bool:
    return self._state["hotspot_up"]  # not while it starts, it may fail

  def scan(self, timeout: float = SCAN_TIMEOUT_S) -> list[Network]:
    """The result of a new scan. networkd only scans while somebody asks for it"""
    scans = self._state["scans"]
    self.set_active(True)
    try:
      if not _wait(lambda: self._state["scans"] != scans, timeout):
        raise TimeoutError("no scan results")
      return self.networks
    finally:
      self.set_active(False)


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


def remember_hotspot(wm, params, auto: AutoHotspot | None = None) -> None:  # for the UI's WifiManager and ours
  """Every hotspot switch (C4 screen or phone) goes through set_tethering_active; keep the last choice for the next boot.
  A switch by AutoHotspot passes _auto=True: not remembered, and not a manual override."""
  orig = wm.set_tethering_active

  def set_and_remember(active: bool, _auto: bool = False):
    if not _auto:
      params.put_bool(HOTSPOT_KEY, bool(active))
      if auto is not None:
        auto.manual(active)
    orig(active)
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
  if not wm.ready.is_set():
    return None
  onroad = _onroad()
  want = auto.step(params.get_bool(AUTO_KEY), onroad, not onroad and _hold_running(), wm.is_tethering_active())
  if want is not None:
    cloudlog.info(f"phone_bridge: auto hotspot {'on' if want else 'off'}")
    if want:
      wm.set_ipv4_forward(not _full_prime())
    wm.set_tethering_active(want, _auto=True)
  return want


def scan_wifi(wm) -> list[dict]:
  """Networks around the C4 that it can join, strongest first. Company logins (802.1X), WEP and WPA3-only are left out."""
  nets = [n for n in wm.scan() if not n.is_tethering and n.security_type != SecurityType.UNSUPPORTED]
  return sorted(({"ssid": n.ssid, "signal": n.strength, "secure": n.security_type != SecurityType.OPEN} for n in nets), key=lambda n: -n["signal"])


class WifiPicker:
  """The phone app's network list: scan, and join with a way back to the previous network. One job at a time."""

  def __init__(self, wm, join_timeout=JOIN_TIMEOUT_S, poll=POLL_S):
    self.wm, self.join_timeout, self.poll = wm, join_timeout, poll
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
    self.nets = scan_wifi(self.wm)
    self.scan_failed = False

  def _wait_joined(self, ssid: str) -> bool:
    # the state is never older than our last request, and it's no longer on this network once networkd has given up
    _wait(lambda: self.wm.connected_ssid == ssid or self.wm.wifi_state.ssid != ssid, self.join_timeout, self.poll)
    return self.wm.connected_ssid == ssid

  def _join(self, ssid: str, password: str) -> None:
    wm = self.wm
    prev = wm.wifi_state.ssid  # also one it is still connecting to
    saved = wm.is_connection_saved(ssid)
    if wm.connected_ssid != ssid:
      if saved:  # connect_to_network replaces the saved profile (its password and metered setting): never for a saved one
        wm.activate_connection(ssid)
      else:
        wm.connect_to_network(ssid, password)
      if not self._wait_joined(ssid):
        if not saved:
          wm.forget_connection(ssid)  # also ends the join if networkd is still at it
        if prev and prev != ssid and wm.is_connection_saved(prev):  # networkd may pick another saved one by itself
          wm.activate_connection(prev)
          self._wait_joined(prev)
        self.join = {"ssid": ssid, "state": "failed"}
        cloudlog.warning(f"phone_bridge: Wi-Fi join failed, back on the previous network: {prev is not None and wm.connected_ssid == prev}")
        return
    self.join = {"ssid": ssid, "state": "joined"}


def _wait(cond, timeout: float, poll: float = POLL_S) -> bool:
  t0 = time.monotonic()
  while not cond():
    if time.monotonic() - t0 > timeout:
      return False
    time.sleep(poll)
  return True


def _saved_wifi_in_range(wm) -> bool:
  """Not joined, yet a saved network is visible: the wlan0 hotspot would block it."""
  if wm.wifi_state.status == ConnectStatus.CONNECTED:
    return False
  try:
    return any(wm.is_connection_saved(n.ssid) for n in wm.scan())
  except Exception:
    return True  # unsure: fail toward keeping home Wi-Fi


def restore_hotspot(wm, params, timeout=READY_TIMEOUT_S, settle=SETTLE_S, tries=TRIES, try_wait=TRY_WAIT_S) -> bool:
  """At boot the hotspot is off; turn it back on if it was left on.
  It never takes wlan0 off home Wi-Fi: the client gets time to join first, and networkd doesn't move a failed start next to it
  onto wlan0 (that would block home Wi-Fi on every boot). With no Wi-Fi around, the wlan0 hotspot is still used."""
  if not params.get_bool(HOTSPOT_KEY) or params.get_bool(AUTO_KEY):  # in Auto, AutoHotspot decides
    return False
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
    wm.set_tethering_active(True)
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
      wm.process_callbacks()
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


def start(ui_wifi_manager) -> None:
  auto = AutoHotspot()
  wm = BridgeWifiManager()
  remember_hotspot(ui_wifi_manager, Params(), auto)
  remember_hotspot(wm, Params(), auto)
  threading.Thread(target=_restore, args=(wm,), daemon=True, name="phone_bridge_restore").start()  # phone requests keep flowing meanwhile
  threading.Thread(target=_loop, args=(wm, auto), daemon=True, name="phone_bridge").start()
