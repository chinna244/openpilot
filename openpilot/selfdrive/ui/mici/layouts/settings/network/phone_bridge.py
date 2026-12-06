"""Runs the Wi-Fi / hotspot changes the phone settings app (system/settings_web) asks for, on the UI's own WifiManager.

The hotspot (concurrent ap0 or fallback on wlan0), its band and password belong to this process's WifiManager; a
second WifiManager in another process would fight it. The phone app writes SettingsWebNetRequest; this applies it and
publishes the state back in SettingsWebNetStatus.
"""
import threading
import time

from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.system.ui.lib.wifi_manager import MeteredType

POLL_S = 0.5
STATUS_S = 2.0
HOTSPOT_KEY = "SettingsWebHotspotOn"
READY_TIMEOUT_S = 120.0  # WifiManager setup at boot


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


def remember_hotspot(wm, params) -> None:
  """Every hotspot switch (C4 screen or phone) goes through set_tethering_active; keep the last choice for the next boot."""
  orig = wm.set_tethering_active

  def set_and_remember(active: bool):
    params.put_bool(HOTSPOT_KEY, bool(active))
    orig(active)
  wm.set_tethering_active = set_and_remember


def restore_hotspot(wm, params, timeout=READY_TIMEOUT_S) -> bool:
  """At boot the hotspot is off (nothing in NetworkManager starts it); turn it back on if it was left on."""
  if not params.get_bool(HOTSPOT_KEY):
    return False
  # after WifiManager setup has read the saved band, password and hotspot state, or they'd be overwritten with defaults
  if not wm.ready.wait(timeout):
    cloudlog.warning("phone_bridge: Wi-Fi not ready, hotspot not restored")
    return False
  if wm.is_tethering_active() or not params.get_bool(HOTSPOT_KEY):  # still up (only the UI restarted), or switched off meanwhile
    return False
  cloudlog.info("phone_bridge: turning the hotspot back on (left on before restart)")
  return apply_request(wm, {"op": "tethering", "value": True})


def _restore(wm):
  try:
    restore_hotspot(wm, Params())
  except Exception:
    cloudlog.exception("phone_bridge restore")


def _loop(wm):
  params = Params()
  # requests are a short list with rising ids, so two quick changes (band, then password) both apply
  pending = params.get("SettingsWebNetRequest") or []
  last_id = max((r.get("id", 0) for r in pending if isinstance(r, dict)), default=0)  # never replay one from before this start
  last_status, status_t = None, 0.0
  while True:
    try:
      for req in sorted((r for r in (params.get("SettingsWebNetRequest") or []) if isinstance(r, dict)), key=lambda r: r.get("id", 0)):
        if req.get("id", 0) > last_id:
          last_id = req["id"]
          cloudlog.info(f"phone_bridge {req.get('op')} applied={apply_request(wm, req)}")
          status_t = 0.0
      if time.monotonic() - status_t > STATUS_S:
        status_t = time.monotonic()
        cur = status(wm)
        if cur != last_status:  # write only on change
          params.put("SettingsWebNetStatus", cur)
          last_status = cur
    except Exception:
      cloudlog.exception("phone_bridge")
    time.sleep(POLL_S)


def start(wifi_manager) -> None:
  remember_hotspot(wifi_manager, Params())
  threading.Thread(target=_restore, args=(wifi_manager,), daemon=True, name="phone_bridge_restore").start()  # phone requests keep flowing meanwhile
  threading.Thread(target=_loop, args=(wifi_manager,), daemon=True, name="phone_bridge").start()
