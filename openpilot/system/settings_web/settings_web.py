#!/usr/bin/env python3
"""Phone settings app: serves the device settings (sunnylink settings_ui.json) to a phone on the local network.

Reads and writes go through sunnylinkd's getParamsMetadata / saveParams, so blocked params, redirects and
onroad-cycle handling stay in one place. On top of that, every write is re-checked here against the schema:
only schema keys, never info/blocked/attested items, and only while the item's visibility and enablement
rules hold (offroad_only, not_engaged, capability, param...) on the device's current state.
"""
from __future__ import annotations

import base64
import gzip
import ipaddress
import itertools
import json
import math
import os
import re
import signal
import socket
import subprocess
import sys
import threading
import time
from http import HTTPStatus
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import parse_qs, unquote, urlsplit
from datetime import datetime
from pathlib import Path
from zoneinfo import ZoneInfo

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog
from openpilot.common.time_helpers import system_time_valid
from openpilot.sunnypilot.selfdrive.car import tire_pressure, trip_fuel
from openpilot.sunnypilot.system.ble import connect_phone, grants
from openpilot.sunnypilot.system.eps_flash.page import newer_heartbeat, stamp
from openpilot.system.settings_web import backup, drive_data, drive_report, fuel_log, jetlink_web, storage
from openpilot.system.settings_web.history import SettingsHistory
from openpilot.system.settings_web.battery import BatteryLog
from openpilot.system.settings_web.push import Notifier, Push
from openpilot.system.settings_web.vehicle_live import VehicleLive
from openpilot.system.ui.lib.wifi_manager import networkd_state

PORT = int(os.getenv("SETTINGS_WEB_PORT", "8088"))
STATIC_DIR = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")
STATIC_FILES = {
  "/": ("index.html", "text/html; charset=utf-8"),
  "/index.html": ("index.html", "text/html; charset=utf-8"),
  "/app.js": ("app.js", "text/javascript"),  # the app's code; index.html loads it as /app.js?v=<ui_version>
  "/manifest.json": ("manifest.json", "application/manifest+json"),
  "/icon.png": ("icon.png", "image/png"),
  "/icon-maskable.png": ("icon-maskable.png", "image/png"),  # black full-bleed icon for Android (Chrome shapes it, no white plate)
  "/launch.png": ("launch.png", "image/png"),  # iPhone 16 Pro Max launch screen (dark, tab bar only), shown by iOS while the app starts
  "/c4.png": ("c4.png", "image/png"),  # comma 4 device icon (selfdrive/assets/icons_mici/settings/device_icon.png)
  "/hls.min.js": ("hls.min.js", "text/javascript"),  # hls.js 1.5.13 (Apache-2.0), for browsers without native HLS
  "/sw.js": ("sw.js", "text/javascript"),  # service worker: shows the C4's push notifications
}
CAPS_TTL_S = 5.0


def ui_version() -> str:
  """Changes when an update replaces the page or its code, so an open app reloads itself."""
  try:
    return "-".join(str(os.stat(os.path.join(STATIC_DIR, n)).st_mtime_ns) for n in ("index.html", "app.js"))
  except OSError:
    return ""
STATE_EXTRA_KEYS = ("IsOffroad", "IsEngaged", "IsMetric", "ParamsVersion")
# Phone policy (owner's choice 2026-12-05): every setting is changeable, also while driving ("offroad_only" is
# dropped). Only settings that restart openpilot or replace control stay locked while engaged, where engaged also
# counts MADS steering-only (see App.engaged).
PHONE_NOT_ENGAGED = {
  "OffroadModeRequested", "LateralManeuverMode", "LongitudinalManeuverMode", "JoystickDebugMode",  # swap control processes
  # re-read live by controlsd / torqued / selfdrived: would change steering or engagement mid-drive
  "TorqueParamsOverrideEnabled", "TorqueParamsOverrideLatAccelFactor", "TorqueParamsOverrideFriction", "CustomTorqueParams",
  "LiveTorqueParamsToggle", "MadsMainCruiseAllowed", "MadsUnifiedEngagementMode",
}
# one test mode at a time, as the C4's developer panel does
EXCLUSIVE_MODES = ("JoystickDebugMode", "LongitudinalManeuverMode", "LateralManeuverMode")
# read when a drive starts: a change while the car is on applies next drive
STARTUP_ONLY = {"Mads", "MazdaTjaButton", "MazdaAutoHold", "MazdaTurnSignalExtend", "EnforceTorqueControl", "NeuralNetworkLateralControl",
                "LateralJerkTorqueController", "TorqueControlTune", "TorqueControlTuneBig", "MadsSteeringMode", "MadsMainCruiseAllowed",
                "MadsUnifiedEngagementMode", "LiveTorqueParamsRelaxedToggle"}
# asked before the change is sent
PHONE_CONFIRM = {
  "OffroadModeRequested": "openpilot stops and the car goes offroad until you turn this off.",
  "LateralManeuverMode": "Replaces normal steering with a test sequence. NOT for road use.",
  "LongitudinalManeuverMode": "Replaces normal gas and brake with a test sequence. NOT for road use.",
  "JoystickDebugMode": "Replaces openpilot's controls with joystick control. NOT for road use.",
  "SshEnabled": "Lets anyone with your SSH key log in to the C4.",
  "AdbEnabled": "Opens ADB debugging on the C4.",
  "TailscaleEnabled": "Opens remote access to the C4 over Tailscale.",
  "EnableCopyparty": "Starts a file server on the C4.",
  "EnableGithubRunner": "Lets GitHub run jobs on the C4.",
}
ENGAGED_STALE_S = 1.5
IGNITION_STALE_S = 5.0
CONTROLS_PERIOD_S = 0.25  # watch_controls wakes at most ~4x/s (the phone polls at 1 Hz; engaged stays well inside ENGAGED_STALE_S)
# cellular interfaces: never serve them (a carrier 10.x address is "private" too)
CELLULAR_IFACE_PREFIXES = ("rmnet", "wwan", "ccmni", "rev_rmnet", "qmapmux")

params = Params()
_write_lock = threading.Lock()


# ---------- schema rules (same semantics as the sunnylink frontend) ----------

def _num(v):
  if isinstance(v, bool):
    return float(v)
  if isinstance(v, (int, float)):
    return float(v)
  try:
    return float(v)
  except (TypeError, ValueError):
    return None


def values_equal(a, b) -> bool:
  if isinstance(a, bool) or isinstance(b, bool):
    return bool(a) == bool(b) if not isinstance(a, str) and not isinstance(b, str) else str(a).lower() == str(b).lower()
  na, nb = _num(a), _num(b)
  if na is not None and nb is not None:
    return math.isclose(na, nb, abs_tol=1e-6)
  return a == b


def eval_rule(rule: dict, ctx: dict) -> bool:
  t = rule.get("type")
  if t == "offroad_only":
    return bool(ctx["values"].get("IsOffroad"))
  if t == "not_engaged":
    return not ctx["values"].get("IsEngaged")
  if t == "capability":
    return values_equal(ctx["caps"].get(rule.get("field")), rule.get("equals"))
  if t == "param":
    return values_equal(ctx["values"].get(rule.get("key")), rule.get("equals"))
  if t == "param_compare":
    a, b = _num(ctx["values"].get(rule.get("key"))), _num(rule.get("value"))
    if a is None or b is None:
      return False
    return {">": a > b, "<": a < b, ">=": a >= b, "<=": a <= b}.get(rule.get("op"), False)
  if t == "not":
    return not eval_rule(rule.get("condition", {}), ctx)
  if t == "any":
    return any(eval_rule(r, ctx) for r in rule.get("conditions", []))
  if t == "all":
    return all(eval_rule(r, ctx) for r in rule.get("conditions", []))
  return False  # unknown rule: fail closed


def rules_ok(rules, ctx) -> bool:
  return all(eval_rule(r, ctx) for r in (rules or []))


def index_items(schema: dict) -> dict[str, dict]:
  """key -> {item, gates: [rule lists that must all hold], readonly: bool}. Gates include the section and sub-panel."""
  out: dict[str, dict] = {}

  def add(item, gates, readonly):
    key = item.get("key")
    if key and key not in out:
      out[key] = {"item": item, "gates": gates + [item.get("visibility") or [], item.get("enablement") or []],
                  "readonly": readonly or item.get("widget") == "info"}
    for sub in item.get("sub_items", []) or []:
      add(sub, gates + [item.get("visibility") or []], readonly)

  for panel in schema.get("panels", []):
    p_ro = False  # phone policy: remote_configurable / attestation don't apply (see tighten)
    for section in panel.get("sections", []):
      s_gates = [section.get("visibility") or [], section.get("enablement") or []]
      s_ro = p_ro
      for item in section.get("items", []):
        add(item, s_gates, s_ro)
      for sp in section.get("sub_panels", []) or []:
        trig = [sp["trigger_condition"]] if sp.get("trigger_condition") else []
        for item in sp.get("items", []):
          add(item, s_gates + [trig], s_ro)
    for item in panel.get("items", []) or []:
      add(item, [], p_ro)
  for brand, data in schema.get("vehicle_settings", {}).items():
    items = data.get("items", []) if isinstance(data, dict) else data
    brand_gate = [{"type": "capability", "field": "brand", "equals": brand}]
    for item in items:
      add(item, [brand_gate], False)
  return out


def tighten(schema: dict, not_engaged_keys: set[str]) -> None:
  """Applies the phone policy to the schema, so the app shows and the server enforces the same rules."""
  # offroad_only becomes "no restriction": true where it is required, false under an odd number of "not"s
  def strip(rules, negated=False):
    out = []
    for r in rules or []:
      if r.get("type") == "offroad_only":
        out.append({"type": "any" if negated else "all", "conditions": []})
        continue
      r = dict(r)
      if "condition" in r:
        r["condition"] = strip([r["condition"]], negated != (r.get("type") == "not"))[0]
      if "conditions" in r:
        r["conditions"] = strip(r["conditions"], negated)
      out.append(r)
    return out

  def walk(x):
    if isinstance(x, dict):
      for f in ("visibility", "enablement"):
        if isinstance(x.get(f), list):
          x[f] = strip(x[f])
      if isinstance(x.get("trigger_condition"), dict):
        x["trigger_condition"] = strip([x["trigger_condition"]])[0]
      x.pop("remote_configurable", None) if x.get("remote_configurable") is False else None
      x.pop("attestation_required", None)
      if "key" in x and "widget" in x:
        x.pop("blocked", None)
        x.pop("requires_attestation", None)
        if x["key"] in not_engaged_keys and not any(r.get("type") == "not_engaged" for r in x.get("enablement") or []):
          x["enablement"] = [*(x.get("enablement") or []), {"type": "not_engaged"}]
        if x["key"] in PHONE_CONFIRM:
          x["confirm"] = PHONE_CONFIRM[x["key"]]
      for v in x.values():
        walk(v)
    elif isinstance(x, list):
      for v in x:
        walk(v)
  walk(schema)


def rule_keys(schema: dict) -> set[str]:
  keys: set[str] = set()

  def walk(x):
    if isinstance(x, dict):
      if x.get("type") in ("param", "param_compare") and "key" in x:
        keys.add(x["key"])
      for v in x.values():
        walk(v)
    elif isinstance(x, list):
      for v in x:
        walk(v)
  walk(schema)
  return keys


def validate_value(item: dict, value, ctx: dict):
  """Returns (ok, normalized value or error message)."""
  widget = item.get("widget")
  if widget == "toggle":
    if not isinstance(value, bool):
      return False, "expected on/off"
    return True, value
  options = item.get("options")
  if options:
    for opt in options:
      if values_equal(opt.get("value"), value) and not isinstance(value, bool):
        if not rules_ok(opt.get("enablement"), ctx):
          return False, f"{opt.get('label', value)} is not available right now"
        return True, opt.get("value")
    return False, "not one of the choices"
  if "min" in item and "max" in item:
    v = _num(value)
    if v is None or isinstance(value, bool) or not math.isfinite(v):
      return False, "expected a number"
    lo, hi, step = float(item["min"]), float(item["max"]), float(item.get("step") or 0)
    if v < lo - 1e-9 or v > hi + 1e-9:
      return False, f"must be between {item['min']} and {item['max']}"
    if step > 0:
      v = lo + round((v - lo) / step) * step
      v = round(v, 6)
    return True, v
  return False, "this setting can't be changed from the phone"


def encode_for_save(key: str, value) -> str:
  ptype = params.get_type(key).name
  if ptype == "BOOL":
    raw = "1" if value else "0"
  elif ptype == "INT":
    raw = str(int(round(float(value))))
  elif ptype == "FLOAT":
    raw = repr(float(value))
  elif ptype == "JSON":
    raw = json.dumps(value)
  else:
    raw = str(value)
  return base64.b64encode(raw.encode()).decode()


def read_value(key: str):
  try:
    v = params.get(key)
    if v is None:
      v = params.get_default_value(key)
  except Exception:
    return None
  if isinstance(v, (bytes, bytearray)):
    return None
  return v


def gpu_usage_percent() -> int:
  """hardwared's reading until upstream dropped it (2026-12-30); 0 where the GPU driver doesn't give one"""
  try:
    used, total = Path("/sys/class/kgsl/kgsl-3d0/gpubusy").read_text().split()
    return round(100 * int(used) / int(total))
  except (OSError, ValueError, ZeroDivisionError):
    return 0


# ---------- server state ----------

class App:
  def __init__(self):
    self._schema: dict | None = None
    self._index: dict[str, dict] = {}
    self._keys: list[str] = []
    self._caps: dict = {}
    self._caps_t = 0.0
    self._lock = threading.Lock()
    self._ctl_engaged = False
    self._ctl_t = -1e9
    self.model_progress: dict | None = None
    self.model_t = -1e9
    self.device_stats: dict | None = None
    self.live: dict | None = None
    self.procs: tuple[float, list] | None = None

  @staticmethod
  def _device_stats(ds, pandas, ds_t) -> dict:
    """Live health for the app header: from deviceState (hardwared) and pandaStates (car battery voltage)."""
    cpu = list(ds.cpuUsagePercent)
    volt = next((p.voltage for p in pandas if p.voltage > 0), 0) if len(pandas) else 0
    return {"t": ds_t, "cpu": round(sum(cpu) / len(cpu)) if cpu else None, "gpu": gpu_usage_percent(), "mem": ds.memoryUsagePercent,
            "storage_free": round(ds.freeSpacePercent), "temp": round(ds.maxTempC), "fan": ds.fanSpeedPercentDesired,
            # the comma four has no INA231, so powerDrawW is always 0 there: use the SOM's battery-side draw
            "power_w": round(ds.powerDrawW or ds.somPowerDrawW, 2), "thermal": str(ds.thermalStatus), "voltage": round(volt / 1000, 1) if volt else None,
            "volts": volt / 1000 if volt else None,
            "ignition": any(p.ignitionLine or p.ignitionCan for p in pandas) if len(pandas) else None}

  @staticmethod
  def _model_progress(bundle) -> dict | None:
    """Selected bundle's download: status name and overall fraction across its artifacts."""
    try:
      if not bundle.ref:
        return None
      prog = [m.artifact.downloadProgress for m in bundle.models]
      frac = sum(p.progress for p in prog) / max(len(prog), 1) / 100.0 if prog else 0.0
      return {"ref": bundle.ref, "name": bundle.displayName, "status": str(bundle.status), "progress": max(0.0, min(1.0, frac))}
    except Exception:
      return None

  @staticmethod
  def _live(ss, sp, cs) -> dict:
    """What the driver sees: speed, set speed, engagement and the current alert."""
    v_set = cs.vCruiseCluster if 0 < cs.vCruiseCluster < 250 else cs.vCruise  # what the dash shows, when the car reports it
    return {"t": time.monotonic(), "speed": round(cs.vEgo, 2), "set_kph": round(v_set, 1) if cs.cruiseState.enabled and 0 < v_set < 250 else None,
            "enabled": ss.enabled, "mads": sp.mads.enabled, "cruise": cs.cruiseState.enabled, "personality": str(ss.personality),
            "alert1": ss.alertText1, "alert2": ss.alertText2, "alert_status": str(ss.alertStatus), "gear": str(cs.gearShifter)}

  def watch_controls(self, stop: threading.Event):
    # never dies: while it isn't updating, engaged() fails closed when the car is on
    while not stop.is_set():
      try:
        sm = messaging.SubMaster(["selfdriveState", "selfdriveStateSP", "carState", "modelManagerSP", "deviceState", "pandaStates", "managerState"])
        while not stop.is_set():
          sm.update(500)
          stop.wait(CONTROLS_PERIOD_S)
          if sm.updated["deviceState"] or sm.updated["pandaStates"]:
            self.device_stats = self._device_stats(sm["deviceState"], sm["pandaStates"], sm.recv_time["deviceState"])
          if sm.updated["modelManagerSP"]:
            self.model_progress = self._model_progress(sm["modelManagerSP"].selectedBundle)
            self.model_t = time.monotonic()
          if sm.updated["managerState"]:
            self.procs = (time.monotonic(), [{"name": p.name, "running": p.running, "should": p.shouldBeRunning, "exit": p.exitCode}
                                             for p in sm["managerState"].processes])
          if sm.updated["selfdriveState"]:
            # stock cruise counts too: an onroad cycle under active stock ACC hands control back mid-drive
            self._ctl_engaged = bool(sm["selfdriveState"].enabled or sm["selfdriveStateSP"].mads.enabled or sm["carState"].cruiseState.enabled)
            self._ctl_t = time.monotonic()
            self.live = self._live(sm["selfdriveState"], sm["selfdriveStateSP"], sm["carState"])
      except Exception:
        cloudlog.exception("settings_web.watch_controls")
        stop.wait(5.0)

  def ignition(self) -> bool | None:
    """Car ignition from pandaStates; None when unknown (no panda or stale)."""
    st = self.device_stats
    if not st or time.monotonic() - st["t"] > IGNITION_STALE_S:
      return None
    return st.get("ignition")

  def engaged(self) -> bool:
    """openpilot engaged OR MADS steering OR stock cruise. Car on with no fresh selfdriveState: assume engaged (fail closed).
    Forced offroad mode with the ignition on is not parked: selfdriveState is absent, so it fails closed too."""
    if parked():
      return False
    if time.monotonic() - self._ctl_t > ENGAGED_STALE_S:
      return True
    return self._ctl_engaged

  def metadata(self) -> dict:
    from openpilot.sunnypilot.sunnylink.athena.params_guard import onroad_cycle_params
    from openpilot.sunnypilot.sunnylink.athena.sunnylinkd import getParamsMetadata
    meta = json.loads(gzip.decompress(base64.b64decode(getParamsMetadata())))
    tighten(meta, PHONE_NOT_ENGAGED | onroad_cycle_params())
    with self._lock:
      self._schema = meta
      self._index = index_items(meta)
      self._keys = sorted(set(self._index) | rule_keys(meta) | set(STATE_EXTRA_KEYS))
      self._caps = meta.get("capabilities", {})
      self._caps_t = time.monotonic()
    return meta

  def caps(self) -> dict:
    if self._schema is None:
      self.metadata()
    elif time.monotonic() - self._caps_t > CAPS_TTL_S:
      from openpilot.sunnypilot.sunnylink.capabilities import generate_capabilities
      try:
        self._caps = generate_capabilities()
      except Exception:
        cloudlog.exception("settings_web.caps")
      self._caps_t = time.monotonic()
    return self._caps

  def state(self) -> dict:
    caps = self.caps()
    values = {k: read_value(k) for k in self._keys}
    values["IsEngaged"] = self.engaged()
    stats = self.device_stats if self.device_stats and time.monotonic() - self.device_stats["t"] < 10 else None
    live = self.live if self.live and not values.get("IsOffroad") and time.monotonic() - self.live["t"] < 3 else None
    loc = device_location()
    if loc:
      loc["place"] = place_name_nowait(loc["lat"], loc["lng"])
    return {"values": values, "caps": caps, "device": stats, "live": live, "location": loc, "maps": bool(mapbox_token()), "ui": ui_version(),
            "note": PUSH.notes.newest() if PUSH else None}

  def set_value(self, key: str, value, source: str = "phone") -> tuple[bool, str]:
    from openpilot.sunnypilot.sunnylink.athena.params_guard import BLOCKED_PARAMS, onroad_cycle_params
    from openpilot.sunnypilot.sunnylink.athena.sunnylinkd import saveParams
    from openpilot.sunnypilot.sunnylink.utils import save_param_from_base64_encoded_string
    caps = self.caps()
    entry = self._index.get(key)
    if entry is None:
      return False, "This setting can't be changed from the phone"
    if entry["readonly"]:
      return False, "This is a status, not a setting"
    if key == "UpdateRequest":  # sunnylink's update buttons: updates go through the Software page and its parked checks
      return False, "Use the Software page"
    with _write_lock:
      ctx = {"values": {k: read_value(k) for k in self._keys}, "caps": caps}
      engaged = self.engaged()
      if key == "OffroadModeRequested" and value is False:
        # leaving offroad mode is allowed, as on the C4 screen, and so is withdrawing a request hardwared has not applied yet
        engaged = False
      ctx["values"]["IsEngaged"] = engaged
      busy = "Disengage first" if not ctx["values"].get("IsOffroad") else "Turn the car off first"
      if not all(rules_ok(g, ctx) for g in entry["gates"]):
        return False, busy if engaged else "Not available right now"
      if (key in onroad_cycle_params() or key in PHONE_NOT_ENGAGED) and engaged:
        return False, busy
      ok, norm = validate_value(entry["item"], value, ctx)
      if not ok:
        return False, norm
      if key == "AdbEnabled" and norm and not parked():
        return False, "Turn the car off first (ADB shares the USB port with Jetlink)"
      if HISTORY:
        HISTORY.mark([key, *EXCLUSIVE_MODES] if key in EXCLUSIVE_MODES else [key], source)
      if key in EXCLUSIVE_MODES and norm:
        for other in EXCLUSIVE_MODES:
          if other != key and params.get_bool(other):
            params.put_bool(other, False, block=True)
      if key in BLOCKED_PARAMS:
        # sunnylink may never write these (SSH/ADB/Tailscale); the phone app on the C4's own network may
        save_param_from_base64_encoded_string(key, encode_for_save(key, norm))
      else:
        saveParams({key: encode_for_save(key, norm)})
      if not values_equal(read_value(key), norm):
        return False, "The device didn't accept the change"
    cloudlog.info(f"settings_web.set {key}={norm!r}")
    if key in STARTUP_ONLY and not ctx["values"].get("IsOffroad"):
      return True, "Applies next drive"
    return True, ""


APP: App | None = None
HISTORY: SettingsHistory | None = None
# Settings outside the settings list (Network/Cloud/Software pages, C4 screen) the history watches too.
# key -> (title, None = undo puts the old value back, else where to change it: the param alone doesn't apply it)
HISTORY_EXTRA = {
  "SettingsWebHotspotAuto": ("Auto hotspot", None),  # AutoHotspot reads it every 2 s
  "SettingsWebHotspotOn": ("Hotspot (last switch by hand)", "the Network page"),
  "BluetoothAllowed": ("Bluetooth", None),
  "KonikUploadsEnabled": ("Konik backups", None),
  "DisablePowerDown": ("Never power down", None),
  "SunnylinkEnabled": ("sunnylink", "the C4 screen"),
  "GsmApn": ("Mobile data APN", "the C4 screen"),
  "GithubUsername": ("GitHub SSH user", "the C4 screen"),
  "UpdaterTargetBranch": ("Update branch", "the Software page"),
  "OsmLocationTitle": ("Offline map region", "the C4 screen"),
  "MapboxToken": ("Mapbox token", "where you entered it"),
  "SettingsWebCommaToken": ("comma login", "its Cloud drives page"),
  "SettingsWebKonikToken": ("Konik login", "its Cloud drives page"),
  "JetlinkWebPassword": ("Jetlink password", "the Jetlink page"),
  "AssistNowToken": ("AssistNow token", "where you entered it"),
}
HISTORY_HIDDEN = frozenset({"MapboxToken", "SettingsWebCommaToken", "SettingsWebKonikToken", "JetlinkWebPassword", "AssistNowToken"})
HISTORY_UNSET_OK = HISTORY_HIDDEN | {"GsmApn", "GithubUsername", "OsmLocationTitle"}  # not UpdaterTargetBranch: cleared every start
HISTORY_BOOLS = ("SettingsWebHotspotAuto", "SettingsWebHotspotOn", "KonikUploadsEnabled", "DisablePowerDown", "SunnylinkEnabled")


def history_value(key: str):
  v = read_value(key)
  return False if v is None and key in HISTORY_BOOLS else v  # never set = off, so the first switch-on counts
PUSH: Push | None = None
NOTIFIER: Notifier | None = None


def parked() -> bool:
  """Offroad and the ignition not on. Offroad mode (OffroadModeRequested) sets IsOffroad while driving; ignition catches that.
  Unknown ignition (panda down) falls back to IsOffroad so a stuck C4 can still be restarted."""
  return params.get_bool("IsOffroad") and not (APP and APP.ignition())


# ---------- cloud: Konik and comma connect ----------

ONLINE_PING_S = 80.0  # athena pings about every minute
DRIVES_TTL_S = 30.0  # parked: stat + xattr on every file of every drive (~0.1-0.2 s); upload progress every 30 s is enough
DRIVES_TTL_ONROAD_S = 60.0  # stat + xattr on every file: rarer while driving
_drives_cache: tuple[float, list] = (-1e9, [])


def _ping_age(key: str) -> float | None:
  ping = params.get(key)
  if not isinstance(ping, int) or ping <= 0:
    return None
  return max(0.0, (time.monotonic_ns() - ping) / 1e9)


CLOCK_JUMP_S = 3600.0  # more than this between two minutes of a drive: the clock was set
_drive_starts: dict[str, float] = {}  # every route on the C4 -> when it started


def _drive_start(segs: list[tuple[int, float, bool]], report: dict | None) -> float:
  """When the drive started, from its segments (number, time, being recorded) and the log's own clock.

  A finished segment's time is the end of its minute, a recorded one's is its start. The C4 can start a drive with an old
  clock until the time arrives: only segments after that count, and the log's clock only when it agrees with them.
  The earliest of them, because a segment can run longer than a minute."""
  report = report or {}
  segs = sorted(segs, reverse=True)
  seg, t, recording = segs[0]
  for s in segs[1:]:
    if t - s[1] > CLOCK_JUMP_S:
      break
    seg, t, recording = s
  length = 0 if recording else min(60, report.get("duration_s") or 60) if len(segs) == 1 else 60
  start, wall = t - seg * 60 - length, report.get("start_wall")
  return wall if wall and abs(wall - start) <= CLOCK_JUMP_S else start


def scan_drives(limit: int = 60) -> list[dict]:
  """Routes on the C4, newest first, with how much of each reached Konik and comma connect."""
  global _drives_cache, _drive_starts
  if time.monotonic() - _drives_cache[0] < (DRIVES_TTL_S if params.get_bool("IsOffroad") else DRIVES_TTL_ONROAD_S):
    return _drives_cache[1]
  from openpilot.common.hardware.hw import Paths
  from openpilot.system.loggerd import konik_queue
  root = Paths.log_root()
  routes: dict[str, dict] = {}
  segs: dict[str, list[tuple[int, float, bool]]] = {}
  try:
    folders = os.listdir(root)
  except OSError:
    folders = []
  for folder in folders:
    route, sep, seg = folder.rpartition("--")
    if not sep or not seg.isdecimal() or not konik_queue.valid_route(route):
      continue
    path = os.path.join(root, folder)
    try:
      names = os.listdir(path)
      made = os.stat(path).st_mtime
      # the logs' time: the folder's changes again when a lock left by a power cut is removed
      t = max((os.stat(os.path.join(path, n)).st_mtime for n in names if n.startswith(("rlog", "qlog")) and not n.endswith(".lock")), default=made)
    except OSError:
      continue
    r = routes.setdefault(route, {"route": route, "start": t, "end": t, "segments": 0, "bytes": 0, "recording": False,
                                  "konik_done": 0, "konik_total": 0, "comma_qlog_done": 0, "comma_done": 0, "comma_total": 0})
    r["segments"] += 1
    r["end"] = max(r["end"], t)
    locked = any(n.endswith(".lock") for n in names)
    segs.setdefault(route, []).append((int(seg), made if locked else t, locked))
    if locked:
      r["recording"] = True
    for n in names:
      fp = os.path.join(path, n)
      if n.endswith(".lock") or not os.path.isfile(fp):
        continue
      try:
        r["bytes"] += os.path.getsize(fp)
        comma = konik_queue.marker(fp, "user.upload") == b"1"
        r["comma_total"] += 1
        r["comma_done"] += comma
        if n in ("qlog", "qlog.zst"):
          r["comma_qlog_done"] += comma
        if n in konik_queue.ARCHIVE_FILES:
          r["konik_total"] += 1
          r["konik_done"] += konik_queue.marker(fp, konik_queue.UPLOAD_ATTR_NAME) == b"1"
      except OSError:
        continue
  for route, r in routes.items():
    r["report"] = drive_report.summary(route)
    r["start"] = _drive_start(segs[route], r["report"])
  _drive_starts = {route: r["start"] for route, r in routes.items()}
  out = sorted(routes.values(), key=lambda r: r["start"], reverse=True)[:limit]
  _drives_cache = (time.monotonic(), out)
  return out


# --- remote API (comma: the device's own key; Konik: the owner's login token, kept on the C4) ---

API_TIMEOUT = 12
PAIRED_TTL_S = 300.0
LIST_TTL_S = 60.0
ALL_DRIVES = 10000  # Konik had 498 on 2026-12-30, about 5 more a day
FILES_TTL_S = 1500.0  # signed links last about an hour
STATS_TTL_S = 300.0
TIMELINE_TTL_S = 900.0  # a drive still uploading gains segments
TIMELINE_MAX_SEGS = 180
TIMELINE_DEADLINE_S = 30.0
_remote_cache: dict = {}
_remote_lock = threading.Lock()


_key_locks: dict = {}
CACHE_MAX = 400  # one entry per drive/segment viewed: bounded, oldest dropped first


def _prune_cache():  # with _remote_lock held
  if len(_remote_cache) > CACHE_MAX:
    for k in sorted((k for k in _remote_cache if k[0] != "routes"), key=lambda k: _remote_cache[k][0])[:len(_remote_cache) - CACHE_MAX // 2]:
      _remote_cache.pop(k, None)
  if len(_key_locks) > CACHE_MAX:
    for k in [k for k, lk in _key_locks.items() if not lk.locked()]:
      _key_locks.pop(k, None)


def _cached(key, ttl, fn):
  """TTL cache; concurrent misses on one key share a single fetch."""
  def hit():
    with _remote_lock:
      h = _remote_cache.get(key)
      return h if h and time.monotonic() - h[0] < ttl else None
  h = hit()
  if h:
    return h[1]
  with _remote_lock:
    _prune_cache()
    klock = _key_locks.setdefault(key, threading.Lock())
  with klock:
    h = hit()  # another request may have fetched it while we waited
    if h:
      return h[1]
    val = fn()
    with _remote_lock:
      _remote_cache[key] = (time.monotonic(), val)
    return val


def _api(svc: str, path: str, user: bool = False):
  """GET a comma/Konik API path; returns parsed JSON or raises RuntimeError with a short reason."""
  import requests
  if svc == "comma":
    from openpilot.common.api import Api, API_HOST
    dongle = params.get("DongleId") or ""
    # the owner's login lists every drive; the device's own key works for device info and a few drives
    host, token = API_HOST, ((params.get("SettingsWebCommaToken") or "").strip() if user else "") or Api(dongle).get_token()
  else:
    from openpilot.common.api.konik import KonikApi, API_HOST
    dongle = params.get("KonikDongleId") or ""
    token = (params.get("SettingsWebKonikToken") or "").strip() if user else KonikApi(dongle).get_token()
    if not token:
      raise RuntimeError("needs your Konik login")
    host = API_HOST
  r = requests.get(f"{host}/{path.format(dongle=dongle)}", headers={"Authorization": f"JWT {token}"}, timeout=API_TIMEOUT)
  if r.status_code in (400, 401, 403):
    raise RuntimeError("login expired or not allowed" if user else "not allowed")
  r.raise_for_status()
  return r.json()


_paired: dict = {}  # svc -> (checked_at, True/False/None)


def is_paired(svc: str):
  """Last known pairing state; refreshed in the background so a page never waits on the internet. None = unknown."""
  t, val = _paired.get(svc, (-1e9, None))
  if time.monotonic() - t > PAIRED_TTL_S:
    _paired[svc] = (time.monotonic(), val)  # one refresh at a time

    def fetch():
      try:
        _paired[svc] = (time.monotonic(), bool(_api(svc, "v1.1/devices/{dongle}").get("is_paired")))
      except Exception:
        _paired[svc] = (time.monotonic() - PAIRED_TTL_S + 30, val)  # retry in 30 s
    threading.Thread(target=fetch, daemon=True).start()
  return val


def _segments_route(r: dict) -> dict:
  start, end = r.get("start_time_utc_millis") or 0, r.get("end_time_utc_millis") or 0
  return {"fullname": r.get("fullname"), "start": start / 1000, "end": end / 1000, "distance_mi": r.get("distance") or r.get("length"),
          "segments": (r.get("maxqlog") if r.get("maxqlog") is not None else len(r.get("segment_numbers") or []) - 1) + 1,
          "start_lat": r.get("start_lat"), "start_lng": r.get("start_lng"), "end_lat": r.get("end_lat"), "end_lng": r.get("end_lng"),
          "platform": r.get("platform"), "git_commit": (r.get("git_commit") or "")[:7], "git_branch": r.get("git_branch"),
          "thumb": _thumb(r)}


def _route_url(r: dict) -> str:
  u = r.get("url")
  return u.rstrip("/") if isinstance(u, str) and u.startswith("https://") else ""


def _thumb(r: dict) -> str | None:
  """Preview frame the server made for the drive (connect's sprite.jpg), from a middle segment."""
  u = _route_url(r)
  if not u:
    return None
  segs = r.get("segment_numbers") or [0]
  return f"{u}/{segs[len(segs) // 2]}/sprite.jpg"


def remote_timeline(svc: str, fullname: str) -> dict | None:
  """Engaged stretches of a cloud drive from the server's per-segment events.json (what connect's timeline uses)."""
  if svc not in ("comma", "konik") or not _route_ok(fullname):
    return None
  with _remote_lock:
    hit = _remote_cache.get(("routes", svc))
  r = next((x for x in (hit[1] if hit else []) if x.get("fullname") == fullname), None)
  url = _route_url(r) if r else ""
  if not url:  # only links the server gave us: never fetch a URL from the phone
    return None
  segs = [n for n in (r.get("segment_numbers") or []) if isinstance(n, int)]
  if not segs and isinstance(r.get("maxqlog"), int):
    segs = list(range(r["maxqlog"] + 1))
  segs = segs[:TIMELINE_MAX_SEGS]
  if not segs:
    return None
  dur = max(0, (r.get("end_time_utc_millis") or 0) - (r.get("start_time_utc_millis") or 0))

  def fetch():
    import requests
    from concurrent.futures import ThreadPoolExecutor

    deadline = time.monotonic() + TIMELINE_DEADLINE_S

    def one(n):
      if time.monotonic() > deadline:
        return None
      try:
        res = requests.get(f"{url}/{n}/events.json", timeout=API_TIMEOUT)
        return res.json() if res.status_code == 200 else None
      except Exception:
        return None
    first = one(segs[0])
    if first is None:  # this server has no events for the drive: don't try every segment
      return None
    with ThreadPoolExecutor(6) as ex:
      got = [first, *ex.map(one, segs[1:])]
    states = sorted((e.get("route_offset_millis") or 0, bool((e.get("data") or {}).get("enabled")))
                    for g in got if isinstance(g, list) for e in g if isinstance(e, dict) and e.get("type") == "state")
    spans, on = [], None
    for t, en in states:
      if en and on is None:
        on = t
      elif not en and on is not None:
        spans.append([on, t])
        on = None
    end = max(dur, states[-1][0] if states else 0)
    if on is not None:
      spans.append([on, end])
    return {"duration": end, "engaged": spans}
  try:
    return _cached(("timeline", svc, fullname), TIMELINE_TTL_S, fetch)  # a miss (None) is cached too
  except Exception:
    return None


def report_view(route: str) -> dict | None:
  """The saved report without its route map (that has its own request), with the same start as the drive lists."""
  rep = drive_report.full(route)
  if not rep:
    return None
  scan_drives()
  start = _drive_starts.get(route)
  return {k: v for k, v in rep.items() if k != "path"} | ({"start": start, "start_wall": None} if start else {})


def remote_drives(svc: str, every: bool = False) -> dict:
  """The newest 60 cloud drives, or every one with its ring (the Konik page)."""
  key = ("drives", svc, every)

  def fetch():
    q = "v1/devices/{dongle}/routes_segments?limit=" + str(ALL_DRIVES if every else 60)
    routes = _api(svc, q, user=True)
    got = [r for r in routes if isinstance(r, dict)]
    with _remote_lock:
      if not every:  # keep the older drives a full list brought: the page that shows them looks them up here
        names, hit = {r.get("fullname") for r in got}, _remote_cache.get(("routes", svc))
        got += [r for r in (hit[1] if hit else []) if r.get("fullname") not in names]
      _remote_cache[("routes", svc)] = (time.monotonic(), got)
    out = [_segments_route(r) for r in routes if isinstance(r, dict) and r.get("fullname")]
    out.sort(key=lambda r: r["start"], reverse=True)
    return {"drives": out}
  try:
    drives = _cached(key, LIST_TTL_S, fetch)["drives"]
    if svc == "konik":  # its end can be minutes early: the C4 knows better while it has the drive
      ends = {d["route"]: d["end"] for d in scan_drives() if not d["recording"]}
      drives = [{**d, "end": ends.get(d["fullname"].split("|")[-1], d["end"])} for d in drives]
    if every:
      rings = drive_report.rings()
      drives = [{**d, "ring": rings.get(d["fullname"].split("|")[-1])} for d in drives]
    return {"ok": True, "drives": drives, "stats": remote_stats(svc)}
  except Exception as e:
    with _remote_lock:
      _remote_cache.pop(key, None)
    return {"ok": False, "error": str(e) if isinstance(e, RuntimeError) else "Couldn't reach the server", "drives": [], "stats": remote_stats(svc)}


def remote_stats(svc: str) -> dict | None:
  """All-time and weekly totals. The device's own key is enough on both servers, so these show without a login."""
  try:
    return _cached(("stats", svc), STATS_TTL_S, lambda: _api(svc, "v1.1/devices/{dongle}/stats"))
  except Exception:
    return None


def _route_ok(name) -> bool:
  import re
  return isinstance(name, str) and re.fullmatch(r"[0-9a-f]{16}\|[A-Za-z0-9_-]{1,80}", name) is not None


def remote_playlist(svc: str, fullname: str) -> str | None:
  """HLS playlist of the drive's road camera preview (qcamera), from signed file links."""
  if svc not in ("comma", "konik") or not _route_ok(fullname):
    return None
  files = _cached(("files", svc, fullname), FILES_TTL_S, lambda: _api(svc, f"v1/route/{fullname}/files", user=True))
  urls = [u for u in (files.get("qcameras") or []) if isinstance(u, str) and u.startswith("https://")]
  if not urls:
    return None
  def seg(u):
    import re
    m = re.search(r"--(\d+)/qcamera", u) or re.search(r"/(\d+)/qcamera", u)
    return int(m.group(1)) if m else 0
  urls.sort(key=seg)
  lines = ["#EXTM3U", "#EXT-X-VERSION:3", "#EXT-X-TARGETDURATION:61", "#EXT-X-MEDIA-SEQUENCE:0", "#EXT-X-PLAYLIST-TYPE:VOD"]
  for i, u in enumerate(urls):
    if i and seg(u) != seg(urls[i - 1]) + 1:
      lines.append("#EXT-X-DISCONTINUITY")  # a segment that never uploaded
    lines += ["#EXTINF:60.0,", u]
  lines.append("#EXT-X-ENDLIST")
  return "\n".join(lines) + "\n"


def remote_segdata(svc: str, fullname: str, seg: str, lists_only: bool = False) -> dict | None:
  """Drive page data of a cloud drive: one segment's qlog, fetched by the C4 from the server's own signed links."""
  import re
  if svc not in ("comma", "konik") or not _route_ok(fullname) or not (seg == "" or (seg.isdecimal() and len(seg) <= 4)):
    return None
  files = _cached(("files", svc, fullname), FILES_TTL_S, lambda: _api(svc, f"v1/route/{fullname}/files", user=True))
  def by_seg(kind):
    out = {}
    for u in files.get(kind) or []:
      m = isinstance(u, str) and u.startswith("https://") and (re.search(rf"--(\d+)/{kind[:-1]}", u) or re.search(rf"/(\d+)/{kind[:-1]}", u))
      if m:
        out[int(m.group(1))] = u
    return out
  qlogs, vsegs = by_seg("qlogs"), sorted(by_seg("qcameras"))
  if lists_only:
    return {"segs": sorted(qlogs), "vsegs": vsegs}
  if not qlogs:
    return None
  n = int(seg) if seg else min(qlogs)
  data = drive_data.remote_segment(("remote", svc, fullname, n), qlogs[n], fullname.split("|")[1], n) if n in qlogs else None
  return {**data, "segs": sorted(qlogs), "vsegs": vsegs, "files": {}} if data else None


def local_playlist(route: str) -> str | None:
  from openpilot.common.hardware.hw import Paths
  from openpilot.system.loggerd import konik_queue
  if not konik_queue.valid_route(route):
    return None
  root = Paths.log_root()
  segs = []
  try:
    for folder in os.listdir(root):
      r, _, seg = folder.rpartition("--")
      if r == route and seg.isdecimal() and os.path.isfile(os.path.join(root, folder, "qcamera.ts")):
        segs.append(int(seg))
  except OSError:
    return None
  if not segs:
    return None
  lines = ["#EXTM3U", "#EXT-X-VERSION:3", "#EXT-X-TARGETDURATION:61", "#EXT-X-MEDIA-SEQUENCE:0", "#EXT-X-PLAYLIST-TYPE:VOD"]
  segs.sort()
  for i, n in enumerate(segs):
    if i and n != segs[i - 1] + 1:
      lines.append("#EXT-X-DISCONTINUITY")  # a missing minute: the next file's timestamps jump
    secs = _last_seg_seconds(os.path.join(root, f"{route}--{n}", "qcamera.ts")) if i == len(segs) - 1 else 60.0
    lines += [f"#EXTINF:{'60.0' if secs == 60.0 else f'{secs:.3f}'},", f"/api/local/{route}--{n}/qcamera.ts"]
  lines.append("#EXT-X-ENDLIST")
  return "\n".join(lines) + "\n"


def ts_duration(fp: str, chunk: int = 188 * 4096) -> float | None:
  """Seconds of video in an MPEG-TS file, from the first and last video PES timestamps (90 kHz)."""
  def pts_list(data: bytes) -> list[int]:
    out, i = [], data.find(b"\x47")
    while 0 <= i and i + 188 <= len(data):
      if data[i] != 0x47:
        i = data.find(b"\x47", i + 1)
        continue
      p = data[i:i + 188]
      if p[1] & 0x40:  # payload unit start
        afc, off = (p[3] >> 4) & 3, 4
        if afc & 2:
          off += 1 + p[4]
        if afc & 1 and off + 14 <= 188 and p[off:off + 3] == b"\x00\x00\x01" and 0xE0 <= p[off + 3] <= 0xEF and p[off + 7] & 0x80:
          b = p[off + 9:off + 14]
          out.append(((b[0] >> 1) & 7) << 30 | b[1] << 22 | (b[2] >> 1) << 15 | b[3] << 7 | b[4] >> 1)
      i += 188
    return out
  try:
    size = os.path.getsize(fp)
    with open(fp, "rb") as f:
      first = pts_list(f.read(chunk))
      f.seek(max(0, size - chunk))
      last = pts_list(f.read(chunk))
  except OSError:
    return None
  if not first or not last:
    return None
  d = (max(last) - min(first)) % (1 << 33) / 90000
  return d + 0.05 if 0 < d < 600 else None  # + one frame (20 fps)


_ts_dur_cache: dict = {}  # path -> ((size, mtime_ns), seconds)


def _last_seg_seconds(fp: str) -> float:
  """A drive's last minute is cut short when the car turns off: its real length (other segments are 60 s)."""
  try:
    st = os.stat(fp)
  except OSError:
    return 60.0
  key = (st.st_size, st.st_mtime_ns)
  hit = _ts_dur_cache.get(fp)
  if hit and hit[0] == key:
    return hit[1]
  d = ts_duration(fp)
  secs = min(60.0, d) if d else 60.0
  if len(_ts_dur_cache) > 200:
    _ts_dur_cache.clear()
  _ts_dur_cache[fp] = (key, secs)
  return secs


def local_segment_path(folder: str, name: str = "qcamera.ts") -> str | None:
  from openpilot.common.hardware.hw import Paths
  from openpilot.system.loggerd import konik_queue
  res = konik_queue.resolve_recording(Paths.log_root(), f"{folder}/{name}", allow_locked=True)
  return res[1] if res else None


def device_info() -> dict:
  """What the Konik site shows under Vehicle info: running branch/commit and the detected car."""
  car = ""
  try:
    bundle = params.get("CarPlatformBundle")
    if isinstance(bundle, dict) and bundle.get("name"):
      car = bundle["name"]
    else:
      from opendbc.car.structs import car as car_capnp
      raw = params.get("CarParamsPersistent")
      if raw:
        with car_capnp.CarParams.from_bytes(raw) as cp:
          car = cp.carFingerprint
  except Exception:
    pass
  return {"branch": params.get("GitBranch") or "", "commit": (params.get("GitCommit") or "")[:7], "car": car if car != "MOCK" else ""}


def cloud_state() -> dict:
  def g(k):
    try:
      return _text(params.get(k))
    except Exception:
      return None
  konik_age, comma_age = _ping_age("KonikLastAthenaPingTime"), _ping_age("LastAthenaPingTime")
  return {
    "konik": {"enabled": params.get_bool("KonikUploadsEnabled"), "dongle_id": g("KonikDongleId"), "connection": g("KonikConnectionStatus"),
              "online": konik_age is not None and konik_age < ONLINE_PING_S, "ping_age": konik_age, "upload_status": g("KonikUploadStatus"),
              "current": g("KonikCurrentUpload") or {}},
    "paired": {"konik": is_paired("konik") if params.get_bool("KonikUploadsEnabled") else None, "comma": is_paired("comma")},
    "login": {"konik": bool((params.get("SettingsWebKonikToken") or "").strip()), "comma": bool((params.get("SettingsWebCommaToken") or "").strip())},
    "comma": {"dongle_id": g("DongleId"), "online": comma_age is not None and comma_age < ONLINE_PING_S, "ping_age": comma_age,
              "prime_type": g("PrimeType"), "onroad_uploads": params.get_bool("OnroadUploads"),
              "upload_status": g("CommaUploadStatus")},
    "offroad": params.get_bool("IsOffroad"),
    "device": device_info(),
    "drives": scan_drives(),
  }


def cloud_action(body: dict) -> tuple[bool, str, dict]:
  action = body.get("action")
  if action == "konik_backups":
    enabled = body.get("enabled")
    if not isinstance(enabled, bool):
      return False, "bad request", {}
    if HISTORY:
      HISTORY.mark(["KonikUploadsEnabled"], "phone")
    params.put_bool("KonikUploadsEnabled", enabled, block=True)  # what the C4's own Konik backups switch writes
    return True, f"Konik backups {'on' if enabled else 'off'}", {}
  if action == "token":
    svc, token = body.get("service"), body.get("token")
    if svc not in ("konik", "comma"):
      return False, "bad request", {}
    key = "SettingsWebKonikToken" if svc == "konik" else "SettingsWebCommaToken"
    if not isinstance(token, str) or len(token) > 4096:
      return False, "That doesn't look like a token", {}
    token = token.strip().removeprefix("JWT ").strip().strip('"')
    if any(c.isspace() for c in token):
      return False, "That doesn't look like a token", {}
    if HISTORY:
      HISTORY.mark([key], "phone")
    if token:
      params.put(key, token, block=True)
    else:
      params.remove(key)
    with _remote_lock:
      for k in [k for k in _remote_cache if len(k) > 1 and k[1] == svc]:
        _remote_cache.pop(k, None)
    return True, "Login saved" if token else "Login removed", {}
  if action == "pair":
    service = body.get("service")
    if service in ("konik", "comma"):
      state = _paired.get(service, (0, None))[1]
      if state is None:  # unknown (offline or just started): check now rather than hand out a link
        try:
          state = bool(_api(service, "v1.1/devices/{dongle}").get("is_paired"))
          _paired[service] = (time.monotonic(), state)
        except Exception:
          return False, "Can't check pairing right now. Try again when the C4 is online.", {}
      if state:
        return False, "Already paired", {}
    try:
      if service == "konik":
        from openpilot.common.api.konik import pairing_url
        url = pairing_url(params)
        if not url:
          return False, "Konik isn't registered yet. Turn on Konik backups and wait a minute.", {}
      elif service == "comma":
        from openpilot.common.api import Api
        url = f"https://connect.comma.ai/?pair={Api(params.get('DongleId') or '').get_token({'pair': True})}"
      else:
        return False, "bad request", {}
    except Exception:
      cloudlog.exception("settings_web.pair")
      return False, "Couldn't make a pairing link", {}
    return True, "Pairing link ready", {"url": url}
  return False, "Unknown action", {}


# ---------- network: SIM data usage, cellular, Wi-Fi, hotspot ----------

USAGE_SAMPLE_S = 10.0
USAGE_SAVE_S = 60.0
USAGE_KEEP_DAYS = 400  # a year+ for the 12-month chart (~20 KB param)
_usage_lock = threading.Lock()


def _boot_id() -> str:
  try:
    with open("/proc/sys/kernel/random/boot_id") as f:
      return f.read().strip()
  except OSError:
    return ""


def _modem_state() -> dict:
  try:
    from openpilot.common.hardware import HARDWARE
    return HARDWARE.get_modem_state() or {}
  except Exception:
    return {}


def _iface_bytes(iface: str) -> tuple[int, int]:
  """(tx, rx) since boot for one interface, or (-1, -1)."""
  try:
    with open(f"/sys/class/net/{iface}/statistics/tx_bytes") as f:
      tx = int(f.read())
    with open(f"/sys/class/net/{iface}/statistics/rx_bytes") as f:
      rx = int(f.read())
    return tx, rx
  except (OSError, ValueError):
    return -1, -1


class UsageMeter:
  """Keeps SIM totals per day across reboots and modem reconnects (the modem only counts since it connected).

  SettingsWebDataUsage = {"boot": boot_id, "last": [tx, rx], "days": {"YYYY-MM-DD": [tx, rx, drive_tx, drive_rx]}}
  SettingsWebWifiUsage has the same layout for wlan0.
  """
  def __init__(self, key: str = "SettingsWebDataUsage", baseline_first: bool = False):
    self.key = key
    d = params.get(key)
    self._baseline_only = baseline_first and not isinstance(d, dict)  # new meter: count from now, not since boot
    self.data = d if isinstance(d, dict) else {}
    self.data.setdefault("days", {})
    self._dirty = False
    self._saved = time.monotonic()

  def sample(self, tx: int, rx: int, driving: bool, day: str, boot: str, count: bool = True) -> None:
    """count=False only moves the baseline (bytes that aren't this meter's, e.g. wlan0 while it is the hotspot)."""
    if tx < 0 or rx < 0:
      return
    with _usage_lock:
      last = self.data.get("last")
      if self.data.get("boot") != boot or not isinstance(last, list) or len(last) != 2:
        dtx, drx = tx, rx  # new boot: the counters started from zero
      else:
        dtx, drx = tx - last[0], rx - last[1]
        if dtx < 0 or drx < 0:  # modem reconnected: counters restarted
          dtx, drx = tx, rx
      if self._baseline_only:
        self._baseline_only, dtx, drx = False, 0, 0
      if self.data.get("boot") != boot or last != [tx, rx]:
        self._dirty = True  # keep the baseline too, so a restart doesn't count uncounted (hotspot) bytes
      self.data["boot"], self.data["last"] = boot, [tx, rx]
      if count and (dtx or drx):
        row = self.data["days"].setdefault(day, [0, 0, 0, 0])
        row[0] += dtx
        row[1] += drx
        if driving:
          row[2] += dtx
          row[3] += drx
        self._dirty = True
      if len(self.data["days"]) > USAGE_KEEP_DAYS:
        for old in sorted(self.data["days"])[:-USAGE_KEEP_DAYS]:
          del self.data["days"][old]

  def save(self, force: bool = False) -> None:
    with _usage_lock:
      if self._dirty and (force or time.monotonic() - self._saved > USAGE_SAVE_S):
        params.put(self.key, self.data)
        self._dirty = False
        self._saved = time.monotonic()

  def days(self) -> dict:
    with _usage_lock:
      return {k: list(v) for k, v in self.data["days"].items()}


USAGE: UsageMeter | None = None
BATTERY: BatteryLog | None = None
WIFI_USAGE: UsageMeter | None = None


def _usage_days(meter: UsageMeter | None, today_only: bool) -> dict:
  days = meter.days() if meter else {}
  if today_only:
    today = local_day()
    return {today: days[today]} if today in days else {}
  return days


TZ_RE = re.compile(r"^[A-Za-z][A-Za-z0-9_+\-]*(/[A-Za-z0-9_+\-]+){0,2}$")


def _zone(name: str) -> ZoneInfo | None:
  if not name or len(name) > 64 or not TZ_RE.match(name):
    return None
  try:
    return ZoneInfo(name)
  except Exception:
    return None


def set_time_zone(name: str) -> None:
  """The app sends the phone's time zone; the C4 clock is UTC, so days would flip at 6 PM in Texas."""
  if _zone(name) and params.get("SettingsWebTimeZone") != name:
    params.put("SettingsWebTimeZone", name, block=True)


def local_day(now: float | None = None) -> str:
  """YYYY-MM-DD in the phone's time zone (C4 local time if the app hasn't sent one)."""
  tz = _zone(params.get("SettingsWebTimeZone") or "")  # None: C4 local time
  return (datetime.now(tz) if now is None else datetime.fromtimestamp(now, tz)).strftime("%Y-%m-%d")


def usage_loop(stop: threading.Event):
  boot = _boot_id()
  while not stop.wait(USAGE_SAMPLE_S):
    try:
      if not system_time_valid():  # clock not synced yet (e.g. 2026-10-15 at boot): wait, the delta lands on the real day
        continue
      ms = _modem_state()
      tx, rx = int(ms.get("tx_bytes", -1)), int(ms.get("rx_bytes", -1))
      driving, day = not params.get_bool("IsOffroad"), local_day()
      USAGE.sample(tx, rx, driving, day, boot)
      USAGE.save()
      # Wi-Fi: wlan0 joined to a network; as the hotspot its bytes are phones' traffic, already in the SIM count
      wtx, wrx = _iface_bytes("wlan0")
      WIFI_USAGE.sample(wtx, wrx, driving, day, boot, count=_wlan_is_station())
      WIFI_USAGE.save()
    except Exception:
      cloudlog.exception("settings_web.usage")
  USAGE.save(force=True)
  WIFI_USAGE.save(force=True)


def _wlan_is_station() -> bool:
  """wlan0 joined to a network (not the hotspot), from what the C4 UI publishes (phone_bridge); networkd itself only when the UI
  hasn't published it."""
  st = params.get("SettingsWebNetStatus")
  if isinstance(st, dict) and "active" in st:
    return not (st.get("active") and st.get("on_station"))  # on_station: the hotspot runs on wlan0, its bytes are phones' traffic
  nw = networkd_state()
  return nw["connected"] and not nw["on_station"]


def _hotspot_clients(ifaces: tuple[str, ...]) -> int:
  try:
    with open("/proc/net/arp") as f:
      rows = f.read().splitlines()[1:]
    return sum(1 for r in rows if len(r.split()) >= 6 and r.split()[5] in ifaces and r.split()[2] == "0x2")
  except OSError:
    return 0


def network_state(today_only: bool = False) -> dict:
  """today_only: just today's usage (the tabs' rows, every 15 s), not the 400-day history only the Network page charts."""
  ms = _modem_state()
  nw = networkd_state()
  hotspot_on_wlan, hotspot = nw["on_station"], nw["hotspot_up"]
  ssid = nw["ssid"] if nw["connected"] and not hotspot_on_wlan else ""
  wtx, wrx = _iface_bytes("wlan0")
  cell = {k: ms.get(k) for k in ("state", "connected", "operator", "network_type", "band", "channel", "registration",
                                 "signal_strength", "signal_quality", "ip_address", "temperatures", "modem_version")}
  return {
    "cell": cell,
    "cell_bytes": [ms.get("tx_bytes", -1), ms.get("rx_bytes", -1)],
    "wifi": {"connected": bool(ssid), "ssid": ssid, "tx": wtx, "rx": wrx},
    "hotspot": {"on": hotspot, "clients": _hotspot_clients(("ap0",) if not hotspot_on_wlan else ("wlan0",)) if hotspot else 0,
                "auto": params.get_bool("SettingsWebHotspotAuto")},
    "bluetooth": bluetooth_state(),
    "usage": _usage_days(USAGE, today_only),
    "wifi_usage": _usage_days(WIFI_USAGE, today_only),
    "tether": params.get("SettingsWebNetStatus"),  # published by the C4 UI's WifiManager (phone_bridge)
    "today": local_day(),
    "offroad": params.get_bool("IsOffroad"),
  }


JOIN_SCRUB_S = 10.0  # the C4 UI takes a request within a second


def _scrub_joins(req_id: int | None = None) -> None:
  """A Wi-Fi password doesn't stay in the request list once the C4 UI has taken it. None: every join (at start)."""
  with _write_lock:
    queue = [r for r in (params.get("SettingsWebNetRequest") or []) if isinstance(r, dict)]
    keep = [r for r in queue if r.get("op") != "join" or (req_id is not None and r.get("id") != req_id)]
    if keep != queue:
      params.put("SettingsWebNetRequest", keep, block=True)


_bt_seq = 0  # the connect phone window this app asked for last


def bluetooth_state() -> dict:
  """The Bluetooth switch, the phones with access and the connect phone window (sunnypilot/system/ble, as on the C4 screen)."""
  on, status, window = params.get_bool("BluetoothAllowed"), connect_phone.read_status(params), connect_phone.read_window(params) or {}
  live = status.get("connected_phones", []) if on and status.get("enabled") else []
  state = {"on": on, "window": None,
           "phones": [{"id": g["spki"], "name": g["name"], "last_seen": g.get("last_seen"), "connected": g["spki"] in live}
                      for g in grants.load(params)]}
  if _bt_seq and window.get("seq") == _bt_seq:  # a window opened on the C4 screen stays there
    prompt = window.get("prompt") or {}
    state["window"] = {"state": window.get("state"), "reason": window.get("reason", ""), "held": bool(window.get("held")),
                       "code": window.get("code", ""),
                       "left": max(0, round(window.get("deadline", 0) - time.monotonic())),
                       "check": prompt.get("check", "") if prompt.get("step") == "allow" else ""}
  return state


def bluetooth_action(op: str, v) -> tuple[bool, str]:
  global _bt_seq
  if op == "bt_remove":
    if not any(g["spki"] == v for g in grants.load(params)):
      return False, "That phone is already removed"
    connect_phone.remove_phone(params, v)
    return True, "Phone removed"
  window = connect_phone.read_window(params) or {}
  if op == "bt_connect":
    if not params.get_bool("BluetoothAllowed"):
      return False, "Turn Bluetooth on first"
    if window.get("state", "closed") != "closed" and window.get("seq") != _bt_seq:
      return False, "The C4 screen is already connecting a phone"
    _bt_seq = connect_phone.write_request(params, "open")
    return True, "Starting Bluetooth…"
  mine = bool(_bt_seq) and window.get("seq") == _bt_seq and window.get("state") != "closed"
  if op == "bt_cancel":
    if mine or (_bt_seq and (params.get(connect_phone.REQUEST_KEY) or {}).get("seq") == _bt_seq):
      connect_phone.write_request(params, "cancel")
    return True, "Cancelled"
  # the answer is for the code that was on the phone app's screen, not for another phone's
  prompt = window.get("prompt") or {}
  if not mine or prompt.get("step") != "allow" or not isinstance(v, str) or v != prompt.get("check"):
    return False, "That phone is no longer waiting"
  connect_phone.write_request(params, "allow" if op == "bt_allow" else "deny")
  return True, "Connecting phone…" if op == "bt_allow" else "Phone not connected"


def network_action(body: dict) -> tuple[bool, str]:
  """Hotspot / metered changes go to the C4 UI's WifiManager (selfdrive/ui/mici/.../phone_bridge.py)."""
  op, v = body.get("op"), body.get("value")
  if op == "auto" and isinstance(v, bool):  # read by phone_bridge's AutoHotspot every 2 s; needs no C4 screen request
    if HISTORY:
      HISTORY.mark(["SettingsWebHotspotAuto"], "phone")
    params.put_bool("SettingsWebHotspotAuto", v, block=True)
    return True, "Hotspot turns on by itself while driving" if v else "Hotspot stays as you set it"
  if op == "bluetooth" and isinstance(v, bool):  # what the C4's own Bluetooth switch writes; the manager starts or stops it
    if HISTORY:
      HISTORY.mark(["BluetoothAllowed"], "phone")
    params.put_bool("BluetoothAllowed", v, block=True)
    return True, f"Bluetooth turned {'on' if v else 'off'}"
  if op in ("bt_connect", "bt_cancel", "bt_allow", "bt_deny", "bt_remove"):
    return bluetooth_action(op, v)
  ok = ((op == "tethering" and isinstance(v, bool)) or (op == "band" and v in ("bg", "a"))
        or (op == "password" and isinstance(v, str) and 8 <= len(v) <= 63 and v.isascii() and v.isprintable())
        or (op == "metered" and v in (0, 1, 2) and not isinstance(v, bool)) or (op == "scan" and v is None))
  if op == "join" and isinstance(v, dict) and set(v) == {"ssid", "password"} and all(isinstance(x, str) for x in v.values()):
    pw = v["password"]
    if pw and not (8 <= len(pw) <= 63 and pw.isascii() and pw.isprintable()):
      return False, "Password must be 8-63 plain letters, numbers or symbols"
    ok = 1 <= len(v["ssid"].encode("utf-8", "replace")) <= 32
  if not ok:
    return False, "Password must be 8-63 plain letters, numbers or symbols" if op == "password" else "bad request"
  if op == "join" and not parked():
    return False, "Park and turn the car off to change Wi-Fi"
  if params.get("SettingsWebNetStatus") is None:
    return False, "The C4 screen isn't ready yet. Try again in a minute."
  if op == "join":
    st = params.get("SettingsWebNetStatus")
    if st.get("on_station"):
      return False, "Turn off the hotspot first: it is using the C4's Wi-Fi"
    if ((st.get("wifi") or {}).get("join") or {}).get("state") == "joining":
      return False, "The C4 is still joining a network"
  with _write_lock:
    queue = [r for r in (params.get("SettingsWebNetRequest") or []) if isinstance(r, dict)][-4:]
    queue.append({"id": time.monotonic_ns(), "op": op, "value": v})
    if op == "tethering" and HISTORY:  # the C4 screen saves the hand switch within a few seconds
      HISTORY.mark(["SettingsWebHotspotOn"], "phone")
    params.put("SettingsWebNetRequest", queue, block=True)
  if op == "join":
    t = threading.Timer(JOIN_SCRUB_S, _scrub_joins, (queue[-1]["id"],))
    t.daemon = True
    t.start()
    return True, f"Joining {v['ssid']}…"
  return True, {"scan": "Looking for networks…",
                "tethering": f"Hotspot turning {'on' if v else 'off'}…", "band": f"Hotspot moving to {'5' if v == 'a' else '2.4'} GHz…",
                "password": "Hotspot password changed. Rejoin with the new password.", "metered": "Wi-Fi usage updated"}[op]


# ---------- vehicle: detected car, manual platform pick (CarPlatformBundle), capabilities ----------

def _car_list() -> dict:
  from openpilot.common.basedir import BASEDIR
  try:
    with open(os.path.join(BASEDIR, "openpilot", "sunnypilot", "selfdrive", "car", "car_list.json")) as f:
      return json.load(f)
  except (OSError, ValueError):
    return {}


def vehicle_state() -> dict:
  detected = ""
  try:
    from opendbc.car.structs import car as car_capnp
    raw = params.get("CarParamsPersistent")
    if raw:
      with car_capnp.CarParams.from_bytes(raw) as cp:
        detected = cp.carFingerprint if cp.carFingerprint != "MOCK" else ""
  except Exception:
    pass
  bundle = params.get("CarPlatformBundle")
  cars = _car_list()
  return {"detected": detected, "selected": bundle.get("name") if isinstance(bundle, dict) else None,
          "selected_platform": bundle.get("platform") if isinstance(bundle, dict) else None,
          "cars": [{"name": n, "make": d.get("make", ""), "model": d.get("model", ""), "platform": d.get("platform", ""),
                    "year": d.get("year", []), "brand": d.get("brand", "")} for n, d in sorted(cars.items())],
          "caps": APP.caps() if APP else {}, "offroad": params.get_bool("IsOffroad"),
          "tires": tire_pressure.view(params.get(tire_pressure.PARAM), params.get(tire_pressure.ROTATION_PARAM)) if detected == "MAZDA_CX5_2022" else None}


VEHICLE_LIVE = VehicleLive()


LAST_DRIVE_TTL_S, LAST_DRIVE_TTL_ONROAD_S = 5.0, 60.0
LAST_DRIVE_MIN_MILES = 0.1
_last_drive_cache: tuple[float, bool, dict | None] = (-1e9, False, None)


def last_drive(on: bool) -> dict | None:
  """The newest finished drive that went somewhere: its report (made a minute or two after parking) and its fuel numbers, which
  may each be missing. on: the car is on, so the drive being recorded is not the last one yet (CurrentRoute can still name the
  one before for a moment)."""
  saved = params.get(trip_fuel.PARAM)
  for d in scan_drives():
    route = d["route"]
    if on and d["recording"]:
      continue
    rep = drive_report.summary(route) or {}
    fuel = trip_fuel.view(saved, route) or rep.get("fuel") or {}
    miles = rep.get("miles", fuel.get("miles"))
    if miles is not None and miles >= LAST_DRIVE_MIN_MILES:
      return {"route": route, "t": d["end"], "miles": miles, **{k: rep.get(k) for k in ("duration_s", "avg_mph", "max_mph")},
              "engaged_pct": drive_report.openpilot_pct(rep),
              **{k: fuel.get(k) for k in ("gallons", "mpg", "end")}}
  return None


def vehicle_live_state() -> dict:
  global _last_drive_cache
  live = VEHICLE_LIVE.read()
  on = live["on"]
  t, was_on, last = _last_drive_cache
  if on != was_on or time.monotonic() - t > (LAST_DRIVE_TTL_ONROAD_S if on else LAST_DRIVE_TTL_S):
    last = last_drive(on)
    _last_drive_cache = (time.monotonic(), on, last)
  tank = trip_fuel.last(params.get(trip_fuel.PARAM))  # also from a start without a drive
  return {**live, "last": last, "tank": tank["end"] if tank else None}


def vehicle_action(body: dict) -> tuple[bool, str]:
  if APP and APP.engaged():
    return False, "Disengage first"
  if body.get("action") == "clear":
    params.remove("CarPlatformBundle")
    return True, "Using the detected car" + ("" if params.get_bool("IsOffroad") else " (applies when the car is off)")
  if body.get("action") == "set":
    name = body.get("name")
    data = _car_list().get(name) if isinstance(name, str) else None
    if not data:
      return False, "Unknown car"
    params.put("CarPlatformBundle", {**data, "name": name}, block=True)  # same as the C4's vehicle picker
    return True, f"Car set to {name}" + ("" if params.get_bool("IsOffroad") else " (applies when the car is off)")
  if body.get("action") == "tire_side":
    rotation = tire_pressure.set_side(params.get(tire_pressure.ROTATION_PARAM), body.get("tire"), body.get("side"))
    if rotation is None:
      return False, "That side is already known"
    params.put(tire_pressure.ROTATION_PARAM, rotation, block=True)
    return True, "Tire sides saved"
  return False, "bad request"


# ---------- driving models (same params the C4's models page writes) ----------

MODEL_STALE_S = 5.0
MODEL_SOURCES = (("qcom", "Small models"), ("chestnut", "Big models"))
MODEL_SYNC_KEYS = ("ModelManager_LastSyncTime", "ModelManager_LastSyncTime_Chestnut")


def _folder(bundle) -> str:
  return next((o.value for o in bundle.overrides if o.key == "folder"), "")


JETSON_PROGRESS_KEY = "AcceleratorProgress"


def jetson_progress() -> dict | None:
  """The Jetson's own work on the big model (download, build, load), as Jetlink reports it to the C4: the C4 never
  downloads a big model itself, so its model manager has nothing to show for one. age: seconds since the last report."""
  try:
    from openpilot.sunnypilot.jetlink_adapter import link_on
    if not link_on():
      return None
    p = params.get(JETSON_PROGRESS_KEY)
    if not isinstance(p, dict) or not p.get("stage"):
      return None
    age = max(0.0, datetime.now().timestamp() - os.path.getmtime(params.get_param_path(JETSON_PROGRESS_KEY)))
  except Exception:
    return None
  frac = p.get("frac")
  return {"stage": str(p["stage"]), "frac": float(frac) if isinstance(frac, (int, float)) and not isinstance(frac, bool) else None,
          "msg": str(p.get("msg") or ""), "code": str(p.get("code") or ""), "age": round(age)}


def models_state() -> dict:
  from openpilot.sunnypilot.models.fetcher import get_cached_bundles
  from openpilot.sunnypilot.models.helpers import get_active_source, get_selected_bundle
  from openpilot.sunnypilot.models.model_name import DEFAULT_MODEL
  default_big, jetson_model, jetson_drives = "", None, False
  try:
    from openpilot.sunnypilot import jetlink_adapter
    from openpilot.selfdrive.modeld.helpers import chestnut_present
    jl = jetlink_adapter.status()
    default_big = jetlink_adapter.default_big_model(chestnut_present(), jl)
    # the big model the Jetson runs: the pick once built, else the last one it built (a pick made in Jetlink)
    jetson_model = jl.active_model if jl is not None and jl.enabled else None
    # it drives the frames now, or parked, a built one drives next; get_active_source knows only comma's chestnut
    jetson_drives = jetson_model is not None and (jl.active if not params.get_bool("IsOffroad") else jl.runnable)
  except Exception:
    pass
  try:
    active = "chestnut" if jetson_drives else get_active_source()
  except Exception:
    active = "qcom"
  favs = [f for f in (params.get("ModelManager_Favs") or "").split(";") if f]
  sources = []
  for src, label in MODEL_SOURCES:
    try:
      bundles = get_cached_bundles(params, src)
    except Exception:
      bundles = []
    sel = get_selected_bundle(params, src)
    sources.append({"source": src, "label": label, "active": src == active, "default": DEFAULT_MODEL if src == "qcom" else default_big,
                    "selected": {"ref": sel.ref, "name": sel.displayName} if sel else None, "jetson": jetson_model if src == "chestnut" else None,
                    "bundles": [{"ref": b.ref, "name": b.displayName, "folder": _folder(b), "index": b.index} for b in bundles]})
  return {"sources": sources, "favorites": favs, "downloading": params.get("ModelManager_DownloadRef"),
          "progress": _model_progress_now(), "offroad": params.get_bool("IsOffroad"), "jetson": jetson_progress()}


def _model_progress_now() -> dict | None:
  """Last download progress; paused when the car is on (the manager stops) or the manager went quiet."""
  if not APP or not APP.model_progress:
    return None
  return {**APP.model_progress, "paused": not params.get_bool("IsOffroad") or time.monotonic() - APP.model_t > MODEL_STALE_S}


def models_action(body: dict) -> tuple[bool, str]:
  from openpilot.sunnypilot.models.fetcher import get_cached_bundles
  from openpilot.sunnypilot.models.helpers import ACTIVE_BUNDLE_KEYS
  action, src, ref = body.get("action"), body.get("source"), body.get("ref")
  if action == "favorite":
    favs = [f for f in (params.get("ModelManager_Favs") or "").split(";") if f]
    if not isinstance(ref, str) or not ref or ";" in ref:
      return False, "bad request"
    favs = [f for f in favs if f != ref] if ref in favs else [*favs, ref]
    params.put("ModelManager_Favs", ";".join(favs), block=True)
    return True, "Favorites updated"
  if not params.get_bool("IsOffroad"):
    return False, "Park and turn the car off to change models (the model manager runs only then)"
  if action == "select":
    if src not in ACTIVE_BUNDLE_KEYS or not any(b.ref == ref for b in get_cached_bundles(params, src)):
      return False, "That model isn't in the list. Refresh the list first."
    params.put("ModelManager_DownloadRef", ref, block=True)
    return True, "Downloading the model…"
  if action == "default":
    if src not in ACTIVE_BUNDLE_KEYS:
      return False, "bad request"
    params.remove(ACTIVE_BUNDLE_KEYS[src])
    return True, "Back to the default model"
  if action == "cancel":
    params.remove("ModelManager_DownloadRef")
    return True, "Download cancelled"
  if action == "refresh":
    for k in MODEL_SYNC_KEYS:
      params.put(k, 0, block=True)  # the manager refetches each manifest on its next tick
    return True, "Refreshing the model list…"
  if action == "clear_cache":
    params.put_bool("ModelManager_ClearCache", True, block=True)
    return True, "Clearing downloaded models…"
  return False, "bad request"


# ---------- software update (same signals and params as the C4's own software page) ----------

UPDATER_PROC = "openpilot.system.updated.updated"
SOFTWARE_KEYS = ("UpdaterState", "UpdaterCurrentDescription", "UpdaterNewDescription", "UpdaterCurrentProven", "UpdaterCheckResult",
                 "UpdaterRollbackDescription", "UpdaterTargetBranch", "UpdaterAvailableBranches", "UpdaterTargetCommit",
                 "UpdaterCommitList", "UpdaterFetchAvailable", "UpdateAvailable", "UpdateFailedCount", "UpdaterLastFetchTime",
                 "LastUpdateTime", "DisableUpdates", "GitCommit", "GitBranch", "Version", "IsOffroad")


def _text(v):
  if isinstance(v, (bytes, bytearray)):
    return v.decode("utf-8", "replace")
  if hasattr(v, "isoformat"):
    return v.isoformat() + ("Z" if getattr(v, "tzinfo", None) is None else "")
  return v


def software_state() -> dict:
  out = {"boot": _boot_id()}
  for k in SOFTWARE_KEYS:
    try:
      out[k] = _text(params.get(k))
    except Exception:
      out[k] = None
  for k in ("UpdaterNewReleaseNotes", "UpdaterCurrentReleaseNotes"):
    try:
      out[k] = _text(params.get(k)) or ""
    except Exception:
      out[k] = ""
  out["UpdaterRunning"] = subprocess.run(["pgrep", "-f", UPDATER_PROC], capture_output=True).returncode == 0
  return out


def _signal_updater(sig: str) -> bool:
  # no shell: a "sh -c" line would contain the pattern and match itself (and SIGUSR1 kills a shell)
  return subprocess.run(["pkill", f"-{sig}", "-f", UPDATER_PROC], capture_output=True).returncode == 0


def software_action(body: dict) -> tuple[bool, str]:
  action = body.get("action")
  offroad = parked()
  if action in ("check", "download") and params.get_bool("DisableUpdates"):
    return False, "Updates are turned off (Disable Updates)"
  if action == "check":
    if not _signal_updater("SIGUSR1"):
      return False, "The updater isn't running"
    return True, "Checking for updates…"
  if not offroad:  # like the C4's own page; a requested download would also ignore a metered (hotspot) connection
    return False, "Park and turn the car off first (the C4 reboots)" if action in ("install", "rollback") else "Park and turn the car off first"
  if action == "download":
    if not _signal_updater("SIGHUP"):
      return False, "The updater isn't running"
    return True, "Downloading…"
  if action == "install":
    if not params.get_bool("UpdateAvailable"):
      return False, "Nothing downloaded to install"
    params.put_bool("DoReboot", True, block=True)
    return True, "Installing. Your C4 restarts now."
  if action == "rollback":
    desc = params.get("UpdaterRollbackDescription") or "none"
    if desc == "none" or " - not possible: " in desc:
      return False, "Roll back isn't possible" + (": " + desc.split(" - not possible: ", 1)[1] if " - not possible: " in desc else "")
    params.put_bool("UpdaterRollback", True, block=True)
    params.put_bool("DoReboot", True, block=True)
    return True, "Rolling back. Your C4 restarts now."
  if action in ("pin", "latest"):
    commits = params.get("UpdaterCommitList") or []
    sha = body.get("sha") if action == "pin" else (commits[0]["sha"] if commits else "")
    if action == "pin" and not any(c.get("sha") == sha for c in commits if isinstance(c, dict)):
      return False, "That version isn't in the list. Check for updates first."
    if action == "latest":
      params.remove("UpdaterTargetCommit")
    else:
      params.put("UpdaterTargetCommit", sha, block=True)
    running = sha and sha == (params.get("GitCommit") or "")
    if not _signal_updater("SIGUSR1" if running else "SIGHUP"):
      return False, "The updater isn't running"
    return True, "Following the latest version" if action == "latest" else f"Downloading {sha[:7]}…"
  if action == "branch":
    branch = body.get("branch")
    branches = [b for b in (params.get("UpdaterAvailableBranches") or "").split(",") if b]
    if not isinstance(branch, str) or branch not in branches:
      return False, "Unknown branch"
    if HISTORY:
      HISTORY.mark(["UpdaterTargetBranch"], "phone")
    params.put("UpdaterTargetBranch", branch, block=True)
    params.remove("UpdaterTargetCommit")
    _signal_updater("SIGUSR1")
    return True, f"Switched to {branch}. Checking…"
  return False, "Unknown action"


_allowed_nets: list = []  # subnets of the C4's Wi-Fi / hotspot interfaces, kept by address_publisher
_nets_t = -1e9  # monotonic time of the last refresh_networks()
NETS_EVERY_S = 30.0  # address_publisher period; a phone on a network not seen yet triggers a refresh at once (client_allowed)
NETS_RECHECK_S = 3.0


def client_allowed(addr: str) -> bool:
  try:
    ip = ipaddress.ip_address(addr)
  except ValueError:
    return False
  if ip.version == 6 and ip.ipv4_mapped:
    ip = ip.ipv4_mapped
  if ip.is_loopback:
    return True
  if not ip.is_private:
    return False
  if any(ip in net for net in _allowed_nets):
    return True
  if time.monotonic() - _nets_t > NETS_RECHECK_S:  # the C4 may have joined a network since the last check
    cur = refresh_networks()
    if cur != params.get("SettingsWebAddress"):
      params.put("SettingsWebAddress", cur)  # the address on the C4 screen, without waiting for address_publisher
    return any(ip in net for net in _allowed_nets)
  return False


def host_allowed(host: str) -> bool:
  """Blocks DNS rebinding: a page on another name can't reach us through the phone's browser."""
  host = (host or "").strip()
  if host.startswith("["):
    host = host[1:host.find("]")] if "]" in host else ""
  else:
    host = host.rsplit(":", 1)[0]
  if host == "localhost" or host.endswith(".local"):
    return True
  try:
    ipaddress.ip_address(host)
    return True
  except ValueError:
    return False


def device_location() -> dict | None:
  """Last GPS position the C4 saved (gps_fuser), read locally: nothing is sent anywhere."""
  try:
    d = params.get("LastGPSPositionFused")
    d = json.loads(d) if isinstance(d, (str, bytes)) else d
    lat, lng = float(d["latitude"]), float(d["longitude"])
    if not (-90 <= lat <= 90 and -180 <= lng <= 180) or (lat == 0 and lng == 0):
      return None
    from datetime import datetime
    age = datetime.now().timestamp() - os.path.getmtime(params.get_param_path("LastGPSPositionFused"))
    return {"lat": round(lat, 5), "lng": round(lng, 5), "age": max(0, round(age))}
  except Exception:
    return None


# ---------- maps (the owner's own Mapbox token, also used by navigation; every request is made by the C4) ----------

PLACE_CACHE_MAX = 2000
_place_cache: dict = {}
_maps_lock = threading.Lock()


def mapbox_token() -> str:
  from openpilot.sunnypilot.navd.mapbox import MAPBOX_TOKEN_PARAM, valid_mapbox_token
  try:
    t = (params.get(MAPBOX_TOKEN_PARAM) or "").strip()
  except Exception:
    return ""
  return t if valid_mapbox_token(t) else ""


def place_name(lat, lng) -> str | None:
  """Neighborhood or town for a point (what connect shows: "Morgandale to St. Francis"), cached about 100 m wide."""
  import requests
  from openpilot.sunnypilot.navd.mapbox import MAPBOX_HOST
  token = mapbox_token()
  try:
    lat, lng = float(lat), float(lng)
  except (TypeError, ValueError):
    return None
  if not token or not (-90 <= lat <= 90 and -180 <= lng <= 180) or (lat == 0 and lng == 0):
    return None
  key = (round(lat, 3), round(lng, 3))
  with _maps_lock:
    if key in _place_cache:
      return _place_cache[key]
  try:
    r = requests.get(f"{MAPBOX_HOST}/geocoding/v5/mapbox.places/{lng},{lat}.json",
                     params={"types": "neighborhood,locality,place", "limit": 1, "access_token": token}, timeout=API_TIMEOUT)
    feats = r.json().get("features") if r.status_code == 200 else None
  except Exception:
    return None
  if feats is None:
    return None  # error: try again next time
  name = (feats[0].get("text") or "")[:60] if feats else ""
  with _maps_lock:
    if len(_place_cache) >= PLACE_CACHE_MAX:
      _place_cache.pop(next(iter(_place_cache)))
    _place_cache[key] = name
  return name


_place_busy = threading.Event()
_place_try = [0.0]  # last background lookup; failures retry at most once a minute


TILE_LIMIT = 1500  # Mapbox tiles the C4 fetches per 10 minutes (the free tier allows 200,000 a month)
_tile_lock = threading.Lock()
_tile_cache: dict = {}  # (theme, z, x, y) -> png, the newest ~200
_tile_times: list = []


def map_tile(theme: str, z: int, x: int, y: int) -> bytes | None:
  """One Mapbox map tile for the drive page's route map, fetched by the C4 (the token never reaches the phone)."""
  import requests
  from openpilot.sunnypilot.navd.mapbox import MAPBOX_HOST
  if theme not in ("dark", "light") or not (0 <= z <= 18 and 0 <= x < 2 ** z and 0 <= y < 2 ** z):
    return None
  key, token = (theme, z, x, y), mapbox_token()
  if not token:
    return None
  with _tile_lock:
    if key in _tile_cache:
      return _tile_cache[key]
    now = time.monotonic()
    _tile_times[:] = [t for t in _tile_times if now - t < 600]
    if len(_tile_times) >= TILE_LIMIT:
      return None
    _tile_times.append(now)
  try:
    r = requests.get(f"{MAPBOX_HOST}/styles/v1/mapbox/{theme}-v11/tiles/512/{z}/{x}/{y}@2x", params={"access_token": token}, timeout=API_TIMEOUT)
  except Exception:
    return None
  if r.status_code != 200 or len(r.content) > 2_000_000 or r.content[:4] not in (b"\x89PNG", b"\xff\xd8\xff\xe0", b"\xff\xd8\xff\xe1", b"RIFF"):
    return None
  with _tile_lock:
    _tile_cache[key] = r.content
    while len(_tile_cache) > 200:
      _tile_cache.pop(next(iter(_tile_cache)))
  return r.content


def place_name_nowait(lat, lng) -> str | None:
  """Cached place name for the home card; a miss is looked up in the background so the state poll never waits on Mapbox."""
  if not mapbox_token():
    return None
  with _maps_lock:
    hit = _place_cache.get((round(lat, 3), round(lng, 3)))
  if hit is None and not _place_busy.is_set() and time.monotonic() - _place_try[0] > 60:
    _place_busy.set()
    _place_try[0] = time.monotonic()
    def run():
      try:
        place_name(lat, lng)
      finally:
        _place_busy.clear()
    threading.Thread(target=run, daemon=True).start()
  return hit or None


def maps_action(body: dict) -> tuple[bool, str]:
  from openpilot.sunnypilot.navd.mapbox import MAPBOX_TOKEN_PARAM, valid_mapbox_token
  token = body.get("token")
  if not isinstance(token, str):
    return False, "bad request"
  token = token.strip()
  if not token:
    params.remove(MAPBOX_TOKEN_PARAM)
    msg = "Mapbox token removed"
  elif not valid_mapbox_token(token):
    return False, "That isn't a Mapbox public token (it starts with pk.)"
  else:
    params.put(MAPBOX_TOKEN_PARAM, token, block=True)
    msg = "Maps turned on"
  with _maps_lock:
    _place_cache.clear()
  return True, msg


CARD_STATE_RE = re.compile(r"^[A-Z]{2}$")


def _card_json(name: str, default):
  from openpilot.sunnypilot.mapd.live_map_data import card_map
  try:
    with open(os.path.join(card_map.DEFAULT_DIR, name)) as f:
      return json.load(f)
  except (OSError, ValueError):
    return default


def cardmaps_state() -> dict:
  """the card map page: server set, auto, chosen states, the downloader's status (card_download.py), installed files"""
  from openpilot.sunnypilot.mapd import card_download as CD
  from openpilot.sunnypilot.mapd.live_map_data import card_map
  server = params.get(CD.SERVER_KEY) or ""
  legacy = os.path.join(card_map.DEFAULT_DIR, CD.LEGACY)
  status = _card_json(CD.STATUS_FILE, {})
  t = status.get("t") if isinstance(status, dict) else None
  return {"server": urlsplit(server).hostname or "" if server else "", "auto": params.get_bool(CD.AUTO_KEY),
          "chosen": [x for x in _card_json_param(CD.STATES_KEY) if isinstance(x, str)], "status": status,
          "status_age": time.time() - t if isinstance(t, (int, float)) else None,  # noqa: TID251 - the downloader writes it at least every 60 s
          "check_pending": params.get_bool(CD.CHECK_NOW_KEY),
          "installed": _card_json(CD.INSTALLED_FILE, {}), "legacy": os.path.getsize(legacy) if os.path.exists(legacy) else 0,
          "offroad": parked(), "near_km": CD.NEAR_KM}


# ---------- EPS firmware (Mazda): the developer page's flasher (sunnypilot/system/eps_flash), from Steering ----------
# The phone only does what the C4's own page does: it writes EpsFlashCommand, shows EpsFlashStatus through eps_flash/view.py
# (the same card text, steps and buttons), and while the page is open its poll holds the C4 offroad (EpsFlashPage, the
# heartbeat hardwared honours while fresh, 3 s). A running session holds the C4 offroad by itself (EpsFlashSession), so a
# phone that sleeps or drops mid-flash changes nothing on the car.
EPS_COMMAND, EPS_STATUS, EPS_PAGE, EPS_LOCK = "EpsFlashCommand", "EpsFlashStatus", "EpsFlashPage", "EpsFlashLock"
EPS_PAGE_GAP_S = 10.0   # a poll after a longer gap is a new opening: the flasher reads the EPS again, as on the C4
EPS_FRESH_S = 3.0       # a page polled within this is open (hardwared's own heartbeat window)
EPS_HOLD_MAX_S = 30 * 60  # as the C4's page (its screen timeout): an open page holds the C4 offroad this long, from the last job
_eps_ids = itertools.count(int(time.monotonic() * 1000))
_eps: dict = {"pages": {}}  # client id -> {"first": opening (or the last busy poll), "last": its last poll, "held": bool}


def _eps_mazda() -> bool:
  try:
    from opendbc.car.structs import car as car_capnp
    raw = params.get("CarParamsPersistent")
    if raw:
      with car_capnp.CarParams.from_bytes(raw) as cp:
        return cp.brand == "mazda"
  except Exception:
    pass
  return False


def _eps_may_hold() -> bool:
  """As the C4's page: offroad, or the car stopped in park (opening the page then takes the C4 offroad)."""
  if params.get_bool("IsOffroad"):
    return True
  lv = APP.live if APP else None
  return bool(lv) and time.monotonic() - lv["t"] < 2.0 and lv["speed"] < 0.1 and lv["gear"] == "park" and not lv["enabled"]


def _eps_open(now: float) -> set:
  """the pages that hold the C4 right now"""
  return {c for c, r in _eps["pages"].items() if r["held"] and now - r["last"] < EPS_FRESH_S}


def _eps_command(cmd: str, parked: bool = False) -> None:
  """parked: the driver confirmed that the car is parked with the engine off (view.ask_parked), for this one operation"""
  params.put(EPS_COMMAND, {"cmd": cmd, "id": next(_eps_ids), **stamp(), **({"parked": True} if parked else {})})


def _eps_steps(st: dict | None) -> list:
  """the last finished step, the current (or failed) one and the next, while an operation runs or after it stopped"""
  from openpilot.sunnypilot.system.eps_flash import view
  st = st or {}
  rows = view.steps_all(st)
  if not rows or not (view.running(st) or (st.get("state") in ("failed", "fatal") and st.get("action") != "identify")):
    return []
  cur = next((k for k, r in enumerate(rows) if r[2] in ("run", "fail")), None)
  if cur is None:
    cur = next((k for k, r in enumerate(rows) if r[2] == "todo"), len(rows) - 1)
  lo = max(0, min(cur - 1, len(rows) - 3))
  return rows[lo:lo + 3]


def _eps_button(view, a: str, enabled: bool, st: dict | None) -> dict:
  """hold: an erase (or a check, which takes the assist away) is confirmed by press and hold, with the C4's own question,
  whose name for it says which firmware it writes"""
  hold = a in view.SLIDER and a != "stop"
  title = view.question(a, st).replace("\n", ", ") if hold else view.TITLES[a]
  return {"action": a, "enabled": enabled, "title": title, "slider": title if hold else None,
          "ask": view.confirm(a, st) if hold or (a == "stop" and (st or {}).get("action") == "backup") else None, "parked": hold and view.ask_parked(st)}


def _eps_status() -> dict | None:
  st = params.get(EPS_STATUS)
  return st if isinstance(st, dict) else None


def _eps_log_short(path: str | None) -> str:
  """/data/eps_flash/<VIN>/logs/<file> as eps_flash/logs/<file>"""
  return "eps_flash/logs/" + path.rsplit("/", 1)[-1] if path else ""


def epsflash_state(page: str | None = None) -> dict:
  """page: the polling page's client id (the app's GET ?page=<id>); it holds the C4 offroad while it polls."""
  from openpilot.sunnypilot.system.eps_flash import view
  mazda = _eps_mazda()
  now = time.monotonic()
  st = _eps_status()
  held = False
  # the car left park (epsflashd reads it off the bus): as the C4's page closes itself, this one stops holding, so a
  # phone left open on the page never keeps the C4 offroad on the road. Never under a job.
  driving = bool((st or {}).get("drive")) and not view.running(st) and not view.stale(st, now, now)
  if page and mazda and _eps_may_hold() and not driving:
    rec = _eps["pages"].get(page)
    if rec is None or now - rec["last"] > EPS_PAGE_GAP_S:   # a new opening
      rec = _eps["pages"][page] = {"first": now, "last": now, "held": False}
      _eps_command("identify")        # the page reads the EPS by itself; there is no read button
    if view.busy(st):
      rec["first"] = now              # a backup can outlast the limit: counted from the end of the job, as on the C4
    # past the limit the page stays known (so polling on does not restart it) but holds nothing; reopening restarts it
    rec["last"], rec["held"] = now, now - rec["first"] < EPS_HOLD_MAX_S
    if rec["held"]:
      params.put(EPS_PAGE, now)
      _eps["wrote"] = now
      held = True
  elif page and page in _eps["pages"]:
    _eps["pages"][page].update(last=now, held=False)   # this poll could not hold: the page's earlier hold no longer counts
  opened = min((r["first"] for r in _eps["pages"].values()), default=now)
  is_stale = view.stale(st, now, opened)
  c = view.card(st, is_stale)   # the C4 page's own card: its countdown and what to do
  p = None if is_stale else view.progress(st)
  return {"mazda": mazda, "held": held, "may_hold": _eps_may_hold() and not driving,
          "title": (c.title[:1].upper() + c.title[1:]).replace("Eps", "EPS").replace("eps", "EPS"),
          "note": ". ".join(view.NOTE_BACKUP).capitalize() if view.note(st) else "",
          "line": p.text if p is not None else str(c.detail), "busy": view.busy(st),
          "firmware": view.firmware(st or {}), "steps": _eps_steps(st), "lock": params.get_bool(EPS_LOCK),
          "buttons": [_eps_button(view, a, en, st) for a, en in view.buttons(st)],
          "log": view.log_lines(st), "log_path": _eps_log_short((st or {}).get("log"))}


def epsflash_action(body: dict) -> tuple[bool, str]:
  from openpilot.sunnypilot.system.eps_flash import view
  a, page = body.get("action"), str(body.get("page") or "")
  now = time.monotonic()
  if a == "leave":                     # this page closed: the C4 goes back at once unless another page still holds it
    _eps["pages"].pop(page, None)
    # only our own heartbeat: one the C4's page wrote since (every 0.5 s) is its hold
    if not _eps_open(now) and not newer_heartbeat(params.get(EPS_PAGE), _eps.get("wrote")):
      params.remove(EPS_PAGE)
    return True, ""
  if not _eps_mazda():
    return False, "EPS firmware is for a Mazda"
  if a not in view.ACTIONS or a == "log":
    return False, "Unknown action"
  st = _eps_status()
  allowed = dict(view.buttons(st))
  if not allowed.get(a):                # the same buttons, enabled by the same gates, as the C4's page shows right now
    return False, "Not available right now"
  # only from an open page that holds the C4 right now, on a live flasher status: never a request left from another time
  # (a stopped job is always allowed to stop)
  if a != "stop" and (page not in _eps_open(now) or not _eps_may_hold() or view.stale(st, now, now)):
    return False, "Open the EPS page with the car parked"
  hold = a in view.SLIDER and a != "stop"
  if hold and body.get("confirm") != a:
    return False, "Confirm by holding the button"
  parked = hold and view.ask_parked(st)
  if parked and body.get("parked") is not True:   # the comma cannot read the engine: the driver has to have been asked
    return False, "Confirm that the car is parked with the engine off"
  _eps_command(a, parked=parked)
  return True, {"stop": "Stopping", "backup": "Backup started"}.get(a, "Started")


# Developer > Radar Race Test on the phone: as the EPS page above, the C4's own page in the app. It writes
# RaceProbeCommand, shows RaceProbeStatus through race_probe/view.py (the same card and buttons), and while the page is
# open its poll is the page heartbeat (RaceProbePage) that holds the C4 offroad and keeps raceprobed's run going: a
# phone that sleeps or leaves the page ends the run, as leaving the C4's page does.
RACE_COMMAND, RACE_STATUS, RACE_PAGE = "RaceProbeCommand", "RaceProbeStatus", "RaceProbePage"
RACE_HOLD_MAX_S = 45 * 60   # as the C4's page (its screen timeout, a run takes up to 40 min): restarted while one runs
_race: dict = {"pages": {}, "wrote": None}  # client id -> {"first", "last", "held"}, as _eps; wrote: our last heartbeat


def _race_offered() -> bool:
  """As the C4's developer row (race_probe_page.offered): a Mazda with openpilot longitudinal."""
  try:
    from opendbc.car.structs import car as car_capnp
    raw = params.get("CarParamsPersistent")
    if raw:
      with car_capnp.CarParams.from_bytes(raw) as cp:
        return cp.brand == "mazda" and bool(cp.openpilotLongitudinalControl)
  except Exception:
    pass
  return False


def _race_open(now: float) -> set:
  return {c for c, r in _race["pages"].items() if r["held"] and now - r["last"] < EPS_FRESH_S}


def _race_status() -> dict | None:
  st = params.get(RACE_STATUS)
  return st if isinstance(st, dict) else None


def _online() -> bool:
  """Internet, as far as the C4 knows: an athena ping from either cloud lately (zoomlinkd sends over the same link)."""
  ages = [a for a in (_ping_age("LastAthenaPingTime"), _ping_age("KonikLastAthenaPingTime")) if a is not None]
  return bool(ages) and min(ages) < ONLINE_PING_S


def raceprobe_state(page: str | None = None) -> dict:
  from openpilot.sunnypilot.system.race_probe import view
  from openpilot.sunnypilot.zoomlink import outbox
  offered = _race_offered()
  now = time.monotonic()
  st = _race_status()
  held = False
  # a page closed without "leave" (the phone slept or died) no longer counts as an opening
  for k in [k for k, r in list(_race["pages"].items()) if now - r["last"] > EPS_PAGE_GAP_S]:
    _race["pages"].pop(k, None)   # a "leave" (POST) may have taken it meanwhile
  # the car left park (raceprobed reads it off the bus): as the C4's page closes itself, this one stops holding, so a
  # phone left open on the page never keeps the C4 offroad on the road. Never under a run, which ends by itself.
  driving = bool((st or {}).get("drive")) and not view.running(st) and not view.stale(st, now, now)
  if page and offered and _eps_may_hold() and not driving:
    rec = _race["pages"].get(page)
    if rec is None or now - rec["last"] > EPS_PAGE_GAP_S:
      rec = _race["pages"][page] = {"first": now, "last": now, "held": False}
    if view.busy(st):
      rec["first"] = now
    rec["last"], rec["held"] = now, now - rec["first"] < RACE_HOLD_MAX_S
    if rec["held"]:
      params.put(RACE_PAGE, now)
      _race["wrote"] = now
      held = True
  elif page and page in _race["pages"]:
    _race["pages"][page].update(last=now, held=False)
  opened = min((r["first"] for r in _race["pages"].values()), default=now)
  is_stale = view.stale(st, now, opened)
  sent = view.submission((st or {}).get("result"), outbox.queued, _online())
  c = view.card(st, is_stale, sent)
  def cap(s: str) -> str:
    return s[:1].upper() + s[1:]
  return {"offered": offered, "held": held, "may_hold": _eps_may_hold() and not driving, "busy": view.busy(st), "running": view.running(st),
          "title": cap(c.title), "sub": cap(c.sub), "detail": c.detail, "bar": c.bar, "tone": c.tone,
          "buttons": [{"action": a, "enabled": en, "title": cap(view.TITLES[a])} for a, en in view.buttons(st, is_stale)]}


def raceprobe_action(body: dict) -> tuple[bool, str]:
  from openpilot.sunnypilot.system.race_probe import view
  a, page = body.get("action"), str(body.get("page") or "")
  now = time.monotonic()
  if a == "leave":                     # the page closed: the run ends unless another page (or the C4's own) still holds
    _race["pages"].pop(page, None)
    # only our own heartbeat: one the C4's page wrote since (every 0.5 s) is its hold, and a run it keeps going
    if not _race_open(now) and not newer_heartbeat(params.get(RACE_PAGE), _race["wrote"]):
      params.remove(RACE_PAGE)
    return True, ""
  if not _race_offered():
    return False, "The radar race test is for a Mazda with openpilot longitudinal"
  if a not in view.ACTIONS:
    return False, "Unknown action"
  opened = min((r["first"] for r in _race["pages"].values()), default=now)
  st = _race_status()
  if not dict(view.buttons(st, view.stale(st, now, opened))).get(a):
    return False, "Not available right now"
  if a == "start" and (page not in _race_open(now) or not _eps_may_hold()):
    return False, "Open the test with the car parked"
  # raceprobed takes a command only with a fresh t on its own clock (time.monotonic, the C4's page does the same)
  params.put(RACE_COMMAND, {"cmd": a, "id": next(_eps_ids), "t": now})
  return True, "Stopping" if a == "stop" else "Test started"


# C4 > zoompilot on the phone: the C4's Cloud page's zoompilot part (support name, send a drive), through the same
# zoomlink view and outbox, so a drive sent from the phone is the one the C4 would send.
def zoompilot_state(route: str | None = None) -> dict:
  from openpilot.sunnypilot.zoomlink import identity, view
  if route:   # the confirm sheet: the size stats every segment, so only for the drive being sent
    r = next((x for x in view.rows() if x.route == route), None)
    return {"route": route, "megabytes": view.megabytes(r) if r else None}
  try:
    name = identity.name()
  except Exception:
    name = ""
  rows = view.rows()
  return {"name": name, "sending": sum(r.state == "sending" for r in rows), "online": _online(),
          "drives": [{"route": r.route, "start": r.start.timestamp(), "minutes": r.minutes, "state": r.state, "pct": r.pct,
                      "issues": r.issues} for r in rows]}


def zoompilot_action(body: dict) -> tuple[bool, str]:
  from openpilot.sunnypilot.zoomlink import outbox, view
  if body.get("action") != "send":
    return False, "Unknown action"
  route = body.get("route")
  r = next((x for x in view.rows() if x.route == route), None) if isinstance(route, str) else None
  if r is None:
    return False, "That drive is no longer on the C4"
  if r.state != "new":
    return False, "That drive is already sent" if r.state == "sent" else "That drive is already sending"
  outbox.send_drive(r.route)
  return True, "Sending to zoompilot"


def _card_json_param(key: str) -> list:
  try:
    v = json.loads(params.get(key) or "[]")
    return v if isinstance(v, list) else []
  except ValueError:
    return []


def _card_skip(add: str | None = None, drop: set | None = None) -> None:
  from openpilot.sunnypilot.mapd import card_download as CD
  skip = {x for x in _card_json_param(CD.SKIP_KEY) if isinstance(x, str)} - (drop or set()) | ({add} if add else set())
  params.put(CD.SKIP_KEY, json.dumps(sorted(skip)))


def cardmaps_action(body: dict) -> tuple[bool, str]:
  from openpilot.sunnypilot.mapd import card_download as CD
  action = body.get("action")
  if action == "server":
    url, user, pw = (str(body.get(k) or "").strip() for k in ("url", "user", "password"))
    if not url.startswith("https://") or not urlsplit(url).hostname or "@" in urlsplit(url).netloc:
      return False, "The server address must start with https:// (the login goes in the fields below)"
    if not user or not pw or ":" in user:
      return False, "Enter the user name and password for the map files"
    params.put(CD.SERVER_KEY, url.rstrip("/") + "/")
    params.put(CD.AUTH_KEY, f"{user}:{pw}")
    params.put_bool(CD.CHECK_NOW_KEY, True)
    return True, "Saved. The C4 checks the server now"
  if action == "auto":
    params.put_bool(CD.AUTO_KEY, bool(body.get("on")))
    params.put_bool(CD.CHECK_NOW_KEY, True)
    return True, "Downloads where you drive " + ("on" if body.get("on") else "off")
  if action == "check":
    params.put_bool(CD.CHECK_NOW_KEY, True)
    return True, "Checking the server"
  sts = body.get("states")
  if action == "add" and isinstance(sts, list) and sts and all(isinstance(x, str) and CARD_STATE_RE.match(x) for x in sts):
    chosen = {x for x in _card_json_param(CD.STATES_KEY) if isinstance(x, str)}
    params.put(CD.STATES_KEY, json.dumps(sorted(chosen | set(sts))))
    _card_skip(drop=set(sts))
    params.put_bool(CD.CHECK_NOW_KEY, True)
    return True, f"Downloading {', '.join(sorted(sts))}"
  st = body.get("state")
  if action in ("add", "remove") and isinstance(st, str) and CARD_STATE_RE.match(st):
    chosen = [x for x in _card_json_param(CD.STATES_KEY) if isinstance(x, str) and x != st]
    if action == "add":
      params.put(CD.STATES_KEY, json.dumps(sorted(chosen + [st])))
      _card_skip(drop={st})
      params.put_bool(CD.CHECK_NOW_KEY, True)
      return True, f"Downloading {st}"
    if st in _card_json(CD.INSTALLED_FILE, {}) and not parked():
      return False, "Park and turn the car off to remove a map"
    params.put(CD.STATES_KEY, json.dumps(chosen))
    _card_skip(add=st)  # removed stays removed: auto never fetches it again until it is added back
    params.put_bool(CD.CHECK_NOW_KEY, True)  # the downloader refreshes what is queued (and stops this state's download)
    import platform
    mem = Params("/dev/shm/params") if platform.system() != "Darwin" else params
    CD.Downloader(params, mem, http=object()).remove(st)
    return True, f"{st} map removed"
  return False, "bad request"


def drive_info(svc: str, fullname: str, timeline: bool = True) -> dict | None:
  """Engaged bar + start/end place names for one cloud drive (coordinates only from the server's own list).
  timeline=False: place names only, without the per-segment events.json downloads."""
  if svc not in ("comma", "konik") or not _route_ok(fullname):
    return None
  with _remote_lock:
    hit = _remote_cache.get(("routes", svc))
  r = next((x for x in (hit[1] if hit else []) if x.get("fullname") == fullname), None)
  if r is None:
    return None
  places = None
  if mapbox_token():
    places = {"start": place_name(r.get("start_lat"), r.get("start_lng")), "end": place_name(r.get("end_lat"), r.get("end_lng"))}
  return {"timeline": remote_timeline(svc, fullname) if timeline else None, "places": places}


# ---------- device power + diagnostics ----------

def device_action(body: dict) -> tuple[bool, str]:
  """Reboot / power off through the same params as the C4's Device screen; parked only."""
  action = body.get("action")
  if action not in ("reboot", "poweroff"):
    return False, "bad request"
  if not parked():
    return False, "Turn the car off first"
  params.put_bool("DoReboot" if action == "reboot" else "DoShutdown", True, block=True)
  cloudlog.warning(f"settings_web.device {action}")
  return True, "Restarting the C4…" if action == "reboot" else "Powering off the C4…"


LOG_MAX_FILES = 60
LOG_MAX_ERRORS = 80
LOG_TTL_S = 10.0
_log_lines: dict = {}  # swaglog file -> ((size, mtime_ns), error lines); only the newest file still changes


_SECRET_RE = None


def _redact(text: str) -> str:
  """Logs are shown to anyone on the Wi-Fi: blank signed-URL parts, tokens and auth headers."""
  global _SECRET_RE
  if _SECRET_RE is None:
    import re
    _SECRET_RE = re.compile(r"(?i)((?:sig|signature|se|sp|sv|st|skoid|sktid|access_token|token|api_key|apikey|key|jwt|password|psk)=)[^&\s'\"]+" +
                            r"|((?:JWT|Bearer|Basic)\s+)[A-Za-z0-9._~+/=-]{8,}" +
                            r"|(eyJ[A-Za-z0-9_-]{8,}\.[A-Za-z0-9_-]{8,}\.)[A-Za-z0-9_-]+")
  return _SECRET_RE.sub(lambda m: (m.group(1) or m.group(2) or m.group(3)) + "•••", text)


def _log_record(line: str) -> dict | None:
  try:
    rec = json.loads(line)
  except Exception:
    return None
  if not isinstance(rec, dict) or (rec.get("levelnum") or 0) < 40:
    return None
  msg = next((v for k, v in rec.items() if k == "msg" or k.startswith("msg$")), "")
  if not isinstance(msg, str):
    msg = json.dumps(msg)[:400]
  exc = rec.get("exc_info") or ""
  return {"t": rec.get("created"), "level": rec.get("level"), "module": rec.get("module") or (rec.get("ctx") or {}).get("daemon") or "",
          "msg": _redact(msg)[:400], "exc": _redact("\n".join(exc.splitlines()[-6:]))[:1500] if isinstance(exc, str) else ""}


def recent_errors() -> list:
  """Newest ERROR/CRITICAL lines from the C4's own logs (swaglog), repeats folded."""
  from openpilot.common.hardware.hw import Paths
  root = Paths.swaglog_root()
  try:
    files = sorted((f for f in os.listdir(root) if f.startswith("swaglog.")), reverse=True)[:LOG_MAX_FILES]
  except OSError:
    return []
  out: list = []
  for name in [k for k in _log_lines if k not in files]:
    _log_lines.pop(name, None)
  for f in files:
    try:
      path = os.path.join(root, f)
      st = os.stat(path)
      sig = (st.st_size, st.st_mtime_ns)
      hit = _log_lines.get(f)
      if hit and hit[0] == sig:
        lines = hit[1]
      else:
        with open(path, errors="replace") as fh:
          lines = [ln for ln in fh if '"levelnum": 4' in ln or '"levelnum": 5' in ln]
        _log_lines[f] = (sig, lines)
    except OSError:
      continue
    for ln in reversed(lines):
      rec = _log_record(ln)
      if not rec:
        continue
      prev = out[-1] if out else None
      if prev and prev["module"] == rec["module"] and prev["msg"] == rec["msg"]:
        prev["count"] += 1
        continue
      rec["count"] = 1
      out.append(rec)
      if len(out) >= LOG_MAX_ERRORS:
        return out
  return out


def logs_state() -> dict:
  procs = APP.procs if APP and APP.procs and time.monotonic() - APP.procs[0] < 10 else None
  plist = procs[1] if procs else []
  return {"procs": plist, "down": [p for p in plist if p["should"] and not p["running"]], "procs_live": procs is not None,
          "errors": _cached(("logs",), LOG_TTL_S, recent_errors), "offroad": params.get_bool("IsOffroad")}


# ---------- settings backup / history / notifications ----------

PRE_RESTORE_FILE = "pre_restore.json"
BACKUP_BODY_MAX = 1024 * 1024


def backup_export() -> dict:
  dev = {"commit": (params.get("GitCommit") or "")[:10], "branch": params.get("GitBranch") or "", "version": params.get("Version") or ""}
  return backup.export_backup(params, params.get("SettingsWebNetStatus"), dev)


def backup_status() -> dict:
  pre = storage.load_json(PRE_RESTORE_FILE, None)
  return {"undo": pre.get("created") if isinstance(pre, dict) else None, "keys": len(backup.backup_keys(params))}


RESTORE_NEVER = {*EXCLUSIVE_MODES, "OffroadModeRequested"}  # test modes / forced offroad: never from a file


def _restore_checker(data: dict, undo: bool = False):
  """Phone-visible settings get the app's value checks (ranges, choices), judged against the settings as they will be
  after the restore (a backup can turn on a setting a choice depends on). Car gates aren't checked: it's the same car."""
  if APP and APP._schema is None:
    APP.metadata()
  values = {x: read_value(x) for x in (APP._keys if APP else [])}
  for k, e in data["params"].items():
    if k in values and isinstance(e, dict) and "value" in e and e.get("type") not in ("BYTES", "TIME"):
      values[k] = e["value"]
  ctx = {"values": values, "caps": APP.caps() if APP else {}}

  def check(k, v) -> bool:
    if k in RESTORE_NEVER:
      return False
    if undo:
      return True  # the C4's own copy of how things were, even values set outside the app's ranges
    if k == "CarPlatformBundle":  # same rule as the Vehicle page: a car from car_list.json
      return isinstance(v, dict) and isinstance(v.get("name"), str) and v["name"] in _car_list()
    entry = APP._index.get(k) if APP else None
    if entry is None or entry["readonly"]:
      return entry is None
    item = entry["item"]
    if item.get("widget") == "toggle":
      return isinstance(v, bool) or v in (0, 1)  # some toggles are int params
    if item.get("options") or ("min" in item and "max" in item):
      return validate_value(item, v, ctx)[0]  # in range / one of the choices
    return True
  return check


def _restore(data: dict, source: str) -> tuple[int, int] | None:
  """None when the car turned on meanwhile (nothing written)."""
  check = _restore_checker(data, undo=source == "undo")
  with _write_lock:  # not around the hotspot requests below: network_action takes this lock itself
    if not parked() or (APP and APP.engaged()):
      return None
    if HISTORY:
      HISTORY.mark(list(data["params"]), source)
    done, skipped = backup.restore_backup(params, data, check, allow_unset=source == "undo")
  hs, cur = data.get("hotspot"), params.get("SettingsWebNetStatus") or {}
  if isinstance(hs, dict):  # the hotspot lives in the C4 UI's WifiManager: ask it like the Network page does
    if isinstance(hs.get("password"), str) and hs["password"] != cur.get("password"):
      network_action({"op": "password", "value": hs["password"]})
    if hs.get("band") in ("bg", "a") and hs["band"] != cur.get("band"):
      network_action({"op": "band", "value": hs["band"]})
  cloudlog.warning(f"settings_web.restore {source} restored={done} skipped={len(skipped)}")
  return done, len(skipped)


SAVED_DIR = "backups"  # copies kept on the C4 (a reflash wipes /data: the phone file is the one that survives)
SAVED_MAX = 10
_SAVED_ID = re.compile(r"\d{8}-\d{6}(-\d{3})?")


def _saved_path(sid) -> str | None:
  return storage.path(SAVED_DIR, sid + ".json") if isinstance(sid, str) and _SAVED_ID.fullmatch(sid) else None


def saved_backups() -> list[dict]:
  """Backups kept on the C4, newest first. No values: the list doesn't carry logins."""
  try:
    names = os.listdir(storage.path(SAVED_DIR))
  except OSError:
    return []
  out = []
  for n in sorted(names, reverse=True):
    sid = n[:-5] if n.endswith(".json") else ""
    if not _SAVED_ID.fullmatch(sid):
      continue
    d = storage.load_json(os.path.join(SAVED_DIR, n), None)
    if backup.check_backup(d):
      continue
    dev = d.get("device") if isinstance(d.get("device"), dict) else {}
    out.append({"id": sid, "created": d.get("created"), "count": len(d["params"]), "commit": str(dev.get("commit") or ""),
                "hotspot": isinstance(d.get("hotspot"), dict)})
  return out


def save_to_device() -> str:
  base = time.strftime("%Y%m%d-%H%M%S", time.gmtime())
  sid, i = base, 1
  while os.path.exists(_saved_path(sid)):
    sid, i = f"{base}-{i:03d}", i + 1  # padded: ids sort by age
  storage.save_json(os.path.join(SAVED_DIR, sid + ".json"), backup_export())
  for old in [b for b in saved_backups() if b["id"] != sid][SAVED_MAX - 1:]:  # never the one just saved (clock not set yet: old-looking id)
    try:
      os.unlink(_saved_path(old["id"]))
    except OSError:
      pass
  return sid


def backup_action(body: dict) -> tuple[bool, str, dict]:
  action = body.get("action")
  if action not in ("restore", "restore_saved", "undo_restore", "save_device", "delete_saved"):
    return False, "bad request", {}
  if action == "save_device":
    sid = save_to_device()
    return True, "Backup saved on the C4", {"id": sid}
  if action == "delete_saved":
    fp = _saved_path(body.get("id"))
    if fp is None or not os.path.exists(fp):
      return False, "That backup isn't on the C4 any more", {}
    os.unlink(fp)
    return True, "Backup deleted", {}
  if not parked() or (APP and APP.engaged()):
    return False, "Park and turn the car off first", {}
  if action == "restore_saved":
    fp = _saved_path(body.get("id"))
    data = storage.load_json(os.path.join(SAVED_DIR, os.path.basename(fp)), None) if fp else None
    if data is None:
      return False, "That backup isn't on the C4 any more", {}
    body, action = {"backup": data}, "restore"
  if action == "restore":
    data = body.get("backup")
    err = backup.check_backup(data)
    if err:
      return False, err, {}
    dev = {"commit": (params.get("GitCommit") or "")[:10]}
    storage.save_json(PRE_RESTORE_FILE, backup.export_backup(params, params.get("SettingsWebNetStatus"), dev, with_unset=True))  # one step back
    res = _restore(data, "restore")
    if res is None:
      return False, "Park and turn the car off first", {}
    done, skipped = res
    note = f" ({skipped} skipped: not on this version)" if skipped else ""
    return True, f"Restored {done} settings{note}. Restart the C4 to apply them all.", {"restored": done, "skipped": skipped}
  pre = storage.load_json(PRE_RESTORE_FILE, None)
  if backup.check_backup(pre):
    return False, "Nothing to undo", {}
  res = _restore(pre, "undo")
  if res is None:
    return False, "Park and turn the car off first", {}
  done = res[0]
  try:
    os.unlink(storage.path(PRE_RESTORE_FILE))
  except OSError:
    pass
  return True, f"Put back {done} settings from before the restore. Restart the C4 to apply them all.", {"restored": done}


def history_keys() -> list[str]:
  if APP and APP._schema is None:  # load the settings list without waiting for the phone (changes after a reboot count too)
    try:
      APP.metadata()
    except Exception:
      cloudlog.exception("settings_web.history_keys")
  keys = [k for k, e in APP._index.items() if not e["readonly"]] if APP and APP._index else []
  return keys + [k for k in HISTORY_EXTRA if k not in keys] if keys else []


def history_action(body: dict) -> tuple[bool, str]:
  e = HISTORY.get(body.get("id")) if HISTORY and body.get("action") == "undo" else None
  if not e:
    return False, "That change isn't in the history any more"
  if e["key"] in HISTORY_EXTRA and e["key"] not in APP._index:
    title, where = HISTORY_EXTRA[e["key"]]
    if where:
      return False, f"Change {title} on {where}"
    HISTORY.mark([e["key"]], "undo")
    params.put(e["key"], e["old"], block=True)
    return True, f"{title}: set back"
  old, entry = e["old"], APP._index.get(e["key"])
  if entry and entry["item"].get("widget") == "toggle" and not isinstance(old, bool) and old in (0, 1):
    old = bool(old)  # toggles stored as INT params (BlinkerPauseLateralControl) are set with on/off
  return APP.set_value(e["key"], old, source="undo")


PUSH_TRACE: list = []  # what the phone's service worker saw (push arrived, notification tapped), newest last


def push_action(body: dict, origin: str) -> tuple[bool, str, dict]:
  action, endpoint = body.get("action"), body.get("endpoint")
  if action == "trace":  # from sw.js: shows whether iOS runs the push / tap handlers at all
    ev, link = str(body.get("ev") or "")[:20], str(body.get("hash") or "")[:100]
    PUSH_TRACE.append({"t": round(time.monotonic()), "ev": ev, "hash": link})
    del PUSH_TRACE[:-30]
    cloudlog.info(f"settings_web.push_trace {ev} {link}")
    return True, "", {}
  if action == "read":  # a notification's page was opened: its link, or its id from the list
    link = body.get("link")
    if not isinstance(link, str | int) or isinstance(link, bool):
      return False, "bad request", {}
    PUSH.notes.read(link)
    return True, "", {}
  if action == "subscribe":
    ok, msg = PUSH.subscribe(body.get("sub"), body.get("events"), origin)
    return ok, msg, {}
  if not isinstance(endpoint, str):
    return False, "bad request", {}
  if action == "get":
    return True, "", {"sub": PUSH.find(endpoint)}
  if action == "events":
    return (True, "Saved", {}) if PUSH.set_events(endpoint, body.get("events")) else (False, "Turn notifications on first", {})
  if action == "unsubscribe":
    PUSH.unsubscribe(endpoint)
    return True, "Notifications off", {}
  if action == "test":
    n = PUSH.send(None, "C4 notifications work", "You'll hear from your C4 here.", url="/#/d/notify", tag="test", endpoint=endpoint)
    return (True, "Test sent", {}) if n else (False, "Couldn't send. Is the C4 online?", {})
  return False, "bad request", {}


NOTIFY_LOOP_S = 30.0


def notify_loop(stop: threading.Event):
  while not stop.wait(NOTIFY_LOOP_S):
    try:
      if not PUSH.has_subs():
        continue
      desc = params.get("UpdaterNewDescription") if params.get_bool("UpdateAvailable") else None
      procs = APP.procs[1] if APP and APP.procs and time.monotonic() - APP.procs[0] < 10 else None
      dev = APP.device_stats if APP and APP.device_stats and time.monotonic() - APP.device_stats["t"] < 10 else None
      NOTIFIER.check(desc, procs, dev)
      NOTIFIER.tires(params.get(tire_pressure.PARAM), params.get(tire_pressure.ROTATION_PARAM))
      NOTIFIER.installed(params.get("GitCommit") or "", params.get("GitBranch") or "")
    except Exception:
      cloudlog.exception("settings_web.notify")


BATTERY_SAMPLE_S = 60.0


def shutdown_voltage() -> float | None:
  """The C4's low-battery shutdown voltage; None when that rule is off (below 11.8 V, as power_monitoring reads it)."""
  try:
    v = float(params.get("CustomShutdownVoltage", return_default=True))
  except (TypeError, ValueError):
    return None
  return v if v >= 11.8 else None


def turns_off_in(hours: float | None, parked: bool) -> tuple[float | None, str | None]:
  """Seconds until the C4 turns itself off while parked, and which rule ("time" or "voltage"), from hardwared's own
  off_ts/started_seen (ParkedSince, monotonic) and power_monitoring's rules: no shutdown in the first 5 min parked
  nor in the first hour after boot until a drive was seen. `hours`: the voltage trend's estimate. The battery budget
  rule is left out: the C4 has no INA231, its power draw reads 0 so the budget never runs out. `parked`: ignition off and
  on car power (hardwared also sets off_ts with the ignition on when startup is blocked; that never shuts down)."""
  p = params.get("ParkedSince")
  if not parked or not isinstance(p, dict) or p.get("off") is None or params.get_bool("DisablePowerDown"):
    return None, None
  now, off = time.monotonic(), float(p["off"])
  floor = max(off + 300, 0 if p.get("started") else 3600)
  rules = []
  mins = params.get("MaxTimeOffroad", return_default=True)
  mins = 1800 if mins is None or int(mins) < 0 else int(mins)  # as power_monitoring: unset or negative = 30 h
  if mins:
    rules.append((max(off + int(mins) * 60, floor), "time"))
  if hours is not None:
    rules.append((max(now + hours * 3600, floor), "voltage"))
  if not rules:
    return None, None
  at, by = min(rules)
  return max(0.0, at - now), by


def battery_loop(stop: threading.Event):
  """Car battery once a minute (while the C4 is in the car: not on USB power) -> BATTERY, and the low-battery warning."""
  while not stop.wait(BATTERY_SAMPLE_S):
    try:
      dev = APP.device_stats if APP and APP.device_stats and time.monotonic() - APP.device_stats["t"] < 10 else None
      if not dev or not dev.get("volts") or dev["volts"] < 7 or not system_time_valid():
        continue
      now = time.time()  # noqa: TID251 - wall clock (the chart's time axis)
      BATTERY.add(now, dev["volts"], bool(dev.get("ignition")), shutdown_voltage())
      BATTERY.save(now)
      if PUSH.has_subs():
        limit = shutdown_voltage()
        NOTIFIER.battery(BATTERY.recent_median(), BATTERY.hours_to(limit) if limit else None, limit, bool(dev.get("ignition")))
      if not dev.get("ignition"):
        fuel_log.sync(params.get(trip_fuel.PARAM), now)
    except Exception:
      cloudlog.exception("settings_web.battery")
  BATTERY.save(0, force=True)


def shutdown_notice_loop(stop: threading.Event):
  """hardwared's ShutdownNotice (a parked power-off: low battery, max time offroad) -> one push, then
  ShutdownNoticeSent = its id, which lets the power-off go ahead (it waits at most 10 s for it)."""
  done = ""
  while not stop.wait(1.0):
    try:
      notice = params.get("ShutdownNotice")
      if not isinstance(notice, dict) or not notice.get("id") or notice["id"] == done:
        continue
      done = notice["id"]
      if PUSH.has_subs():
        reason = notice.get("reason") or "power off"
        PUSH.send("problem", "C4 shutting down", f"Shutting down now: {reason}.", url="/#/d/battery", tag="shutdown", urgent=True)  # even after a failed push
      params.put("ShutdownNoticeSent", done, block=True)
      params.remove("ShutdownNotice")  # a restarted settings_web does not push it again
    except Exception:
      cloudlog.exception("settings_web.shutdown_notice")


def _trip_fuel(route: str) -> dict | None:
  return trip_fuel.view(params.get(trip_fuel.PARAM), route)


def _report_ready(rep: dict):
  if PUSH.has_subs():
    NOTIFIER.report_ready(rep)


_static_gz: dict = {}  # name -> ((size, mtime), gzip bytes): the app page is ~230 KB, ~70 KB compressed (opens faster)


def static_file(name: str, gz: bool) -> bytes | None:
  fp = os.path.join(STATIC_DIR, name)
  ver = ui_version() if name == "index.html" else ""
  try:
    st = os.stat(fp)
    if gz:
      hit = _static_gz.get(name)
      if hit and hit[0] == (st.st_size, st.st_mtime_ns, ver):
        return hit[1]
    with open(fp, "rb") as f:
      body = f.read()
  except OSError:
    return None
  if ver:
    body = body.replace(b"__C4V__", ver.encode())  # index.html loads the app.js of the same version
  if gz:
    body = gzip.compress(body, 6)
    _static_gz[name] = ((st.st_size, st.st_mtime_ns, ver), body)
  return body


class Handler(BaseHTTPRequestHandler):
  server_version = "c4settings"
  protocol_version = "HTTP/1.1"
  timeout = 30  # idle keep-alive sockets (phone left the hotspot) don't hold a thread forever

  def log_message(self, fmt, *args):
    pass

  def _send(self, code: int, body: bytes, ctype: str, headers: dict | None = None):
    self.send_response(code)
    self.send_header("Content-Type", ctype)
    self.send_header("Content-Length", str(len(body)))
    self.send_header("Cache-Control", (headers or {}).get("Cache-Control", "no-store"))
    self.send_header("X-Content-Type-Options", "nosniff")
    self.send_header("Referrer-Policy", "no-referrer")
    self.send_header("X-Frame-Options", "DENY")
    for k, v in (headers or {}).items():
      if k != "Cache-Control":
        self.send_header(k, v)
    self.end_headers()
    if self.command != "HEAD":
      self.wfile.write(body)

  def _send_file(self, fp: str, ctype: str, headers: dict | None = None):
    try:
      size = os.path.getsize(fp)
      recording = any(n.endswith(".lock") for n in os.listdir(os.path.dirname(fp)))
      f = open(fp, "rb")
    except OSError:
      return self._json(HTTPStatus.NOT_FOUND, {"error": "not found"})
    with f:
      self.send_response(HTTPStatus.OK)
      self.send_header("Content-Type", ctype)
      self.send_header("Content-Length", str(size))
      self.send_header("Cache-Control", "no-store" if recording else "private, max-age=3600")
      for k, v in (headers or {}).items():
        self.send_header(k, v)
      self.end_headers()
      if self.command == "HEAD":
        return
      remaining = size  # a segment still recording keeps growing: send exactly what Content-Length said
      try:
        while remaining > 0 and (chunk := f.read(min(256 * 1024, remaining))):
          self.wfile.write(chunk)
          remaining -= len(chunk)
      except (BrokenPipeError, ConnectionResetError):
        self.close_connection = True  # the player seeked away

  def _json(self, code: int, obj, headers: dict | None = None):
    body = json.dumps(obj, separators=(",", ":")).encode()
    if "gzip" in (self.headers.get("Accept-Encoding") or "") and len(body) > 1024:
      body = gzip.compress(body, 5)
      headers = {**(headers or {}), "Content-Encoding": "gzip", "Vary": "Accept-Encoding"}
    self._send(code, body, "application/json", headers)

  def _read_body(self) -> bytes | None:
    """Always consume the body (or drop the connection) so it can't be parsed as the next keep-alive request."""
    try:
      n = int(self.headers.get("Content-Length") or 0)
    except ValueError:
      n = -1
    if n < 0 or n > (BACKUP_BODY_MAX if self.path.split("?", 1)[0] == "/api/backup" else 16384):
      self.close_connection = True
      return None
    return self.rfile.read(n) if n else b""

  @staticmethod
  def _parse_json(raw: bytes | None):
    try:
      return json.loads(raw) if raw else None
    except (ValueError, UnicodeDecodeError):
      return None

  def _guard(self) -> bool:
    if not client_allowed(self.client_address[0]) or not host_allowed(self.headers.get("Host")):
      self.close_connection = True
      self._send(HTTPStatus.FORBIDDEN, b"local network only", "text/plain")
      return False
    return True

  def do_HEAD(self):
    self.do_GET()

  def do_GET(self):
    if not self._guard():
      return
    path = self.path.split("?", 1)[0]
    if path in STATIC_FILES:
      name, ctype = STATIC_FILES[path]
      gz = not ctype.startswith("image/") and "gzip" in (self.headers.get("Accept-Encoding") or "")
      body = static_file(name, gz)
      if body is None:
        return self._send(HTTPStatus.NOT_FOUND, b"missing", "text/plain")
      # the phone keeps the page and its code (sw.js) and checks them against state "ui"
      extra = {"X-C4-UI": ui_version()} if name in ("index.html", "app.js") else {}
      if name == "app.js" and parse_qs(urlsplit(self.path).query).get("v", [""])[0] == ui_version():
        extra["Cache-Control"] = "private, max-age=31536000, immutable"  # this version's code never changes under this address
      return self._send(HTTPStatus.OK, body, ctype, {"Content-Encoding": "gzip", "Vary": "Accept-Encoding", **extra} if gz else
                        {"Vary": "Accept-Encoding", **extra})
    if path == jetlink_web.PREFIX:
      return self._send(HTTPStatus.FOUND, b"", "text/plain", {"Location": jetlink_web.PREFIX + "/"})
    if path.startswith(jetlink_web.PREFIX + "/"):
      return jetlink_web.serve(self, self.command, path)
    if not path.startswith("/api/"):
      return self._send(HTTPStatus.NOT_FOUND, b"not found", "text/plain")
    try:
      if path == "/api/schema":
        return self._json(HTTPStatus.OK, APP.metadata())
      if path == "/api/state":
        return self._json(HTTPStatus.OK, APP.state())
      if path == "/api/software":
        return self._json(HTTPStatus.OK, software_state())
      if path == "/api/cloud":
        return self._json(HTTPStatus.OK, cloud_state())
      if path == "/api/network":
        q = parse_qs(urlsplit(self.path).query)
        set_time_zone(q.get("tz", [""])[0])
        return self._json(HTTPStatus.OK, network_state(today_only=q.get("usage", [""])[0] == "today"))
      if path == "/api/vehicle":
        return self._json(HTTPStatus.OK, vehicle_state())
      if path == "/api/vehicle/fuel":
        return self._json(HTTPStatus.OK, fuel_log.view(params.get(trip_fuel.PARAM)))
      if path == "/api/vehicle/live":
        return self._json(HTTPStatus.OK, vehicle_live_state())
      if path == "/api/models":
        return self._json(HTTPStatus.OK, models_state())
      if path == "/api/cardmaps":
        return self._json(HTTPStatus.OK, cardmaps_state())
      if path == "/api/epsflash":
        # the hold and the EPS read only for the app itself (X-C4), never a link
        pg = parse_qs(urlsplit(self.path).query).get("page", [""])[0] if self.headers.get("X-C4") == "1" else ""
        return self._json(HTTPStatus.OK, epsflash_state(page=pg[:40] or None))
      if path == "/api/raceprobe":
        # the hold only for the app itself (X-C4), never a link: as /api/epsflash
        pg = parse_qs(urlsplit(self.path).query).get("page", [""])[0] if self.headers.get("X-C4") == "1" else ""
        return self._json(HTTPStatus.OK, raceprobe_state(page=pg[:40] or None))
      if path == "/api/zoompilot":
        rt = parse_qs(urlsplit(self.path).query).get("route", [""])[0]
        return self._json(HTTPStatus.OK, zoompilot_state(route=rt[:80] or None))
      if path == "/api/logs":
        return self._json(HTTPStatus.OK, logs_state())
      if path == "/api/jetlink":
        # the 254-host sweep only parked or from the Jetlink page, not every 15 s from the C4 tab while driving
        pk, page = parked(), "page" in parse_qs(urlsplit(self.path).query)
        return self._json(HTTPStatus.OK, {**jetlink_web.JETLINK.status(pk or page), "hold": jetlink_web.HOLD.state(), "parked": pk,
                                               "progress": jetson_progress()})
      if path == "/api/backup":
        if parse_qs(urlsplit(self.path).query).get("status"):
          return self._json(HTTPStatus.OK, backup_status())
        if parse_qs(urlsplit(self.path).query).get("list"):
          return self._json(HTTPStatus.OK, {"backups": saved_backups(), "max": SAVED_MAX})
        if self.headers.get("X-C4") != "1":  # holds the logins: only the app asks for it (a plain link or curl gets nothing)
          return self._json(HTTPStatus.FORBIDDEN, {"error": "bad request"})
        return self._json(HTTPStatus.OK, backup_export())
      if path == "/api/history":
        return self._json(HTTPStatus.OK, {"entries": HISTORY.entries() if HISTORY else [],
                                          "titles": {k: t for k, (t, _) in HISTORY_EXTRA.items()}})
      if path == "/api/battery":
        limit = shutdown_voltage()
        hours = BATTERY.hours_to(limit) if BATTERY and limit else None
        dev = APP.device_stats if APP else None
        off_in, off_by = turns_off_in(hours, bool(dev and (dev.get("volts") or 0) >= 7 and dev.get("ignition") is False))
        return self._json(HTTPStatus.OK, {"limit": limit, "samples": BATTERY.chart() if BATTERY else [], "hours": hours,
                                          "off_in": off_in, "off_by": off_by, "rest": BATTERY.recent_median() if BATTERY else None,
                                          "health": list(BATTERY.health) if BATTERY else []})
      if path == "/api/report":
        route = parse_qs(urlsplit(self.path).query).get("route", [""])[0]
        from openpilot.system.loggerd import konik_queue
        rep = report_view(route) if konik_queue.valid_route(route) else None
        return self._json(HTTPStatus.OK, rep) if rep else self._json(HTTPStatus.NOT_FOUND, {"error": "No report for this drive yet"})
      if path == "/api/drivemap":
        q = parse_qs(urlsplit(self.path).query)
        route = q.get("route", [""])[0]
        from openpilot.system.loggerd import konik_queue
        rep = drive_report.full(route) if konik_queue.valid_route(route) else None
        if not rep or not rep.get("path"):
          return self._json(HTTPStatus.NOT_FOUND, {"error": "The route map is made after the drive, while parked"})
        return self._json(HTTPStatus.OK, {"path": rep["path"], "view": drive_data.map_view(rep["path"]), "tiles": bool(mapbox_token())})
      if path.startswith("/api/tile/"):  # /api/tile/<theme>/<z>/<x>/<y>
        parts = path[len("/api/tile/"):].split("/")
        body = map_tile(parts[0], *map(int, parts[1:])) if len(parts) == 4 and all(x.isdecimal() and len(x) <= 6 for x in parts[1:]) else None
        if not body:
          return self._json(HTTPStatus.NOT_FOUND, {"error": "No map tile"})
        return self._send(HTTPStatus.OK, body, "image/png" if body[:4] == b"\x89PNG" else "image/webp" if body[:4] == b"RIFF" else "image/jpeg",
                          {"Cache-Control": "private, max-age=604800"})
      if path == "/api/segdata":
        q = parse_qs(urlsplit(self.path).query)
        route, seg = q.get("route", [""])[0], q.get("seg", [""])[0]
        from openpilot.common.hardware.hw import Paths
        from openpilot.system.loggerd import konik_queue
        if q.get("only") == ["segs"]:  # which segments have video / data: what the video needs, any time
          info = remote_segdata(q["svc"][0], route, "", lists_only=True) if q.get("svc") else \
                 drive_data.route_files(Paths.log_root(), route, -1) if konik_queue.valid_route(route) else None
          if not info:
            return self._json(HTTPStatus.NOT_FOUND, {"error": "unknown drive"})
          return self._json(HTTPStatus.OK, {"segs": info["segs"], "vsegs": info["vsegs"]})
        if q.get("svc"):  # a drive only in the cloud
          if not parked():
            return self._json(HTTPStatus.CONFLICT, {"error": "Driving data shows when the car is parked"})
          data = remote_segdata(q["svc"][0], route, seg)
          return self._json(HTTPStatus.OK, data) if data else self._json(HTTPStatus.NOT_FOUND, {"error": "No driving data for this segment"})
        if not konik_queue.valid_route(route) or not (seg == "" or (seg.isdecimal() and len(seg) <= 4)):
          return self._json(HTTPStatus.BAD_REQUEST, {"error": "bad request"})
        if not parked():
          return self._json(HTTPStatus.CONFLICT, {"error": "Driving data shows when the car is parked"})
        if seg == "":  # the drive's first segment still on the C4 (the deleter removes the oldest first)
          segs = drive_data.route_files(Paths.log_root(), route, -1)["segs"]
          seg = str(segs[0]) if segs else "0"
        data = drive_data.segment(Paths.log_root(), route, int(seg))
        if not data:
          return self._json(HTTPStatus.NOT_FOUND, {"error": "No driving data on the C4 for this segment"})
        return self._json(HTTPStatus.OK, {**data, **drive_data.route_files(Paths.log_root(), route, int(seg))})
      if path == "/api/push":
        if parse_qs(urlsplit(self.path).query).get("trace"):
          return self._json(HTTPStatus.OK, list(PUSH_TRACE))
        if parse_qs(urlsplit(self.path).query).get("notes"):
          return self._json(HTTPStatus.OK, {"notes": PUSH.notes.all()})
        return self._json(HTTPStatus.OK, {"key": PUSH.public_key()})
      if path == "/api/timeline":
        q = parse_qs(urlsplit(self.path).query)
        info = drive_info(q.get("svc", [""])[0], q.get("route", [""])[0], timeline=q.get("only", [""])[0] != "places")
        return self._json(HTTPStatus.OK, info) if info else self._json(HTTPStatus.NOT_FOUND, {"error": "unknown drive"})
      if path == "/api/drives":
        q = parse_qs(urlsplit(self.path).query)
        svc = q.get("svc", [""])[0]
        if svc not in ("comma", "konik"):
          return self._json(HTTPStatus.BAD_REQUEST, {"error": "bad request"})
        return self._json(HTTPStatus.OK, remote_drives(svc, every=q.get("all") == ["1"]))
      if path.startswith("/api/video/") and path.endswith(".m3u8"):
        parts = path.split("/", 4)
        try:
          body = remote_playlist(parts[3], unquote(parts[4][:-5])) if len(parts) == 5 else None
        except Exception:
          cloudlog.exception("settings_web.video")
          body = None
        if not body:
          return self._json(HTTPStatus.NOT_FOUND, {"error": "No video for this drive"})
        return self._send(HTTPStatus.OK, body.encode(), "application/vnd.apple.mpegurl")
      if path.startswith("/api/local/"):
        rest = unquote(path[len("/api/local/"):])
        if rest.endswith(".m3u8"):
          body = local_playlist(rest[:-5])
          if not body:
            return self._json(HTTPStatus.NOT_FOUND, {"error": "No video on the C4 for this drive"})
          return self._send(HTTPStatus.OK, body.encode(), "application/vnd.apple.mpegurl")
        if rest.endswith("/qcamera.ts"):
          fp = local_segment_path(rest[:-len("/qcamera.ts")])
          if not fp:
            return self._json(HTTPStatus.NOT_FOUND, {"error": "not found"})
          return self._send_file(fp, "video/mp2t")
        folder, _, name = rest.rpartition("/")
        if name in ("qlog.zst", "rlog.zst"):  # log downloads for the drive page; parked only (a full log is 50+ MB of disk reads)
          if not parked():
            return self._json(HTTPStatus.CONFLICT, {"error": "Log downloads work when the car is parked"})
          fp = local_segment_path(folder, name)
          if not fp:
            return self._json(HTTPStatus.NOT_FOUND, {"error": "not found"})
          return self._send_file(fp, "application/octet-stream", {"Content-Disposition": f'attachment; filename="{folder}--{os.path.basename(fp)}"'})
    except Exception:
      cloudlog.exception("settings_web.get")
      return self._json(HTTPStatus.INTERNAL_SERVER_ERROR, {"error": "device error"})
    return self._json(HTTPStatus.NOT_FOUND, {"error": "not found"})

  def do_POST(self):
    if not self._guard():  # closes the connection, so the unread body can't become a next request
      return
    raw = self._read_body()
    if self.path.split("?", 1)[0].startswith(jetlink_web.PREFIX + "/"):  # the Jetson's page: its own X-Jetlink rule instead of X-C4
      return jetlink_web.serve(self, "POST", self.path.split("?", 1)[0], raw)
    # a cross-site form can't set this header without a CORS preflight, which we never answer
    if self.headers.get("X-C4") != "1" or "application/json" not in (self.headers.get("Content-Type") or ""):
      return self._json(HTTPStatus.FORBIDDEN, {"error": "bad request"})
    path = self.path.split("?", 1)[0]
    body = self._parse_json(raw)
    if not isinstance(body, dict):
      return self._json(HTTPStatus.BAD_REQUEST, {"error": "bad request"})
    if path == "/api/set":
      key = body.get("key")
      if not isinstance(key, str):
        return self._json(HTTPStatus.BAD_REQUEST, {"error": "bad request"})
      try:
        ok, msg = APP.set_value(key, body.get("value"))
        state = APP.state()
      except Exception:
        cloudlog.exception("settings_web.set")
        return self._json(HTTPStatus.INTERNAL_SERVER_ERROR, {"ok": False, "error": "device error"})
      return self._json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "error": msg, "state": state})
    if path == "/api/models":
      with _write_lock:
        ok, msg = models_action(body)
      return self._json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "error": "" if ok else msg, "message": msg})
    if path == "/api/cardmaps":
      with _write_lock:
        ok, msg = cardmaps_action(body)
      return self._json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "error": "" if ok else msg, "message": msg})
    if path == "/api/epsflash":
      with _write_lock:
        ok, msg = epsflash_action(body)
      return self._json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "error": "" if ok else msg, "message": msg})
    if path in ("/api/raceprobe", "/api/zoompilot"):
      with _write_lock:
        ok, msg = (raceprobe_action if path == "/api/raceprobe" else zoompilot_action)(body)
      return self._json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "error": "" if ok else msg, "message": msg})
    if path == "/api/maps":
      with _write_lock:
        ok, msg = maps_action(body)
      return self._json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "error": "" if ok else msg, "message": msg})
    if path == "/api/device":
      with _write_lock:
        ok, msg = device_action(body)
      return self._json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "error": "" if ok else msg, "message": msg})
    if path == "/api/vehicle":
      with _write_lock:
        ok, msg = vehicle_action(body)
      return self._json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "error": "" if ok else msg, "message": msg})
    if path == "/api/jetlink":
      act = body.get("action")
      if act not in ("wake", "release"):
        return self._json(HTTPStatus.BAD_REQUEST, {"error": "bad request"})
      ok, msg = jetlink_web.HOLD.wake(parked()) if act == "wake" else jetlink_web.HOLD.release()
      return self._json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "error": "" if ok else msg, "message": msg})
    if path == "/api/network":
      ok, msg = network_action(body)
      return self._json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "error": "" if ok else msg, "message": msg})
    if path == "/api/cloud":
      try:
        with _write_lock:
          ok, msg, extra = cloud_action(body)
        return self._json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "error": "" if ok else msg, "message": msg, **extra})
      except Exception:
        cloudlog.exception("settings_web.cloud")
        return self._json(HTTPStatus.INTERNAL_SERVER_ERROR, {"ok": False, "error": "device error"})
    if path in ("/api/backup", "/api/history", "/api/push"):
      try:
        if path == "/api/backup":
          ok, msg, extra = backup_action(body)  # takes _write_lock itself, only around the param writes
        elif path == "/api/history":
          (ok, msg), extra = history_action(body), {}
        else:
          ok, msg, extra = push_action(body, self.headers.get("Origin") or "")
        return self._json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "error": "" if ok else msg, "message": msg, **extra})
      except Exception:
        cloudlog.exception("settings_web.extras")
        return self._json(HTTPStatus.INTERNAL_SERVER_ERROR, {"ok": False, "error": "device error"})
    if path == "/api/software":
      try:
        with _write_lock:
          ok, msg = software_action(body)
        cloudlog.info(f"settings_web.software {body.get('action')} ok={ok}")
        return self._json(HTTPStatus.OK if ok else HTTPStatus.CONFLICT, {"ok": ok, "error": "" if ok else msg, "message": msg, "software": software_state()})
      except Exception:
        cloudlog.exception("settings_web.software")
        return self._json(HTTPStatus.INTERNAL_SERVER_ERROR, {"ok": False, "error": "device error"})
    return self._json(HTTPStatus.NOT_FOUND, {"error": "not found"})


def local_networks() -> list:
  """IPv4 interfaces of the C4 a phone can be on (Wi-Fi, hotspot, USB), never cellular."""
  nets = []
  try:
    out = subprocess.run(["ip", "-4", "-o", "addr", "show"], capture_output=True, text=True, timeout=3).stdout  # one process, no shell
    for line in out.splitlines():
      parts = line.split()
      if "inet" not in parts or len(parts) < 2:
        continue
      iface = parts[1].split("@")[0]
      ifc = ipaddress.ip_interface(parts[parts.index("inet") + 1])
      if iface == "lo" or iface.startswith(CELLULAR_IFACE_PREFIXES) or not ifc.ip.is_private:
        continue
      nets.append(ifc)
  except Exception:
    cloudlog.exception("settings_web.local_networks")
  return nets


def tailscale_ip() -> str:
  """The C4's Tailscale address. Its tailscaled runs in userspace mode and hands tailnet connections to us over
  loopback, so the tailnet's own access rules decide who can reach the app there."""
  try:
    st = params.get("TailscaleState")
    ip = st.get("ip") if isinstance(st, dict) else ""
    return ip if ip and st.get("status", "").lower() in ("connected", "running") else ""
  except Exception:
    return ""


def refresh_networks() -> str:
  global _allowed_nets, _nets_t
  _nets_t = time.monotonic()
  nets = local_networks()
  _allowed_nets = [n.network for n in nets]
  addrs = sorted(f"{n.ip}:{PORT}" for n in nets)
  ts = tailscale_ip()
  return ", ".join(addrs + ([f"{ts}:{PORT} (Tailscale)"] if ts else []))


def address_publisher(stop: threading.Event):
  last = None
  while True:
    cur = refresh_networks()
    if cur != last:
      params.put("SettingsWebAddress", cur)
      last = cur
    if stop.wait(NETS_EVERY_S):
      return


def main():
  global APP, USAGE, WIFI_USAGE, HISTORY, PUSH, NOTIFIER, BATTERY
  os.nice(10)  # before any thread starts, so all inherit it: never compete with driving processes
  APP = App()
  _scrub_joins()
  stop = threading.Event()
  from openpilot.common.hardware.hw import Paths
  HISTORY = SettingsHistory(history_value, history_keys, HISTORY_HIDDEN, HISTORY_UNSET_OK)
  PUSH = Push()
  try:
    PUSH.notes.read("shutdown", key="tag")  # the C4 is on again
  except OSError:
    cloudlog.exception("settings_web.notes")  # a full disk must not keep the app from starting
  NOTIFIER = Notifier(PUSH)
  threading.Thread(target=HISTORY.loop, args=(stop,), daemon=True, name="history").start()
  threading.Thread(target=notify_loop, args=(stop,), daemon=True, name="notify").start()
  threading.Thread(target=shutdown_notice_loop, args=(stop,), daemon=True, name="shutdown_notice").start()
  BATTERY = BatteryLog()
  threading.Thread(target=battery_loop, args=(stop,), daemon=True, name="battery").start()
  threading.Thread(target=drive_report.loop, args=(stop, scan_drives, parked, Paths.log_root, _report_ready, _trip_fuel), daemon=True, name="report").start()
  threading.Thread(target=address_publisher, args=(stop,), daemon=True, name="address").start()
  threading.Thread(target=APP.watch_controls, args=(stop,), daemon=True, name="controls").start()
  USAGE = UsageMeter()
  WIFI_USAGE = UsageMeter("SettingsWebWifiUsage", baseline_first=True)
  threading.Thread(target=usage_loop, args=(stop,), daemon=True, name="usage").start()
  ThreadingHTTPServer.allow_reuse_address = True
  ThreadingHTTPServer.daemon_threads = True
  srv = ThreadingHTTPServer(("0.0.0.0", PORT), Handler)
  srv.socket.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
  cloudlog.info(f"settings_web listening on {PORT}")
  signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))  # manager stops us with SIGTERM: still save the data usage
  try:
    srv.serve_forever(poll_interval=0.5)
  finally:
    stop.set()
    USAGE.save(force=True)
    WIFI_USAGE.save(force=True)
    BATTERY.save(0, force=True)  # the last minutes before a power-off (battery_loop's own save may not run before exit)
    srv.server_close()


if __name__ == "__main__":
  main()
