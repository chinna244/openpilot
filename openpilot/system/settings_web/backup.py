"""Settings backup and restore: a JSON file the owner keeps on the phone (sunnylink's cloud backup is off).

What goes in: every param flagged BACKUP (the list sunnylink backs up), the fork's own settings that lack the flag,
the logins (owner's choice 2026-12-06) and the hotspot password + band. Never device identity, learned car
values, caches or update state. Restore writes only keys on that same list, with the type the C4 expects.
"""
import base64
import datetime

BACKUP_FLAG = 0x100  # ParamKeyFlag BACKUP (common/params.h)
FORMAT = "c4-settings-backup"
VERSION = 1

# fork settings and logins without the BACKUP flag
EXTRA_KEYS = (
  "KonikUploadsEnabled", "KonikUploadControl", "NavigationEnabled", "ShowDebugInfo", "SunnylinkEnabled", "SettingsWebHotspotOn", "SettingsWebHotspotAuto",
  "JetlinkChargePhone", "OsmLocal", "OsmLocationName", "OsmLocationTitle", "OsmLocationUrl", "OsmStateName", "OsmStateTitle",
  # logins
  "SettingsWebKonikToken", "SettingsWebCommaToken", "MapboxToken", "AssistNowToken", "JetlinkWebPassword",
)
# BACKUP-flagged but big caches the C4 rebuilds itself
EXCLUDE_KEYS = {"ModelManager_ModelsCache", "ModelManager_ModelsCache_Chestnut", "LiveDelay"}  # LiveDelay: learned by lagd


def _name(k) -> str:
  return k.decode() if isinstance(k, (bytes, bytearray)) else k


def backup_keys(params) -> list[str]:
  known = {_name(k) for k in params.all_keys()}
  keys = {_name(k) for k in params.all_keys(BACKUP_FLAG)} | {k for k in EXTRA_KEYS if k in known}
  return sorted(keys - EXCLUDE_KEYS)


def _encode(ptype: str, v):
  if ptype == "BYTES":
    return base64.b64encode(v).decode()
  if ptype == "TIME":
    return v.isoformat()
  return v


def _decode(ptype: str, v):
  """Stored value -> what Params.put takes for this type; raises ValueError when it doesn't fit."""
  if ptype == "BOOL":
    if not isinstance(v, bool):
      raise ValueError
    return v
  if ptype == "INT":
    if isinstance(v, bool) or not isinstance(v, int):
      raise ValueError
    return v
  if ptype == "FLOAT":
    if isinstance(v, bool) or not isinstance(v, (int, float)):
      raise ValueError
    return float(v)
  if ptype == "STRING":
    if not isinstance(v, str):
      raise ValueError
    return v
  if ptype == "JSON":
    return v
  if ptype == "BYTES":
    return base64.b64decode(v, validate=True)
  if ptype == "TIME":
    return datetime.datetime.fromisoformat(v)
  raise ValueError


def export_backup(params, hotspot: dict | None, device: dict, with_unset: bool = False) -> dict:
  """with_unset: also record keys that aren't set (the undo copy), so undoing a restore removes them again."""
  out = {}
  for k in backup_keys(params):
    try:
      v = params.get(k)
    except Exception:
      continue
    if v is None:
      if with_unset:
        out[k] = {"unset": True}
      continue  # unset: restoring leaves the C4's default
    ptype = params.get_type(k).name
    out[k] = {"type": ptype, "value": _encode(ptype, v)}
  data = {"format": FORMAT, "version": VERSION, "created": datetime.datetime.now(datetime.UTC).isoformat(timespec="seconds"),
          "device": device, "params": out}
  if hotspot and isinstance(hotspot.get("password"), str):
    data["hotspot"] = {"password": hotspot["password"], "band": hotspot.get("band")}
  return data


def check_backup(data) -> str | None:
  if not isinstance(data, dict) or data.get("format") != FORMAT or not isinstance(data.get("params"), dict):
    return "This isn't a C4 settings backup"
  if not isinstance(data.get("version"), int) or data["version"] > VERSION:
    return "This backup is from a newer app version"
  return None


def restore_backup(params, data, check=lambda k, v: True, allow_unset: bool = False) -> tuple[int, list[str]]:
  """Writes the allowed keys whose stored type matches and that check(key, value) accepts.
  allow_unset: only for the C4's own undo copy, whose {"unset": true} entries remove keys again.
  Returns (restored count, skipped keys)."""
  allowed = set(backup_keys(params))
  done, skipped = 0, []
  for k, entry in data["params"].items():
    if k not in allowed or not isinstance(entry, dict):
      skipped.append(k)
      continue
    if entry.get("unset") is True:
      if not allow_unset:
        skipped.append(k)
        continue
      params.remove(k)
      done += 1
      continue
    ptype = params.get_type(k).name
    if entry.get("type") != ptype:
      skipped.append(k)
      continue
    try:
      v = _decode(ptype, entry.get("value"))
    except (ValueError, TypeError):
      skipped.append(k)
      continue
    if not check(k, v):
      skipped.append(k)
      continue
    params.put(k, v, block=True)
    done += 1
  return done, skipped
