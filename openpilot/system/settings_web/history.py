"""Settings history: every change to a phone-visible setting, from the app, the C4 screen or a restore, with undo.

A thread compares the settings every few seconds. Writes the app makes are marked first, so each change says
where it came from. Undo goes back through App.set_value, so the usual engaged/parked locks apply.
"""
import threading
import time

from openpilot.common.swaglog import cloudlog
from openpilot.system.settings_web import storage

FILE = "history.json"
KEEP = 300
POLL_S = 5.0
MARK_S = 15.0  # a change seen within this long after the app wrote the key is the app's
SKIP_KEYS = {"UpdateRequest"}  # written by the updater itself, not a setting change


class SettingsHistory:
  def __init__(self, read_value, keys_fn, hidden=frozenset(), unset_ok=frozenset()):
    self._read = read_value
    self._keys_fn = keys_fn  # -> list of keys to watch (the app's settings, not status rows)
    self._hidden = hidden  # logins: the change is recorded, never the value
    self._unset_ok = unset_ok  # set <-> unset is a change too (sign-in/out, clearing a text setting)
    self._lock = threading.Lock()
    self._marks: dict[str, tuple[float, str]] = {}
    self._snap: dict | None = None
    data = storage.load_json(FILE, {})
    self._entries: list = data.get("entries", []) if isinstance(data, dict) else []
    self._next = max([e.get("id", 0) for e in self._entries] + [0]) + 1

  def mark(self, keys, source: str) -> None:
    now = time.monotonic()
    with self._lock:
      self._marks = {k: m for k, m in self._marks.items() if now - m[0] < MARK_S}
      for k in keys:
        self._marks[k] = (now, source)

  def entries(self) -> list:
    with self._lock:
      return list(reversed(self._entries))

  def get(self, entry_id):
    with self._lock:
      return next((e for e in self._entries if e.get("id") == entry_id), None)

  def check(self) -> int:
    """One comparison pass; returns how many changes were recorded."""
    keys = self._keys_fn()
    if not keys:
      return 0
    snap = {k: self._read(k) for k in keys}
    with self._lock:
      if self._snap is None:
        self._snap = snap
        return 0
      now, wall = time.monotonic(), time.time()  # noqa: TID251 - wall clock (timestamps the phone shows / JWT expiry)
      added = 0
      for k, v in snap.items():
        if k not in self._snap:
          continue
        old = self._snap[k]
        if old == v or ((old is None or v is None) and k not in self._unset_ok) or k in SKIP_KEYS:  # unset <-> default isn't a change anyone made
          continue
        mt, src = self._marks.get(k, (-1e9, ""))
        source = src if now - mt < MARK_S else "c4"
        new = v
        if k in self._hidden:
          old, new = ("set" if old else "not set"), ("changed" if old and v else "set" if v else "not set")
        self._entries.append({"id": self._next, "t": wall, "key": k, "old": old, "new": new, "source": source})
        self._next += 1
        added += 1
      self._snap = snap
      if added:
        self._entries = self._entries[-KEEP:]
        entries = list(self._entries)
    if added:
      storage.save_json(FILE, {"entries": entries})
    return added

  def loop(self, stop: threading.Event) -> None:
    while not stop.wait(POLL_S):
      try:
        self.check()
      except Exception:
        cloudlog.exception("settings_web.history")
