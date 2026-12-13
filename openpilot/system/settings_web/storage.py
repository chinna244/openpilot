"""Files the phone app keeps on the C4: settings history, drive reports, push subscriptions, the pre-restore copy."""
import json
import os
import tempfile

from openpilot.common.hardware import PC
from openpilot.common.hardware.hw import Paths


def data_dir() -> str:
  d = os.getenv("SETTINGS_WEB_DATA") or (os.path.join(Paths.comma_home(), "settings_web") if PC else "/data/settings_web")
  os.makedirs(d, exist_ok=True)
  return d


def path(*parts: str) -> str:
  return os.path.join(data_dir(), *parts)


def load_json(name: str, default):
  try:
    with open(path(name)) as f:
      return json.load(f)
  except (OSError, ValueError):
    return default


def save_json(name: str, obj) -> None:
  """Atomic write. mkstemp makes the file owner-only (0600): some hold logins and push keys."""
  fp = path(name)
  os.makedirs(os.path.dirname(fp), exist_ok=True)
  fd, tmp = tempfile.mkstemp(dir=os.path.dirname(fp), prefix=".tmp_")
  try:
    with os.fdopen(fd, "w") as f:
      json.dump(obj, f, separators=(",", ":"), default=str)
      f.flush()
      os.fsync(f.fileno())  # on disk before the rename: a power cut at key-off can't leave an empty file (writes are rare)
    os.replace(tmp, fp)
  except BaseException:
    try:
      os.unlink(tmp)
    except OSError:
      pass
    raise
