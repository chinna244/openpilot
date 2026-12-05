#!/usr/bin/env python3
"""
Keeps /data/sign_vision filled while parked, so a reflash or a new StarPilot model needs no hand copying:
- OpenCV: AGNOS's venv has no cv2. The pinned opencv-python-headless wheel is installed with pip
  --require-hashes into site-packages/ when cv2 is missing.
- Models: the files the reader loads follow StarPilot's MODEL_REF branch on GitLab. A file whose git
  blob id differs from the branch is downloaded by blob id, checked against that id, and loaded with
  cv2. Changed files replace the current ones together, and only if every one gives the outputs the
  reader decodes; the files they replace are kept in models.prev/.
The reader loads its models when it starts onroad; this runs parked only, so a swap is never seen
mid-drive.
"""
import hashlib
import json
import os
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from contextlib import contextmanager
from datetime import UTC, datetime
from pathlib import Path
from urllib.parse import quote

import requests

from opendbc.car.structs import car
from openpilot.common.hardware import PC
from openpilot.common.params import Params
from openpilot.common.swaglog import cloudlog

ROOT = Path(os.environ.get("SIGN_VISION_DIR", "/data/sign_vision"))
SITE = ROOT / "site-packages"
MODELS = ROOT / "models"
PREV = ROOT / "models.prev"
KEEP = ROOT / "models.keep"  # never replaced: the set replayed and checked by hand
STATUS = ROOT / "fetch_status.json"

PROJECT = "StarPilotHQ/starpilot"
MODEL_REF = "testing"  # user choice 2026-12-05: newest StarPilot models, not stable
ASSETS = "openpilot/starpilot/speed_limits/vision/assets"
API = f"https://gitlab.com/api/v4/projects/{quote(PROJECT, safe='')}/repository"

OPENCV = "opencv-python-headless==4.14.0.94"
OPENCV_SHA256 = (  # PyPI digests of the two aarch64 wheels (AGNOS picks manylinux_2_28)
  "97c6e818c6f71c0cfa214e12293b1d0266d679c38f4e086de08357c8ac6ece0d",
  "29714d7716dbfddf9fec20ffb878765e94ccaecd7d3ebd6750877420296e2dc5",
)

# file -> (input size, {output name: shape}) the reader decodes; None = no model check (licence)
FILES: dict[str, tuple[int, dict[str, tuple[int, ...]]] | None] = {
  "speed_limit_us_detector.onnx": (256, {"output0": (1, 5, 1344)}),
  "speed_limit_us_value_classifier.onnx": (128, {"output0": (1, 19)}),
  "traffic_signs_us_detector.onnx": (256, {"output0": (1, 5, 1344), "stop/output0": (1, 5, 4096)}),
  "traffic_sign_identity.onnx": (64, {"stop_face_logit": (1, 1)}),
  "traffic_sign_identity.LICENSE": None,
}

# StarPilot blob ids of the set on the C4 2026-12-05 (stable 2026-11-30), replayed on route 18 against the
# previous set with identical sign and STOP reads. Restoring it by hand: cp models.keep/* models/
KEEP_BLOBS = {
  "speed_limit_us_detector.onnx": "fbfaaaa4056eda915bbaab8d61244de8d062b283",
  "speed_limit_us_value_classifier.onnx": "8ab5b7b722bbe240a6009f8e135abcf734c0d4fe",
  "traffic_signs_us_detector.onnx": "842e1f0a1c8ee554b8af50f2feb62bfc55904363",
  "traffic_sign_identity.onnx": "29324f6f115732acfcaf0cdda88636d4ad5889f9",
  "traffic_sign_identity.LICENSE": "5d731d70054489976f2f7eb9b53b935e5462f990",
}

FIRST_CHECK = 60.0  # s after start
CHECK_EVERY = 6 * 3600.0  # s between checks once a check succeeded
RETRY = 600.0  # s after a failed check
NICE = 10


def should_run(started: bool, params: Params, CP: car.CarParams) -> bool:
  """Parked only, and only while the sign reader is wanted."""
  return not started and not PC and params.get_bool("SpeedLimitVision")


def git_blob_id(data: bytes) -> str:
  return hashlib.sha1(b"blob %d\0" % len(data) + data).hexdigest()


def have_cv2() -> bool:
  return subprocess.run([sys.executable, "-c", "import cv2"], env={**os.environ, "PYTHONPATH": str(SITE)},
                        capture_output=True, timeout=60).returncode == 0


def install_opencv() -> None:
  """pip into a temp dir with the wheel's hash required, then swap site-packages in whole."""
  ROOT.mkdir(parents=True, exist_ok=True)
  with tempfile.TemporaryDirectory(dir=ROOT, prefix=".pip-") as tmp:
    req = Path(tmp) / "req.txt"
    req.write_text(OPENCV + " " + " ".join(f"--hash=sha256:{h}" for h in OPENCV_SHA256) + "\n")
    out = Path(tmp) / "site-packages"
    subprocess.run([sys.executable, "-m", "pip", "install", "-q", "--no-deps", "--require-hashes", "--only-binary=:all:",
                    "--target", str(out), "-r", str(req)], check=True, capture_output=True, timeout=1800)
    old = Path(tmp) / "old"
    with signals_held():  # two renames, never half done: a Stop waits for them
      if SITE.exists():
        SITE.rename(old)
      out.rename(SITE)


def remote_files() -> dict[str, str]:
  """name -> blob id of the reader's files on MODEL_REF."""
  r = requests.get(f"{API}/tree", params={"path": ASSETS, "ref": MODEL_REF, "per_page": 100}, timeout=30)
  r.raise_for_status()
  return {e["name"]: e["id"] for e in r.json() if e.get("type") == "blob" and e["name"] in FILES}


def local_blob_id(name: str) -> str | None:
  path = MODELS / name
  return git_blob_id(path.read_bytes()) if path.is_file() else None


def download(blob_id: str) -> bytes:
  r = requests.get(f"{API}/blobs/{blob_id}/raw", timeout=300)
  r.raise_for_status()
  if git_blob_id(r.content) != blob_id:
    raise ValueError(f"blob {blob_id} content does not match its id")
  return r.content


def check_model(path: Path, size: int, outputs: dict[str, tuple[int, ...]]) -> None:
  """Load with the installed cv2 in a child process and run one zero frame: every output the reader
  decodes must exist with its shape. Raises on any difference."""
  code = """
import json, sys
import cv2, numpy as np
p, s, want = sys.argv[1], int(sys.argv[2]), json.loads(sys.argv[3])
n = cv2.dnn.readNetFromONNX(p)
names = list(n.getUnconnectedOutLayersNames())
missing = [k for k in want if k not in names]
assert not missing, f'missing outputs {missing}'
n.setInput(np.zeros((1, 3, s, s), np.float32))
got = dict(zip(names, n.forward(names)))
bad = {k: list(got[k].shape) for k, v in want.items() if list(got[k].shape) != v}
assert not bad, f'output shapes {bad}'
"""
  env = {**os.environ, "PYTHONPATH": str(SITE), "OMP_NUM_THREADS": "1", "OPENBLAS_NUM_THREADS": "1"}
  res = subprocess.run([sys.executable, "-c", code, str(path), str(size), json.dumps({k: list(v) for k, v in outputs.items()})],
                       env=env, capture_output=True, text=True, timeout=300)
  if res.returncode != 0:
    raise ValueError(f"{path.name} not usable by the reader: {res.stderr.strip().splitlines()[-1:] or res.returncode}")


def install_set(new: dict[str, bytes]) -> None:
  """All or nothing: stage every changed file, check each model, and only if all pass keep the current
  files in models.prev/ and rename the new ones in, with Stop held off so a set is never half swapped."""
  MODELS.mkdir(parents=True, exist_ok=True)
  with tempfile.TemporaryDirectory(dir=ROOT, prefix=".model-") as tmp:
    for name, data in new.items():
      staged = Path(tmp) / name
      staged.write_bytes(data)
      spec = FILES[name]
      if spec is not None:
        check_model(staged, *spec)
    PREV.mkdir(exist_ok=True)
    with signals_held():
      for name in new:
        if (MODELS / name).is_file():
          shutil.copy2(MODELS / name, PREV / name)
      for name in new:
        os.replace(Path(tmp) / name, MODELS / name)


def ensure_keep() -> list[str]:
  """Fill models.keep/ with KEEP_BLOBS (after a reflash, say). Only missing or damaged files are written."""
  KEEP.mkdir(parents=True, exist_ok=True)
  written = []
  for name, blob in KEEP_BLOBS.items():
    path = KEEP / name
    if path.is_file() and git_blob_id(path.read_bytes()) == blob:
      continue
    tmp = KEEP / f".{name}.tmp"
    tmp.write_bytes(download(blob))
    os.replace(tmp, path)
    written.append(name)
  return written


def check() -> dict:
  """One full pass. Changed files are replaced together or not at all."""
  result: dict = {"ref": MODEL_REF, "at": datetime.now(UTC).isoformat(), "files": {}}
  for stale in ROOT.glob(".pip-*") if ROOT.is_dir() else []:
    shutil.rmtree(stale, ignore_errors=True)
  for stale in ROOT.glob(".model-*") if ROOT.is_dir() else []:
    shutil.rmtree(stale, ignore_errors=True)
  if not have_cv2():
    install_opencv()
    result["opencv"] = "installed"
  try:
    result["keep"] = ensure_keep() or "complete"
  except Exception as e:  # the kept set must never block the update
    result["keep"] = f"incomplete: {e}"
    cloudlog.exception("sign_vision_fetch: models.keep")
  remote = remote_files()
  changed = {}
  for name in FILES:
    if name not in remote:
      result["files"][name] = "not on branch, kept"
    elif local_blob_id(name) == remote[name]:
      result["files"][name] = f"current {remote[name][:10]}"
    else:
      changed[name] = remote[name]
  if changed:
    try:
      install_set({name: download(blob) for name, blob in changed.items()})
      for name, blob in changed.items():
        result["files"][name] = f"updated {blob[:10]}"
      cloudlog.event("sign_vision_fetch updated", files={n: b[:10] for n, b in changed.items()}, ref=MODEL_REF)
    except Exception as e:
      for name in changed:
        result["files"][name] = f"kept: {e}"
      cloudlog.exception(f"sign_vision_fetch: set {changed} rejected")
  return result


def write_status(status: dict) -> None:
  ROOT.mkdir(parents=True, exist_ok=True)
  tmp = STATUS.with_suffix(".tmp")
  tmp.write_text(json.dumps(status, indent=1))
  os.replace(tmp, STATUS)


class Stop(BaseException):
  """Raised by the signal handler so a download in progress ends at once at the onroad edge."""


_held = False
_stop_pending = False


def _on_stop(signum, frame):
  global _stop_pending
  if _held:  # mid-swap: finish the renames first (a signal mask would not do, other threads exist)
    _stop_pending = True
    return
  signal.signal(signal.SIGINT, signal.SIG_IGN)
  signal.signal(signal.SIGTERM, signal.SIG_IGN)
  raise Stop


def install_stop_handler() -> None:
  signal.signal(signal.SIGINT, _on_stop)
  signal.signal(signal.SIGTERM, _on_stop)


@contextmanager
def signals_held():
  """A Stop that arrives inside the block is raised when it ends (renames only, milliseconds)."""
  global _held, _stop_pending
  _held = True
  try:
    yield
  finally:
    _held = False
    if _stop_pending:
      _stop_pending = False
      _on_stop(signal.SIGTERM, None)


def main() -> None:
  os.nice(NICE)
  install_stop_handler()

  next_at = time.monotonic() + FIRST_CHECK
  try:
    while True:
      if time.monotonic() >= next_at:
        try:
          status = check()
          next_at = time.monotonic() + CHECK_EVERY
        except Exception as e:
          cloudlog.exception("sign_vision_fetch check failed")
          status = {"ref": MODEL_REF, "at": datetime.now(UTC).isoformat(), "error": str(e)}
          next_at = time.monotonic() + RETRY
        try:
          write_status(status)
        except Exception:
          cloudlog.exception("sign_vision_fetch status write failed")
      time.sleep(5)
  except Stop:
    pass


if __name__ == "__main__":
  main()
