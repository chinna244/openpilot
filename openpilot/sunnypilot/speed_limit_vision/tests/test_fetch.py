import importlib

import pytest
import requests

from openpilot.sunnypilot.speed_limit_vision import fetch as fetch_mod


class FakeResp:
  def __init__(self, json_data=None, content=b""):
    self._json, self.content = json_data, content

  def raise_for_status(self):
    pass

  def json(self):
    return self._json


class FakeParams:
  def __init__(self, on):
    self.on = on

  def get_bool(self, key):
    assert key == "SpeedLimitVision"
    return self.on


@pytest.fixture
def f(tmp_path, monkeypatch):
  monkeypatch.setenv("SIGN_VISION_DIR", str(tmp_path))
  mod = importlib.reload(fetch_mod)
  monkeypatch.setattr(mod, "have_cv2", lambda: True)
  monkeypatch.setattr(mod, "check_model", lambda path, size, outputs: None)
  monkeypatch.setattr(mod, "KEEP_BLOBS", {})  # keep tests set their own
  (tmp_path / "models").mkdir()
  yield mod
  monkeypatch.delenv("SIGN_VISION_DIR")
  importlib.reload(fetch_mod)


def serve(monkeypatch, f, files, served=None):
  """files: name -> bytes on the branch; served: blob id -> bytes actually returned (default: the real bytes)."""
  tree = [{"name": n, "id": f.git_blob_id(d), "type": "blob"} for n, d in files.items()]
  by_id = {f.git_blob_id(d): d for d in files.values()}
  if served:
    by_id.update(served)
  calls = []

  def get(url, params=None, timeout=None):
    calls.append(url)
    if url.endswith("/tree"):
      assert params["ref"] == f.MODEL_REF
      return FakeResp(json_data=tree)
    return FakeResp(content=by_id[url.split("/blobs/")[1].split("/")[0]])
  monkeypatch.setattr(f.requests, "get", get)
  return calls


def test_git_blob_id_matches_git():
  assert fetch_mod.git_blob_id(b"hello\n") == "ce013625030ba8dba906f756967f9e9ca394464a"


def test_downloads_missing_and_changed_keeps_prev(f, monkeypatch):
  (f.MODELS / "speed_limit_us_detector.onnx").write_bytes(b"old det")
  (f.MODELS / "traffic_sign_identity.onnx").write_bytes(b"same id")
  serve(monkeypatch, f, {"speed_limit_us_detector.onnx": b"new det", "traffic_sign_identity.onnx": b"same id",
                         "traffic_signs_us_detector.onnx": b"joint"})
  res = f.check()["files"]
  assert res["speed_limit_us_detector.onnx"].startswith("updated")
  assert res["traffic_signs_us_detector.onnx"].startswith("updated")
  assert res["traffic_sign_identity.onnx"].startswith("current")
  assert res["speed_limit_us_value_classifier.onnx"] == "not on branch, kept"
  assert (f.MODELS / "speed_limit_us_detector.onnx").read_bytes() == b"new det"
  assert (f.PREV / "speed_limit_us_detector.onnx").read_bytes() == b"old det"
  assert not (f.PREV / "traffic_signs_us_detector.onnx").exists()  # nothing to keep


def test_up_to_date_downloads_nothing(f, monkeypatch):
  (f.MODELS / "speed_limit_us_detector.onnx").write_bytes(b"det")
  calls = serve(monkeypatch, f, {"speed_limit_us_detector.onnx": b"det"})
  f.check()
  assert [c for c in calls if "/blobs/" in c] == []


def test_content_not_matching_blob_id_is_rejected(f, monkeypatch):
  (f.MODELS / "speed_limit_us_detector.onnx").write_bytes(b"old det")
  serve(monkeypatch, f, {"speed_limit_us_detector.onnx": b"new det"},
        served={f.git_blob_id(b"new det"): b"tampered"})
  res = f.check()["files"]
  assert res["speed_limit_us_detector.onnx"].startswith("kept")
  assert (f.MODELS / "speed_limit_us_detector.onnx").read_bytes() == b"old det"


def test_model_failing_reader_check_is_rejected(f, monkeypatch):
  (f.MODELS / "traffic_signs_us_detector.onnx").write_bytes(b"old joint")
  serve(monkeypatch, f, {"traffic_signs_us_detector.onnx": b"new joint", "speed_limit_us_detector.onnx": b"det"})

  def bad(path, size, outputs):
    if "stop/output0" in outputs:
      raise ValueError("output shapes changed")
  monkeypatch.setattr(f, "check_model", bad)
  res = f.check()["files"]
  assert res["traffic_signs_us_detector.onnx"].startswith("kept: output shapes changed")
  assert res["speed_limit_us_detector.onnx"].startswith("kept")  # all or nothing: no mixed model versions
  assert (f.MODELS / "traffic_signs_us_detector.onnx").read_bytes() == b"old joint"
  assert not (f.MODELS / "speed_limit_us_detector.onnx").exists()
  assert not (f.PREV / "traffic_signs_us_detector.onnx").exists()
  assert not list(f.ROOT.glob(".model-*"))


def test_download_failure_mid_set_changes_nothing(f, monkeypatch):
  (f.MODELS / "speed_limit_us_detector.onnx").write_bytes(b"old det")
  (f.MODELS / "traffic_signs_us_detector.onnx").write_bytes(b"old joint")
  serve(monkeypatch, f, {"speed_limit_us_detector.onnx": b"new det", "traffic_signs_us_detector.onnx": b"new joint"},
        served={f.git_blob_id(b"new joint"): b"truncated"})
  f.check()
  assert (f.MODELS / "speed_limit_us_detector.onnx").read_bytes() == b"old det"
  assert (f.MODELS / "traffic_signs_us_detector.onnx").read_bytes() == b"old joint"


def test_stop_signal_waits_for_swap(f, monkeypatch):
  import os
  import signal
  old = (signal.getsignal(signal.SIGINT), signal.getsignal(signal.SIGTERM))
  got = []
  try:
    f.install_stop_handler()
    real_replace = os.replace

    def replace(src, dst):
      if not got:
        os.kill(os.getpid(), signal.SIGTERM)  # manager's stop arrives mid-swap
      got.append(os.path.basename(dst))
      real_replace(src, dst)
    monkeypatch.setattr(f.os, "replace", replace)
    serve(monkeypatch, f, {"speed_limit_us_detector.onnx": b"det", "traffic_signs_us_detector.onnx": b"joint"})
    with pytest.raises(f.Stop):
      f.check()
  finally:
    signal.signal(signal.SIGINT, old[0])
    signal.signal(signal.SIGTERM, old[1])
  assert len(got) == 2  # both renames done before Stop
  assert (f.MODELS / "speed_limit_us_detector.onnx").read_bytes() == b"det"
  assert (f.MODELS / "traffic_signs_us_detector.onnx").read_bytes() == b"joint"


def test_stop_outside_swap_raises_at_once(f):
  with pytest.raises(f.Stop):
    f._on_stop(2, None)
  import signal
  signal.signal(signal.SIGINT, signal.default_int_handler)
  signal.signal(signal.SIGTERM, signal.SIG_DFL)


def test_opencv_swap_keeps_old_until_new_is_in(f, monkeypatch):
  f.SITE.mkdir()
  (f.SITE / "old_cv2").write_text("x")

  def pip(cmd, **kw):
    out = __import__("pathlib").Path(cmd[cmd.index("--target") + 1])
    out.mkdir()
    (out / "cv2").write_text("new")
    return None
  monkeypatch.setattr(f.subprocess, "run", pip)
  f.install_opencv()
  assert (f.SITE / "cv2").read_text() == "new" and not (f.SITE / "old_cv2").exists()
  assert not list(f.ROOT.glob(".pip-*"))


def test_licence_skips_model_check(f, monkeypatch):
  serve(monkeypatch, f, {"traffic_sign_identity.LICENSE": b"MIT"})

  def never(*a):
    raise AssertionError("licence is not a model")
  monkeypatch.setattr(f, "check_model", never)
  assert f.check()["files"]["traffic_sign_identity.LICENSE"].startswith("updated")


def test_network_error_changes_nothing(f, monkeypatch):
  (f.MODELS / "speed_limit_us_detector.onnx").write_bytes(b"det")

  def down(*a, **k):
    raise requests.ConnectionError("offline")
  monkeypatch.setattr(f.requests, "get", down)
  with pytest.raises(requests.ConnectionError):
    f.check()
  assert (f.MODELS / "speed_limit_us_detector.onnx").read_bytes() == b"det"


def test_opencv_installed_only_when_missing(f, monkeypatch):
  serve(monkeypatch, f, {})
  installs = []
  monkeypatch.setattr(f, "install_opencv", lambda: installs.append(1))
  f.check()
  assert installs == []
  monkeypatch.setattr(f, "have_cv2", lambda: False)
  assert f.check()["opencv"] == "installed" and installs == [1]


def test_should_run_parked_with_reader_on_only(monkeypatch):
  monkeypatch.setattr(fetch_mod, "PC", False)
  assert fetch_mod.should_run(False, FakeParams(True), None)
  assert not fetch_mod.should_run(True, FakeParams(True), None)
  assert not fetch_mod.should_run(False, FakeParams(False), None)


def test_reader_files_match_reader_paths():
  try:
    from openpilot.sunnypilot.speed_limit_vision import speed_limit_vision as slv
  except ModuleNotFoundError:
    pytest.skip("reader needs cv2 (SIGN_VISION_DIR)")
  for path in (slv.US_DETECTOR_MODEL_PATH, slv.US_CLASSIFIER_MODEL_PATH, slv.STOP_DETECTOR_MODEL_PATH, slv.STOP_IDENTITY_MODEL_PATH):
    assert path.name in fetch_mod.FILES


def test_keep_set_filled_once_and_never_replaced(f, monkeypatch):
  keep = {"speed_limit_us_detector.onnx": b"kept det"}
  monkeypatch.setattr(f, "KEEP_BLOBS", {n: f.git_blob_id(d) for n, d in keep.items()})
  calls = serve(monkeypatch, f, {"speed_limit_us_detector.onnx": b"newer det"},
                served={f.git_blob_id(b"kept det"): b"kept det"})
  res = f.check()
  assert res["keep"] == ["speed_limit_us_detector.onnx"]
  assert (f.KEEP / "speed_limit_us_detector.onnx").read_bytes() == b"kept det"
  assert (f.MODELS / "speed_limit_us_detector.onnx").read_bytes() == b"newer det"
  calls.clear()
  assert f.check()["keep"] == "complete"
  assert not [c for c in calls if "/blobs/" in c]  # nothing downloaded again
  (f.KEEP / "speed_limit_us_detector.onnx").write_bytes(b"damaged")
  f.check()
  assert (f.KEEP / "speed_limit_us_detector.onnx").read_bytes() == b"kept det"


def test_keep_failure_does_not_block_update(f, monkeypatch):
  monkeypatch.setattr(f, "KEEP_BLOBS", {"speed_limit_us_detector.onnx": "0" * 40})
  serve(monkeypatch, f, {"speed_limit_us_detector.onnx": b"det"}, served={"0" * 40: b"wrong"})
  res = f.check()
  assert res["keep"].startswith("incomplete")
  assert res["files"]["speed_limit_us_detector.onnx"].startswith("updated")
  assert not (f.KEEP / "speed_limit_us_detector.onnx").exists()


def test_keep_blobs_cover_reader_files():
  real = importlib.reload(fetch_mod)
  assert set(real.KEEP_BLOBS) == set(real.FILES)
