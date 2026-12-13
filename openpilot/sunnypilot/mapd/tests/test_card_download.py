"""Card map downloads (card_download.py) against a fake server and params."""
import hashlib
import itertools
import json
import os
import re
from collections import namedtuple

import pytest

from openpilot.sunnypilot.mapd import card_download as D
from openpilot.sunnypilot.mapd.live_map_data import card_map

# the real param names: a fake that accepted any name hid a wrong one ("IsOnroad") that crashed on the C4
KEYS = set(re.findall(r'\{"(\w+)",', open(os.path.join(os.path.dirname(__file__), "../../../common/params_keys.h")).read()))


class FakeParams(dict):
  def __init__(self, d=()):
    super().__init__(d)
    assert set(self) <= KEYS, set(self) - KEYS

  def __setitem__(self, k, v):
    assert k in KEYS, k
    super().__setitem__(k, v)

  def get(self, k, default=None):
    assert k in KEYS, k
    return super().get(k, default)

  def get_bool(self, k):
    assert k in KEYS, k
    return bool(super().get(k, False))

  def put(self, k, v):
    self[k] = v

  def remove(self, k):
    assert k in KEYS, k
    self.pop(k, None)


class Resp:
  def __init__(self, body: bytes, status=200):
    self.body, self.status = body, status

  def raise_for_status(self):
    if self.status != 200:
      raise OSError(f"HTTP {self.status}")

  def json(self):
    return json.loads(self.body)

  def iter_content(self, n):
    for i in range(0, len(self.body), n):
      yield self.body[i:i + n]


class Server:
  def __init__(self, files: dict, schema=None, corrupt=()):
    self.files, self.got, self.corrupt = files, [], set(corrupt)
    states = {}
    for st, (body, box) in files.items():
      states[st] = {"file": f"card_{st}.sqlite", "size": len(body), "sha256": hashlib.sha256(body).hexdigest(), "bbox": box}
    self.man = {"schema_version": card_map.SCHEMA_VERSION if schema is None else schema, "data_version": "26Q1", "states": states}

  def get(self, url, auth=None, timeout=None, stream=False):
    self.got.append((url, auth))
    name = url.rsplit("/", 1)[1]
    if name == "manifest.json":
      return Resp(json.dumps(self.man).encode())
    st = name[5:-7]
    body = self.files[st][0]
    return Resp(body[:-1] + b"X" if st in self.corrupt else body)


WI = [42.5, 47.0, -92.9, -86.8]
IL = [37.0, 42.5, -91.5, -87.0]
TX = [25.8, 36.5, -106.6, -93.5]


def make(tmp_path, server, **params):
  p = FakeParams({D.SERVER_KEY: "https://example.test/cardmap/", D.AUTH_KEY: "c4:secret", D.AUTO_KEY: True, "IsOffroad": True, **params})
  mem = FakeParams({"LastGPSPosition": json.dumps({"latitude": 43.0, "longitude": -88.0})})  # Milwaukee
  return D.Downloader(p, mem, str(tmp_path), http=server), p


def test_downloads_the_state_it_is_in_and_its_neighbours_only(tmp_path):
  srv = Server({"WI": (b"wi" * 1000, WI), "IL": (b"il" * 1000, IL), "TX": (b"tx" * 1000, TX)})
  d, _p = make(tmp_path, srv)
  d.step(0.)
  assert sorted(os.listdir(tmp_path)) == [".lock", "card_IL.sqlite", "card_WI.sqlite", "installed.json", "status.json"]  # IL 55 km south: in; TX: out
  assert open(tmp_path / "card_WI.sqlite", "rb").read() == b"wi" * 1000
  assert all(a == ("c4", "secret") for _, a in srv.got) and srv.got[0][0] == "https://example.test/cardmap/manifest.json"
  st = json.load(open(tmp_path / "status.json"))
  assert set(st["installed"]) == {"WI", "IL"} and set(st["available"]) == {"WI", "IL", "TX"} and st["error"] == ""


def test_chosen_states_and_auto_off(tmp_path):
  srv = Server({"WI": (b"wi", WI), "TX": (b"tx", TX)})
  d, _p = make(tmp_path, srv, **{D.AUTO_KEY: False, D.STATES_KEY: json.dumps(["TX"])})
  d.step(0.)
  assert set(d.installed()) == {"TX"}


def test_downloads_while_driving_and_on_cellular(tmp_path):
  d, _p = make(tmp_path, Server({"WI": (b"wi", WI)}), IsOffroad=False, NetworkMetered=True)
  d.step(0.)
  assert set(d.installed()) == {"WI"}


def test_a_removed_state_stays_removed(tmp_path):
  srv = Server({"WI": (b"wi", WI), "IL": (b"il", IL)})
  d, p = make(tmp_path, srv)
  d.step(0.)
  assert set(d.installed()) == {"WI", "IL"}
  p[D.SKIP_KEY] = json.dumps(["WI"])  # what the app writes on remove
  d.remove("WI")
  p[D.CHECK_NOW_KEY] = True
  d.step(10.)  # parked in Milwaukee, auto on: WI is not fetched again
  assert set(d.installed()) == {"IL"} and not os.path.exists(tmp_path / "card_WI.sqlite")
  p[D.STATES_KEY] = json.dumps(["WI"])  # chosen again in the app (the app also clears the skip)
  p[D.SKIP_KEY] = "[]"
  p[D.CHECK_NOW_KEY] = True
  d.step(20.)
  assert set(d.installed()) == {"WI", "IL"}


def test_space_kept_above_the_deleters_floor(tmp_path, monkeypatch):
  import shutil
  from openpilot.system.loggerd import deleter
  total = 100 << 30
  free = int(total * deleter.MIN_PERCENT / 100) + D.SPARE_BYTES  # just at the floor: the download would go below it
  monkeypatch.setattr(shutil, "disk_usage", lambda _: namedtuple("du", "total used free")(total, total - free, free))
  d, _p = make(tmp_path, Server({"WI": (b"wi", WI)}))
  d.step(0.)
  assert not d.installed() and "not enough free space" in d.status["error"]
  monkeypatch.setattr(shutil, "disk_usage", lambda _: namedtuple("du", "total used free")(total, total - free - 2, free + 2))
  d.step(1e6)
  assert set(d.installed()) == {"WI"}


def test_a_bad_download_is_never_installed(tmp_path):
  srv = Server({"WI": (b"wi" * 100, WI)}, corrupt={"WI"})
  d, _p = make(tmp_path, srv)
  d.step(0.)
  assert not d.installed() and not os.path.exists(tmp_path / "card_WI.sqlite") and not os.path.exists(tmp_path / "card_WI.sqlite.part")
  assert "did not match" in json.load(open(tmp_path / "status.json"))["error"]


def test_other_schema_is_refused(tmp_path):
  d, _p = make(tmp_path, Server({"WI": (b"wi", WI)}, schema=card_map.SCHEMA_VERSION + 1))
  d.step(0.)
  assert not d.installed() and "update openpilot" in d.status["error"]


def test_update_when_the_server_has_a_new_file_and_check_timing(tmp_path):
  srv = Server({"WI": (b"old", WI)})
  d, p = make(tmp_path, srv)
  d.step(0.)
  srv2 = Server({"WI": (b"new", WI)})
  d.http = srv2
  d.step(100.)  # not due yet
  assert srv2.got == []
  p[D.CHECK_NOW_KEY] = True  # the app asks
  d.step(100.)
  assert open(tmp_path / "card_WI.sqlite", "rb").read() == b"new" and D.CHECK_NOW_KEY not in p
  n = len(srv2.got)
  d.step(200.)  # same file: nothing downloaded again
  p[D.CHECK_NOW_KEY] = True
  d.step(300.)
  assert len(srv2.got) == n + 1  # manifest only


def test_stops_when_removed_mid_download(tmp_path):
  class Removing(Server):
    def get(self, url, **kw):
      r = super().get(url, **kw)
      if not url.endswith("manifest.json"):
        p[D.SKIP_KEY] = json.dumps(["WI"])
        body, r.read = r.body, 0
        def chunks(n):
          for i in range(0, len(body), n):
            r.read += n
            yield body[i:i + n]
        r.iter_content = chunks
        self.last = r
      return r
  srv = Removing({"WI": (os.urandom(100 * D.CHUNK), WI)})
  d, p = make(tmp_path, srv)
  d.step(0.)
  r = srv.last
  assert not d.installed() and not os.path.exists(tmp_path / "card_WI.sqlite") and not os.path.exists(tmp_path / "card_WI.sqlite.part")
  assert r.read == 64 * D.CHUNK  # stopped at the first 64 MB check, not after the whole file


def test_remove_and_legacy_file(tmp_path):
  (tmp_path / D.LEGACY).write_bytes(b"old wi+il")
  d, _p = make(tmp_path, Server({"WI": (b"wi", WI), "IL": (b"il", IL)}))
  d.step(0.)
  assert not os.path.exists(tmp_path / D.LEGACY)  # both its states installed
  d.remove("IL")
  assert set(d.installed()) == {"WI"} and not os.path.exists(tmp_path / "card_IL.sqlite")


def test_no_server_set_fetches_and_writes_nothing(tmp_path):
  srv = Server({"WI": (b"wi", WI)})
  d, p = make(tmp_path, srv)
  p.remove(D.SERVER_KEY)
  d.step(0.)
  assert srv.got == [] and os.listdir(tmp_path) == []


@pytest.mark.parametrize("lat,lon,box,km", [(43., -88., WI, 0.), (42., -88., WI, 55.6)])
def test_box_distance(lat, lon, box, km):
  assert D.box_km(lat, lon, box) == pytest.approx(km, abs=.5)


def test_not_enough_space_and_part_files_never_left(tmp_path, monkeypatch):
  Usage = namedtuple("Usage", "total used free")
  srv = Server({"WI": (b"wi" * 100, WI)})
  d, _p = make(tmp_path, srv)
  monkeypatch.setattr(D.shutil, "disk_usage", lambda _: Usage(0, 0, D.SPARE_BYTES))  # 200 bytes short
  d.step(0.)
  assert not d.installed() and "free space" in d.status["error"] and [x for x in os.listdir(tmp_path) if x.endswith(".part")] == []

  class Broken(Server):
    def get(self, url, **kw):
      r = super().get(url, **kw)
      if not url.endswith("manifest.json"):
        def chunks(n):
          yield r.body[:10]
          raise OSError("connection reset")
        r.iter_content = chunks
      return r
  monkeypatch.undo()
  d2, _ = make(tmp_path / "b", Broken({"WI": (b"wi" * 100, WI)}))
  os.makedirs(tmp_path / "b")
  d2.step(0.)
  assert not d2.installed() and os.listdir(tmp_path / "b") and not [x for x in os.listdir(tmp_path / "b") if x.endswith(".part")]


def test_larger_than_the_manifest_is_cut_off(tmp_path):
  srv = Server({"WI": (b"wi" * 10, WI)})
  srv.files["WI"] = (b"wi" * 10 + b"x" * (3 * D.CHUNK), WI)  # the server sends far more than the manifest's size
  d, _p = make(tmp_path, srv)
  d.step(0.)
  assert not d.installed() and "larger" in d.status["error"]


@pytest.mark.parametrize("name", ["../../etc/passwd", "/data/x.sqlite", "card_TX.sqlite", "card_WI.db"])
def test_manifest_file_names_must_be_this_states(tmp_path, name):
  srv = Server({"WI": (b"wi", WI)})
  srv.man["states"]["WI"]["file"] = name
  d, _p = make(tmp_path, srv)
  d.step(0.)
  assert not d.installed() and "bad file name" in d.status["error"]


def test_one_failing_state_does_not_stop_the_others_and_is_not_refetched_soon(tmp_path):
  srv = Server({"IL": (b"il" * 50, IL), "WI": (b"wi" * 50, WI)}, corrupt={"IL"})
  d, p = make(tmp_path, srv)
  d.step(0.)
  assert set(d.installed()) == {"WI"} and "IL" in d.status["error"]
  n = len(srv.got)
  p[D.CHECK_NOW_KEY] = True
  d.step(60.)
  assert len(srv.got) == n + 1  # manifest only: IL's bad file is not fetched again within 6 h
  p[D.CHECK_NOW_KEY] = True
  d.step(60. + D.FAILED_RETRY_S)
  assert len(srv.got) == n + 3  # manifest + IL again


def test_removed_in_the_app_while_downloading_is_not_installed(tmp_path):
  class Removing(Server):
    def get(self, url, **kw):
      r = super().get(url, **kw)
      if url.endswith("card_TX.sqlite"):
        p[D.STATES_KEY] = json.dumps([])  # the owner removes it from the app mid-download
      return r
  srv = Removing({"TX": (b"tx" * 50, TX)})
  d, p = make(tmp_path, srv, **{D.AUTO_KEY: False, D.STATES_KEY: json.dumps(["TX"])})
  d.step(0.)
  assert not d.installed() and not os.path.exists(tmp_path / "card_TX.sqlite")


def test_position_after_a_reboot_from_the_persistent_copy(tmp_path):
  srv = Server({"WI": (b"wi", WI), "TX": (b"tx", TX)})
  d, _p = make(tmp_path, srv, LastGPSPositionFused=json.dumps({"latitude": 30.3, "longitude": -97.7}),  # Austin, gps_fuser's JSON
               LastGPSPosition=b"\x00\x01capnp")  # the persistent LastGPSPosition is ubloxd's capnp bytes, never JSON
  d.mem_params = FakeParams({"LastGPSPosition": b"{}"})  # memory copy empty after a reboot
  d.step(0.)
  assert set(d.installed()) == {"TX"}


def test_errors_never_carry_the_server_address():
  class E(Exception):
    pass
  e = E("HTTPSConnectionPool(host='secret.example', port=443): Max retries exceeded with url: /cardmap/manifest.json")
  e.response = type("R", (), {"status_code": 503})()
  assert D.safe_error(e) == "the map server answered 503"
  import requests
  assert "secret" not in D.safe_error(requests.ConnectionError("https://u:p@secret.example/cardmap/"))


def test_first_download_creates_the_map_folder(tmp_path):
  folder = tmp_path / "navsd"  # a fresh or reflashed C4: the folder does not exist yet
  d, _p = make(folder, Server({"WI": (b"wi" * 50, WI)}))
  d.step(0.)
  assert set(d.installed()) == {"WI"} and d.status["error"] == ""


def test_a_network_error_is_retried_at_the_next_check(tmp_path):
  class Flaky(Server):
    drops = 1
    def get(self, url, **kw):
      r = super().get(url, **kw)
      if not url.endswith("manifest.json") and self.drops:
        self.drops -= 1
        def chunks(n):
          yield r.body[:10]
          raise OSError("connection reset")
        r.iter_content = chunks
      return r
  srv = Flaky({"WI": (b"wi" * 50, WI)})
  d, p = make(tmp_path, srv)
  d.step(0.)
  assert not d.installed() and "connection reset" in d.status["error"]
  p[D.CHECK_NOW_KEY] = True
  d.step(60.)  # not held for 6 h: only a bad file is
  assert set(d.installed()) == {"WI"} and d.status["error"] == ""


def test_an_old_copy_is_not_counted_as_free_space(tmp_path, monkeypatch):
  import shutil
  from openpilot.system.loggerd import deleter
  (tmp_path / "card_WI.sqlite").write_bytes(b"old")
  (tmp_path / D.INSTALLED_FILE).write_text(json.dumps({"WI": {"file": "card_WI.sqlite", "size": 3, "sha256": "0"}}))
  total = 100 << 30
  free = int(total * deleter.MIN_PERCENT / 100) + D.SPARE_BYTES + 1  # the new 2 bytes fit only if the old 3 were counted free
  monkeypatch.setattr(shutil, "disk_usage", lambda _: namedtuple("du", "total used free")(total, total - free, free))
  d, _p = make(tmp_path, Server({"WI": (b"nw", WI)}))
  d.step(0.)
  assert "not enough free space" in d.status["error"] and open(tmp_path / "card_WI.sqlite", "rb").read() == b"old"


def test_progress_saved_every_10_s_on_a_slow_link(tmp_path, monkeypatch):
  seen = []
  class Slow(Server):
    def get(self, url, **kw):
      r = super().get(url, **kw)
      if not url.endswith("manifest.json"):
        body = r.body
        def chunks(n):
          for i in range(0, len(body), n):
            clock[0] += 11.  # each 1 MB takes 11 s
            yield body[i:i + n]
            seen.append(json.load(open(tmp_path / "status.json"))["downloading"] if os.path.exists(tmp_path / "status.json") else None)
        r.iter_content = chunks
      return r
  clock = [0.]
  monkeypatch.setattr(D.time, "monotonic", lambda: clock[0])
  d, _p = make(tmp_path, Slow({"WI": (os.urandom(3 * D.CHUNK), WI)}))
  d.step(0.)
  assert set(d.installed()) == {"WI"}
  assert any(s and 0 < s["done"] < s["total"] for s in seen)  # the app saw progress mid-file, not only every 64 MB


def test_file_is_on_disk_before_it_replaces_the_old_one(tmp_path, monkeypatch):
  order = []
  real_fsync, real_replace = os.fsync, os.replace
  monkeypatch.setattr(D.os, "fsync", lambda fd: (order.append("fsync"), real_fsync(fd))[1])
  monkeypatch.setattr(D.os, "replace", lambda a, b: (order.append("replace:" + os.path.basename(b)), real_replace(a, b))[1])
  d, _p = make(tmp_path, Server({"WI": (b"wi", WI)}))
  d.step(0.)
  assert set(d.installed()) == {"WI"} and order.index("fsync") < order.index("replace:card_WI.sqlite")


def test_a_part_file_left_by_a_power_cut_is_removed(tmp_path):
  (tmp_path / "card_TX.sqlite.part").write_bytes(b"x" * 100)  # TX is not wanted here: it would sit there for ever
  (tmp_path / "notes.part").write_bytes(b"keep")  # not ours
  d, _p = make(tmp_path, Server({"WI": (b"wi", WI)}))
  d.step(0.)
  assert not (tmp_path / "card_TX.sqlite.part").exists() and (tmp_path / "notes.part").exists()


def test_far_auto_states_make_room_chosen_ones_never(tmp_path, monkeypatch):
  import shutil
  from openpilot.system.loggerd import deleter
  total = 100 << 30
  floor = int(total * deleter.MIN_PERCENT / 100) + D.SPARE_BYTES
  srv = Server({"WI": (b"w" * 50, WI), "TX": (b"t" * 30, TX), "CA": (b"c" * 30, [32.5, 42.0, -124.4, -114.1])})
  for st in ("TX", "CA"):
    (tmp_path / f"card_{st}.sqlite").write_bytes(srv.files[st][0])
  (tmp_path / D.INSTALLED_FILE).write_text(json.dumps({st: {"file": f"card_{st}.sqlite", "size": 30, "sha256": srv.man["states"][st]["sha256"]}
                                                       for st in ("TX", "CA")}))
  reopened = [False]  # the turn map holds removed files open until its next folder check: space frees only then
  def usage(_):
    held = 60 if not reopened[0] else sum(30 for st in ("TX", "CA") if (tmp_path / f"card_{st}.sqlite").exists())
    free = floor + 20 + (60 - held)  # WI (50) fits only once CA's 30 are free
    return namedtuple("du", "total used free")(total, total - free, free)
  monkeypatch.setattr(shutil, "disk_usage", usage)
  d, _p = make(tmp_path, srv, **{D.STATES_KEY: json.dumps(["TX"])})  # TX chosen: kept; CA far and not chosen: removed
  d.step(0.)
  # the turn map frees a removed file's space only at its next folder check: not counted at once, retried in a minute
  assert set(d.installed()) == {"TX"} and not (tmp_path / "card_CA.sqlite").exists() and "making room" in d.status["error"]
  assert d.next_check == 60.
  reopened[0] = True
  d.step(61.)
  assert set(d.installed()) == {"WI", "TX"}


def test_no_room_made_without_a_position_or_from_chosen_states(tmp_path, monkeypatch):
  import shutil
  monkeypatch.setattr(shutil, "disk_usage", lambda _: namedtuple("du", "total used free")(100 << 30, 0, 0))  # never room
  for st in ("TX", "CA"):
    (tmp_path / f"card_{st}.sqlite").write_bytes(b"x")
  (tmp_path / D.INSTALLED_FILE).write_text(json.dumps({st: {"file": f"card_{st}.sqlite", "size": 1, "sha256": "0"} for st in ("TX", "CA")}))
  srv = Server({"WI": (b"w", WI), "TX": (b"t", TX)})  # CA chosen but missing from this manifest
  d, _p = make(tmp_path, srv, **{D.STATES_KEY: json.dumps(["CA"])})
  d.step(0.)
  assert set(d.installed()) == {"CA"}  # TX (far, auto) removed; CA chosen: kept although the manifest left it out
  (tmp_path / "card_TX.sqlite").write_bytes(b"x")
  (tmp_path / D.INSTALLED_FILE).write_text(json.dumps({st: {"file": f"card_{st}.sqlite", "size": 1, "sha256": "0"} for st in ("TX", "CA")}))
  d2, _ = make(tmp_path, srv, **{D.STATES_KEY: json.dumps(["WI"])})  # WI needs room
  d2.mem_params.pop("LastGPSPosition")  # no position at all: the state the car is in could not be told apart
  d2.step(0.)
  assert set(d2.installed()) == {"TX", "CA"} and "not enough free space" in d2.status["error"]


def test_status_written_around_each_state_while_the_link_times_out(tmp_path, monkeypatch):
  clock = [0.]
  monkeypatch.setattr(D.time, "monotonic", lambda: clock[0])
  writes = []
  class Dead(Server):
    def get(self, url, **kw):
      if url.endswith("manifest.json"):
        return super().get(url, **kw)
      clock[0] += D.TIMEOUT_S  # each state times out
      raise OSError("timed out")
  d, _p = make(tmp_path, Dead({"WI": (b"w", WI), "IL": (b"i", IL), "MN": (b"m", [43.5, 49.4, -97.2, -89.5])}))
  real = d._write_json
  d._write_json = lambda n, o: (writes.append((n, clock[0])), real(n, o))[1]
  d.step(0.)
  t = [w[1] for w in writes if w[0] == D.STATUS_FILE]
  assert max(b - a for a, b in itertools.pairwise(t)) <= D.TIMEOUT_S  # never more than one timeout between writes


def test_status_rewritten_only_on_change_or_every_minute(tmp_path, monkeypatch):
  clock = [0.]
  monkeypatch.setattr(D.time, "monotonic", lambda: clock[0])
  d, p = make(tmp_path, Server({"WI": (b"wi", WI)}))
  d.step(0.)
  st = tmp_path / D.STATUS_FILE
  t1 = json.load(open(st))["t"]
  for _ in range(3):  # 30 s polls, nothing changed
    clock[0] += 30.
    if clock[0] < D.STATUS_EVERY_S:
      d.step(clock[0])
      assert json.load(open(st))["t"] == t1
  clock[0] = D.STATUS_EVERY_S + 1.
  d.step(clock[0])
  assert d._saved[1] == clock[0]
  p[D.CHECK_NOW_KEY] = True  # something changes (a check): written at once
  clock[0] += 1.
  d.step(clock[0])
  assert d._saved[1] == clock[0]
