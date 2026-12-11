"""The phone app's Card Maps page API (settings_web.cardmaps_state / cardmaps_action)."""
import json

import pytest

import openpilot.system.settings_web.settings_web as sw
from openpilot.sunnypilot.mapd import card_download as CD
from openpilot.sunnypilot.mapd.live_map_data import card_map


class P(dict):
  def get(self, k, return_default=False):
    return super().get(k)

  def get_bool(self, k):
    return bool(super().get(k))

  def put(self, k, v):
    self[k] = v

  def put_bool(self, k, v):
    self[k] = bool(v)

  def remove(self, k):
    self.pop(k, None)


@pytest.fixture
def env(monkeypatch, tmp_path):
  p = P({CD.AUTO_KEY: True})
  monkeypatch.setattr(sw, "params", p)
  monkeypatch.setattr(sw, "parked", lambda: True)
  monkeypatch.setattr(card_map, "DEFAULT_DIR", str(tmp_path))
  monkeypatch.setattr(CD.Downloader.__init__, "__defaults__", (str(tmp_path), None))
  return p, tmp_path


def test_server_must_be_https_with_a_login(env):
  p, _ = env
  assert sw.cardmaps_action({"action": "server", "url": "http://x.test/", "user": "a", "password": "b"})[0] is False
  assert sw.cardmaps_action({"action": "server", "url": "https://x.test/cardmap", "user": "", "password": "b"})[0] is False
  ok, _ = sw.cardmaps_action({"action": "server", "url": "https://x.test/cardmap", "user": "c4", "password": "pw"})
  assert ok and p[CD.SERVER_KEY] == "https://x.test/cardmap/" and p[CD.AUTH_KEY] == "c4:pw" and p[CD.CHECK_NOW_KEY]
  assert sw.cardmaps_state()["server"] == "x.test"  # host only: the login never goes back to the phone


def test_add_remove_and_auto(env):
  p, folder = env
  assert sw.cardmaps_action({"action": "add", "state": "TX"})[0]
  assert json.loads(p[CD.STATES_KEY]) == ["TX"]
  assert sw.cardmaps_action({"action": "add", "state": "texas"})[0] is False  # not a state code
  (folder / "card_TX.sqlite").write_bytes(b"x")
  (folder / CD.INSTALLED_FILE).write_text(json.dumps({"TX": {"file": "card_TX.sqlite", "size": 1, "sha256": "0"}}))
  assert sw.cardmaps_state()["installed"]["TX"]["size"] == 1
  p.remove(CD.CHECK_NOW_KEY)
  ok, _ = sw.cardmaps_action({"action": "remove", "state": "TX"})
  assert ok and json.loads(p[CD.STATES_KEY]) == [] and not (folder / "card_TX.sqlite").exists()
  assert json.loads(p[CD.SKIP_KEY]) == ["TX"] and p[CD.CHECK_NOW_KEY]  # stays removed: auto skips it; queue refreshed now
  p.remove(CD.CHECK_NOW_KEY)
  sw.cardmaps_action({"action": "add", "states": ["TX", "WI"]})
  assert json.loads(p[CD.SKIP_KEY]) == [] and json.loads(p[CD.STATES_KEY]) == ["TX", "WI"]  # added again: no longer skipped
  sw.cardmaps_action({"action": "auto", "on": False})
  assert p[CD.AUTO_KEY] is False and sw.cardmaps_state()["auto"] is False


def test_remove_only_parked(env, monkeypatch):
  _, folder = env
  monkeypatch.setattr(sw, "parked", lambda: False)
  (folder / "card_WI.sqlite").write_bytes(b"x")
  (folder / CD.INSTALLED_FILE).write_text(json.dumps({"WI": {"file": "card_WI.sqlite", "size": 1, "sha256": "0"}}))
  ok, _ = sw.cardmaps_action({"action": "remove", "state": "WI"})
  assert not ok and (folder / "card_WI.sqlite").exists()


def test_state_reads_status_and_legacy(env):
  _, folder = env
  (folder / CD.STATUS_FILE).write_text(json.dumps({"available": {"WI": {"size": 5}}}))
  (folder / CD.LEGACY).write_bytes(b"abc")
  s = sw.cardmaps_state()
  assert s["status"]["available"]["WI"]["size"] == 5 and s["legacy"] == 3 and s["near_km"] == CD.NEAR_KM and s["offroad"]
