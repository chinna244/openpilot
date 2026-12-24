import pytest

from openpilot.system.settings_web import fuel_log, storage

DAY = 86400


@pytest.fixture(autouse=True)
def data_dir(tmp_path, monkeypatch):
  monkeypatch.setenv("SETTINGS_WEB_DATA", str(tmp_path))


def entry(t, **kw):
  return {"counts": 15141.64, "m": 16093.4, "start": 47.5, "end": 39.5, "t0": t - 600, "t": t} | kw


ROW = [400, 1000, 47.5, 39.5, 1.0, 10.0]


def test_drives_stay_after_the_param_drops_them():
  assert fuel_log.sync({"a": entry(1000)}, 1000) and not fuel_log.sync({"a": entry(1000)}, 1000)
  assert fuel_log.sync({"b": entry(5000)}, 5000)
  assert [d[1] for d in fuel_log.view(None)["drives"]] == [1000, 5000] and fuel_log.view(None)["drives"][0] == ROW


def test_the_current_drive_is_shown_and_updated():
  fuel_log.sync({"a": entry(1000)}, 1000)
  assert fuel_log.view({"a": entry(1000, end=38)})["drives"] == [[400, 1000, 47.5, 38, 1.0, 10.0]]
  assert fuel_log.view(None)["drives"] == [ROW]  # not saved by looking at it


def test_old_drives_go():
  fuel_log.sync({"a": entry(1000)}, 1000)
  fuel_log.sync({"b": entry(1000 + fuel_log.KEEP_S + DAY)}, 1000 + fuel_log.KEEP_S + DAY)
  assert list(storage.load_json(fuel_log.FILE, {})) == ["b"]


@pytest.mark.parametrize("bad", [None, "x", {"a": 1}, {"a": entry(1000) | {"t": None}}, {"a": entry(1000, m="x")}, {"a": entry(1000) | {"t": float("nan")}}])
def test_unusable_param(bad):
  assert fuel_log.view(bad)["drives"] == [] and not fuel_log.sync(bad, 0)


@pytest.mark.parametrize("t0", [None, "x", 5000])
def test_unknown_start_time(t0):
  assert fuel_log.view({"a": entry(1000, t0=t0)})["drives"][0][:2] == [1000, 1000]


@pytest.mark.parametrize("bad", [[], "x", {"a": [1, 2]}, {"a": ["x"] * 6}, {"a": None}])
def test_unusable_file(bad):
  storage.save_json(fuel_log.FILE, bad)
  assert fuel_log.view({"b": entry(1000)})["drives"] == [ROW]


def test_a_file_that_cannot_be_read_is_not_replaced():
  fuel_log.sync({"a": entry(1000)}, 1000)
  with open(storage.path(fuel_log.FILE)) as f:
    whole = f.read()
  with open(storage.path(fuel_log.FILE), "w") as f:
    f.write(whole[:-5])  # being copied
  assert not fuel_log.sync({"b": entry(5000)}, 5000)
  with open(storage.path(fuel_log.FILE), "w") as f:
    f.write(whole)
  assert fuel_log.sync({"b": entry(5000)}, 5000) and len(fuel_log.view(None)["drives"]) == 2


def test_a_start_level_the_car_takes_back():
  storage.save_json(fuel_log.FILE, {"odd": [1, 2, 100.0, 87.5, 0.143, 2.4], "long": [3, 4, 44.5, 15.0, 4.276, 101.9], "hill": [5, 6, 50, 45, 0.1, 1],
                                    "refuel with the car on": [7, 8, 20, 100, 0.1, 1]})
  assert [d[2] for d in fuel_log.view(None)["drives"]] == [88.4, 44.5, 50, 20]
