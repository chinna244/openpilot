"""Backup/restore, settings history, drive reports and push notifications of the phone app."""
import itertools
import json
import os
import tempfile
import threading
import time
import unittest.mock
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

import pytest
import zstandard

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
import openpilot.system.settings_web.settings_web as sw
from openpilot.system.settings_web import backup, drive_data, drive_report, push, storage
from openpilot.system.settings_web.history import SettingsHistory

MAZDA_CAPS = {"brand": "mazda", "has_longitudinal_control": True, "alpha_long_available": True, "torque_allowed": True, "steer_control_type": "torque"}


class TestExtras(OpenpilotTestCase):
  def setup_method(self):
    os.environ["SETTINGS_WEB_DATA"] = self.data = tempfile.mkdtemp()
    sw.params = self.params = Params()
    self.params.put_bool("IsOffroad", True, block=True)
    sw.APP = self.app = sw.App()
    self.app.metadata()
    self.app._caps = dict(MAZDA_CAPS)
    self.app._caps_t = float("inf")
    sw.HISTORY = self.hist = SettingsHistory(sw.read_value, sw.history_keys)
    sw.PUSH = sw.Push()
    sw.NOTIFIER = sw.Notifier(sw.PUSH)

  def teardown_method(self):
    sw.HISTORY = sw.PUSH = sw.NOTIFIER = None
    os.environ.pop("SETTINGS_WEB_DATA", None)

  # ---- backup ----
  def test_backup_roundtrip_and_undo(self):
    p = self.params
    p.put_bool("MazdaTjaButton", True, block=True)
    p.put("LongitudinalPersonality", 0, block=True)
    p.put("SettingsWebKonikToken", "tok-A", block=True)
    data = sw.backup_export()
    assert backup.check_backup(data) is None
    assert data["params"]["SettingsWebKonikToken"]["value"] == "tok-A"  # logins included (owner's choice)
    for k in ("DongleId", "GitCommit", "CarParamsPersistent", "ModelManager_ModelsCache", "UpdaterState"):
      assert k not in data["params"], k
    json.dumps(data)  # the file the phone saves

    p.put_bool("MazdaTjaButton", False, block=True)
    p.put("LongitudinalPersonality", 2, block=True)
    p.put("SettingsWebKonikToken", "tok-B", block=True)
    data["params"]["DongleId"] = {"type": "STRING", "value": "evil"}  # not on the list: ignored
    data["params"]["MazdaTjaButton"] = {"type": "BOOL", "value": True}
    data["params"]["IsMetric"] = {"type": "STRING", "value": "1"}  # wrong type: ignored
    ok, msg, extra = sw.backup_action({"action": "restore", "backup": data})
    assert ok, msg
    assert p.get_bool("MazdaTjaButton") and p.get("LongitudinalPersonality") == 0 and p.get("SettingsWebKonikToken") == "tok-A"
    assert p.get("DongleId") != "evil" and extra["skipped"] == 2

    ok, msg, _ = sw.backup_action({"action": "undo_restore"})
    assert ok, msg
    assert not p.get_bool("MazdaTjaButton") and p.get("LongitudinalPersonality") == 2 and p.get("SettingsWebKonikToken") == "tok-B"
    assert not sw.backup_action({"action": "undo_restore"})[0]  # one step only

  def test_saved_on_device_list_restore_delete(self):
    p = self.params
    p.put("LongitudinalPersonality", 0, block=True)
    ok, _, extra = sw.backup_action({"action": "save_device"})
    assert ok
    sid = extra["id"]
    lst = sw.saved_backups()
    assert [b["id"] for b in lst] == [sid] and lst[0]["count"] > 0 and "params" not in lst[0]  # no values in the list
    p.put("LongitudinalPersonality", 2, block=True)
    ok, msg, _ = sw.backup_action({"action": "restore_saved", "id": sid})
    assert ok, msg
    assert p.get("LongitudinalPersonality") == 0
    assert sw.backup_action({"action": "undo_restore"})[0] and p.get("LongitudinalPersonality") == 2
    for bad in ("../pre_restore", "x", None, sid + "/../x"):
      assert not sw.backup_action({"action": "restore_saved", "id": bad})[0]
      assert not sw.backup_action({"action": "delete_saved", "id": bad})[0]
    assert sw.backup_action({"action": "delete_saved", "id": sid})[0] and sw.saved_backups() == []
    for _ in range(sw.SAVED_MAX + 2):  # same second: suffixed ids, oldest dropped
      sw.backup_action({"action": "save_device"})
    assert len(sw.saved_backups()) == sw.SAVED_MAX

  def test_restore_with_hotspot_change_does_not_deadlock(self):
    self.params.put("SettingsWebNetStatus", {"password": "oldpass123", "band": "bg", "active": False}, block=True)
    data = sw.backup_export()
    data["hotspot"] = {"password": "newpass123", "band": "a"}
    out = []
    t = threading.Thread(target=lambda: out.append(sw.backup_action({"action": "restore", "backup": data})), daemon=True)
    t.start()
    t.join(5)
    assert out and out[0][0], "restore hung"
    assert [r["op"] for r in self.params.get("SettingsWebNetRequest")] == ["password", "band"]
    assert sw._write_lock.acquire(timeout=1)  # released afterwards
    sw._write_lock.release()

  def test_undo_restore_removes_keys_that_were_unset(self):
    self.params.remove("MapboxToken")
    data = sw.backup_export()
    data["params"]["MapboxToken"] = {"type": "STRING", "value": "pk.restored"}
    assert sw.backup_action({"action": "restore", "backup": data})[0]
    assert self.params.get("MapboxToken") == "pk.restored"
    assert sw.backup_action({"action": "undo_restore"})[0]
    assert self.params.get("MapboxToken") is None

  def test_backup_file_cant_unset_or_pick_unknown_car(self):
    self.params.put("MapboxToken", "pk.keep", block=True)
    data = sw.backup_export()
    data["params"]["MapboxToken"] = {"unset": True}  # only the C4's own undo copy may remove keys
    data["params"]["CarPlatformBundle"] = {"type": "JSON", "value": {"name": "NOT A CAR"}}
    ok, _, extra = sw.backup_action({"action": "restore", "backup": data})
    assert ok and extra["skipped"] == 2
    assert self.params.get("MapboxToken") == "pk.keep" and self.params.get("CarPlatformBundle") is None

  def test_restore_rechecks_parked_under_the_lock(self, monkeypatch):
    data = sw.backup_export()
    data["params"]["MazdaTjaButton"] = {"type": "BOOL", "value": True}
    self.params.put_bool("MazdaTjaButton", False, block=True)
    real = sw._restore_checker

    def car_turns_on(d, **kw):  # ignition on between the first check and the writes
      self.app.device_stats = {"t": sw.time.monotonic(), "ignition": True}
      return real(d, **kw)
    monkeypatch.setattr(sw, "_restore_checker", car_turns_on)
    ok, msg, _ = sw.backup_action({"action": "restore", "backup": data})
    assert not ok and "car off" in msg and not self.params.get_bool("MazdaTjaButton")

  def test_restore_value_checks(self):
    data = sw.backup_export()
    data["params"]["LongitudinalPersonality"] = {"type": "INT", "value": 7}  # not one of the choices
    data["params"]["MazdaTjaButton"] = {"type": "BOOL", "value": True}
    ok, _, _ = sw.backup_action({"action": "restore", "backup": data})
    assert ok and self.params.get("LongitudinalPersonality") != 7 and self.params.get_bool("MazdaTjaButton")
    assert not sw._restore_checker(data)("JoystickDebugMode", True)  # test modes never come from a file

  def test_restore_needs_parked_and_valid_file(self):
    data = sw.backup_export()
    assert not sw.backup_action({"action": "restore", "backup": {"format": "nope"}})[0]
    self.params.put_bool("IsOffroad", True, block=True)
    self.app.device_stats = {"t": sw.time.monotonic(), "ignition": True}  # offroad mode while driving
    ok, msg, _ = sw.backup_action({"action": "restore", "backup": data})
    assert not ok and "car off" in msg

  # ---- history ----
  def test_history_sources_and_undo(self):
    assert self.hist.check() == 0  # baseline
    assert self.app.set_value("MazdaTjaButton", True)[0]
    self.hist.check()
    self.params.put("LongitudinalPersonality", 2, block=True)  # changed on the C4 / steering wheel
    self.hist.check()
    es = self.hist.entries()
    assert [(e["key"], e["source"]) for e in es[:2]] == [("LongitudinalPersonality", "c4"), ("MazdaTjaButton", "phone")]
    assert es[1]["old"] in (False, None) and es[1]["new"] is True
    ok, msg = sw.history_action({"action": "undo", "id": es[1]["id"]})
    assert ok, msg
    self.hist.check()
    assert not self.params.get_bool("MazdaTjaButton") and self.hist.entries()[0]["source"] == "undo"
    assert storage.load_json("history.json", {})["entries"]  # kept across restarts
    assert not sw.history_action({"action": "undo", "id": 99999})[0]

  def test_history_undo_int_toggle(self):
    self.hist.check()
    assert self.app.set_value("BlinkerPauseLateralControl", True)[0]
    self.hist.check()
    e = self.hist.entries()[0]
    assert e["key"] == "BlinkerPauseLateralControl"
    ok, msg = sw.history_action({"action": "undo", "id": e["id"]})
    assert ok, msg
    assert not self.params.get("BlinkerPauseLateralControl")

  def test_history_extra_settings(self):
    sw.HISTORY = hist = SettingsHistory(sw.history_value, sw.history_keys, sw.HISTORY_HIDDEN, sw.HISTORY_UNSET_OK)
    self.params.remove("DisablePowerDown")
    self.params.remove("JetlinkWebPassword")
    self.params.put_bool("SettingsWebHotspotAuto", False, block=True)
    self.params.put("MapboxToken", "pk.secret-one", block=True)
    self.params.put("UpdaterTargetBranch", "develop", block=True)
    hist.check()  # baseline
    assert sw.network_action({"op": "auto", "value": True})[0]  # phone's Network page
    self.params.put("MapboxToken", "pk.secret-two", block=True)
    self.params.put("UpdaterTargetBranch", "some-branch", block=True)
    self.params.put_bool("DisablePowerDown", True, block=True)  # never set before
    self.params.put("JetlinkWebPassword", "first-pw", block=True)  # first sign-in
    assert hist.check() == 5
    es = {e["key"]: e for e in hist.entries()}
    auto, tok, br = es["SettingsWebHotspotAuto"], es["MapboxToken"], es["UpdaterTargetBranch"]
    assert (auto["old"], auto["new"], auto["source"]) == (False, True, "phone")
    assert (tok["old"], tok["new"]) == ("set", "changed") and "secret" not in json.dumps(storage.load_json("history.json", {}))
    ok, msg = sw.history_action({"action": "undo", "id": auto["id"]})
    assert ok, msg
    assert not self.params.get_bool("SettingsWebHotspotAuto")
    hist.check()
    assert hist.entries()[0]["key"] == "SettingsWebHotspotAuto" and hist.entries()[0]["source"] == "undo"
    for e in (tok, br):  # logins and the update branch aren't set back from the history
      assert not sw.history_action({"action": "undo", "id": e["id"]})[0]
    assert self.params.get("UpdaterTargetBranch") == "some-branch"
    assert (es["DisablePowerDown"]["old"], es["DisablePowerDown"]["new"]) == (False, True)
    assert (es["JetlinkWebPassword"]["old"], es["JetlinkWebPassword"]["new"]) == ("not set", "set")
    self.params.remove("JetlinkWebPassword")  # sign-out
    self.params.remove("UpdaterTargetBranch")  # cleared at every start: not a change
    assert hist.check() == 1 and hist.entries()[0]["new"] == "not set"
    assert "first-pw" not in json.dumps(storage.load_json("history.json", {}))

  def test_history_records_before_the_phone_opens(self):
    app = sw.APP = sw.App()  # fresh start: nothing loaded the settings list yet
    assert app._schema is None
    hist = SettingsHistory(sw.read_value, sw.history_keys)
    hist.check()
    self.params.put("LongitudinalPersonality", 2 if self.params.get("LongitudinalPersonality") != 2 else 1, block=True)
    assert hist.check() == 1

  def test_history_undo_keeps_driving_locks(self):
    self.hist.check()
    self.params.put_bool("TorqueParamsOverrideEnabled", True, block=True)
    self.hist.check()
    e = self.hist.entries()[0]
    assert e["key"] == "TorqueParamsOverrideEnabled"
    self.params.put_bool("IsOffroad", False, block=True)
    self.app.engaged = lambda: True  # driving, engaged
    ok, msg = sw.history_action({"action": "undo", "id": e["id"]})
    assert not ok and "Disengage" in msg and self.params.get_bool("TorqueParamsOverrideEnabled")

  def test_drive_data_segment(self):
    root = tempfile.mkdtemp()
    route = "0000000b--1234567890"
    steps = [(100 + i / 10, 20.0, 0.0, 10 <= i < 40, False, i == 5, "", "normal", []) for i in range(60)]
    fp = os.path.join(root, f"{route}--3", "qlog.zst")
    self._qlog(fp, steps)
    extra = []
    for t, present in ((101.0, True), (103.0, False)):  # lead seen at 1 s, gone at 3 s
      rs = messaging.new_message("radarState")
      rs.logMonoTime = int(t * 1e9) - 5
      rs.radarState.leadOne.present, rs.radarState.leadOne.dRel, rs.radarState.leadOne.vLead = present, 30.0, 18.0
      extra.append(rs.to_bytes())
    ec = messaging.new_message("extrinsicsCalibration")  # mounted straight, camera 1.3 m up
    ec.logMonoTime = int(100.5 * 1e9)
    ec.extrinsicsCalibration.calStatus, ec.extrinsicsCalibration.rpyCalib, ec.extrinsicsCalibration.height = "calibrated", [0.0, 0.0, 0.0], [1.3]
    ds = messaging.new_message("deviceState")
    ds.logMonoTime, ds.deviceState.deviceType = int(100.5 * 1e9), "mici"
    nc = messaging.new_message("narrowRoadCameraState")
    nc.logMonoTime, nc.narrowRoadCameraState.sensor = int(100.5 * 1e9), "os04c10"
    dm = messaging.new_message("drivingModelData")
    dm.logMonoTime = int(101.0 * 1e9) - 3
    path = dm.drivingModelData.path
    path.xCoefficients, path.yCoefficients, path.zCoefficients = [0, 10, 0, 0, 0], [0.5, 0, 0, 0, 0], [0] * 5
    dm.drivingModelData.laneLineMeta.leftY, dm.drivingModelData.laneLineMeta.leftProb = -1.8, 0.9
    extra += [ec.to_bytes(), ds.to_bytes(), nc.to_bytes(), dm.to_bytes()]
    cc = messaging.new_message("carControl")
    cc.logMonoTime = int(102.0 * 1e9) - 5
    cc.carControl.latActive, cc.carControl.actuators.torque = True, 0.25
    extra.append(cc.to_bytes())
    with open(fp, "rb") as f:
      raw = zstandard.ZstdDecompressor().stream_reader(f.read()).read()
    with open(fp, "wb") as f:
      f.write(zstandard.ZstdCompressor().compress(raw + b"".join(extra)))
    os.makedirs(os.path.join(root, f"{route}--4"))  # no qlog
    open(os.path.join(root, f"{route}--4", "qcamera.ts"), "wb").close()
    assert drive_data.route_files(root, route, 3) == {"segs": [3], "vsegs": [4], "files": {"qlog.zst": os.path.getsize(fp)}}
    os.makedirs(os.path.join(root, f"{route}--6"))
    open(os.path.join(root, f"{route}--6", "qcamera.ts"), "wb").close()
    open(os.path.join(root, f"{route}--3", "rlog"), "wb").close()  # uncompressed full log: named as it is
    assert drive_data.route_files(root, route, 3)["files"] == {"qlog.zst": os.path.getsize(fp), "rlog": 0}
    from unittest import mock
    with mock.patch.dict(os.environ, {"LOG_ROOT": root}):  # a missing minute (5) is marked in the video playlist
      assert sw.local_playlist(route).split("\n")[5:9] == ["#EXTINF:60.0,", f"/api/local/{route}--4/qcamera.ts", "#EXT-X-DISCONTINUITY", "#EXTINF:60.0,"]
    d = drive_data.segment(root, route, 3)
    c = d["cols"]
    assert len(c["t"]) == 60 and c["t"][0] == 0 and c["v"][0] == 20.0 and c["ped"][5] == 1
    assert c["st"][0] == 0 and c["st"][11] == 1 and c["st"][25] == 2 and c["ot"][25] == 25  # carControl at 2 s -> steering
    assert c["ld"][9] is None and c["ld"][10] == 30.0 and c["lv"][15] == 18.0 and c["ld"][25] is None  # stale after 1 s, gone at 3 s
    assert d["mdl"] == [[1.0, 0, 10, 0, 0, 0, 0.5, 0, 0, 0, 0, 0, 0, 0, 0, 0, -1.8, 0.0, 0.9, 0.0]]
    m, hgt = d["cam"]["m"], d["cam"]["h"]
    def proj(x, y, z):
      w = m[6] * x + m[7] * y + m[8] * z
      return (m[0] * x + m[1] * y + m[2] * z) / w, (m[3] * x + m[4] * y + m[5] * z) / w
    assert hgt == 1.3 and all(abs(proj(x, 0, hgt)[0] - 0.5) < 0.01 for x in (5, 50))  # straight ahead: the middle of the picture
    assert 0.5 < proj(100, 0, hgt)[1] < proj(10, 0, hgt)[1] < 1 and proj(10, 2, hgt)[0] > 0.5  # road below the horizon, nearer is lower; +y right
    assert drive_data.segment(root, route, 3) is d  # cached
    assert drive_data.segment(root, route, 4) is None and drive_data.segment(root, "../x", 3) is None and drive_data.segment(root, route, -1) is None

  def test_drive_data_cloud_segment(self):
    from unittest import mock
    root = tempfile.mkdtemp()
    fp = os.path.join(root, "q", "qlog.zst")
    self._qlog(fp, [(100 + i / 10, 15.0, 0.0, True, False, False, "", "normal", []) for i in range(50)])
    raw = open(fp, "rb").read()
    full = "0123456789abcdef|0000000e--1234567890"
    files = {"qlogs": [f"https://x/{full.replace('|', '/')}/{n}/qlog.zst" for n in (2, 3)] + ["http://evil/0000000e--1234567890--4/qlog.zst"],
             "qcameras": [f"https://x/{full.replace('|', '/')}/{n}/qcamera.ts" for n in (2, 3, 5)]}

    class Resp:
      status_code = 200
      def __init__(self, body): self.body = body
      def __enter__(self): return self
      def __exit__(self, *a): return False
      def iter_content(self, n): return [self.body[i:i + n] for i in range(0, len(self.body), n)]
    with mock.patch.object(sw, "_cached", return_value=files), mock.patch("requests.get", return_value=Resp(raw)) as g:
      d = sw.remote_segdata("konik", full, "")
      assert d["seg"] == 2 and d["segs"] == [2, 3] and d["vsegs"] == [2, 3, 5] and len(d["cols"]["t"]) == 50 and d["cols"]["st"][10] == 1
      assert g.call_args[0][0] == files["qlogs"][0]  # only the server's https links
      assert sw.remote_segdata("konik", full, "3")["seg"] == 3 and g.call_count == 2
      assert sw.remote_segdata("konik", full, "2") is not None and g.call_count == 2  # cached
      assert sw.remote_segdata("konik", full, "4") is None and g.call_count == 2  # the http link is never fetched
      assert sw.remote_segdata("other", full, "2") is None and sw.remote_segdata("konik", "../x", "2") is None
      assert sw.remote_segdata("konik", full, "-1") is None
      assert sw.remote_segdata("konik", full, "", lists_only=True) == {"segs": [2, 3], "vsegs": [2, 3, 5]} and g.call_count == 2
      pl = sw.remote_playlist("konik", full).split("\n")
      assert pl.index("#EXT-X-DISCONTINUITY") == pl.index(files["qcameras"][2]) - 2 and pl.count("#EXT-X-DISCONTINUITY") == 1
    with mock.patch.object(sw, "_cached", return_value=files), mock.patch("requests.get", return_value=Resp(b"x" * (drive_data.REMOTE_MAX_BYTES + 1))):
      drive_data._cache.clear()
      assert sw.remote_segdata("konik", full, "3") is None  # too big: dropped

  # ---- drive report ----
  @staticmethod
  def _qlog(path, steps):
    """steps: (t, v, a, enabled, brake, gas, alert, alert_status, event names)"""
    msgs = []
    for t, v, a, en, brake, gas, alert, status, events in steps:
      cs = messaging.new_message("carState")
      cs.logMonoTime = int(t * 1e9)
      cs.carState.vEgo, cs.carState.aEgo, cs.carState.brakePressed, cs.carState.gasPressed = v, a, brake, gas
      ss = messaging.new_message("selfdriveState")
      ss.logMonoTime = int(t * 1e9) + 1
      ss.selfdriveState.enabled, ss.selfdriveState.alertText1, ss.selfdriveState.alertStatus = en, alert, status
      msgs += [cs.to_bytes(), ss.to_bytes()]
      if events:
        oe = messaging.new_message("onroadEvents", len(events))
        oe.logMonoTime = int(t * 1e9) + 2
        for i, n in enumerate(events):
          oe.onroadEvents[i].name = n
        msgs.append(oe.to_bytes())
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
      f.write(zstandard.ZstdCompressor().compress(b"".join(msgs)))

  def test_drive_report(self):
    root = tempfile.mkdtemp()
    route = "0000000a--1234567890"
    steps = []
    for i in range(600):  # 60 s at 10 Hz, 20 m/s
      t = 100 + i / 10
      en = 5 <= t - 100 < 30 or 40 <= t - 100 < 50
      brake = 29.5 <= t - 100 < 30.5
      a = -4.0 if 20 <= t - 100 < 20.3 else 0.0
      alert, status = ("Steer Left", "normal") if 10 <= t - 100 < 11 else ("Road Edge Ahead", "userPrompt") if 12 <= t - 100 < 13 else ("", "normal")
      events = ["buttonCancel"] if 49.8 <= t - 100 < 50 else []
      steps.append((t, 20.0, a, en, brake, False, alert, status, events))
    self._qlog(os.path.join(root, f"{route}--0", "qlog.zst"), steps[:300])
    self._qlog(os.path.join(root, f"{route}--1", "qlog.zst"), steps[300:])
    os.makedirs(os.path.join(root, f"{route}--2"))  # no qlog (yet)
    drives = [{"route": route, "recording": False, "start": 1000.0, "end": 1060.0}]
    fuel = {"gallons": 1.05, "mpg": 24, "start": 48, "end": 40}
    rep = drive_report.make_next(drives, root, lambda: True, {route: fuel}.get)
    assert rep["fuel"] == fuel and drive_report.full(route)["fuel"] == fuel
    assert rep and rep["segments"] == 3 and rep["missing"] == 1
    assert 59 <= rep["duration_s"] <= 60 and rep["miles"] == round(20 * 59.9 / 1609.34, 1)
    assert 57 <= rep["engaged_pct"] <= 59  # 35 of 60 s
    assert [d["reason"] for d in rep["disengagements"]] == ["Brake pedal", "Cancel button"]
    assert [a["text"] for a in rep["alerts"]] == ["Road Edge Ahead"]  # info banners skipped
    assert len(rep["hard_brakes"]) == 1 and rep["hard_brakes"][0]["engaged"]
    assert drive_report.make_next(drives, root, lambda: True) is None  # never parsed twice
    s = drive_report.summary(route)
    assert s["disengagements"] == 2 and s["hard_brakes"] == 1
    # interrupted (car turned on): nothing saved, tried again later
    os.unlink(storage.path(drive_report.report_file(route)))
    assert drive_report.make_next(drives, root, lambda: False) is None
    assert not os.path.exists(storage.path(drive_report.report_file(route)))
    # unreadable logs: an error report, no numbers
    bad = "0000000b--1234567890"
    os.makedirs(os.path.join(root, f"{bad}--0"))
    with open(os.path.join(root, f"{bad}--0", "qlog.zst"), "wb") as f:
      f.write(b"garbage")
    for _ in range(drive_report.READ_TRIES - 1):  # tried again on later passes before giving up
      assert drive_report.make_next([{"route": bad, "recording": False}], root, lambda: True) is None
    assert drive_report.make_next([{"route": bad, "recording": False}], root, lambda: True)["error"]
    assert drive_report.summary(bad) is None
    # the deleter removed a drive: its report goes too; unreadable or empty log folder: nothing deleted
    import shutil
    assert drive_report.prune(os.path.join(root, "missing")) == 0 and drive_report.prune(tempfile.mkdtemp()) == 0
    assert os.path.exists(storage.path(drive_report.report_file(bad)))
    shutil.rmtree(os.path.join(root, f"{bad}--0"))
    assert drive_report.prune(root) == 1 and not os.path.exists(storage.path(drive_report.report_file(bad)))
    # the ring outlives the report (Konik still lists the drive); a failed write keeps the report
    ring = {"both": 50, "steer": 10, "cruise": 0, "stop": 5, "help": 5, "you": 30}
    gone, plain = "0000000c--1234567890", "0000000d--1234567890"
    storage.save_json(drive_report.report_file(gone), {"route": gone, "ring": ring, "path": [[0, 1.0, 43.0, -88.0, 2, 20]]})
    storage.save_json(drive_report.report_file(plain), {"route": plain, "ring": None})
    with unittest.mock.patch.object(storage, "save_json", side_effect=OSError), pytest.raises(OSError):
      drive_report.prune(root)
    assert drive_report.full(gone) and drive_report.rings()[gone] == ring
    assert drive_report.prune(root) == 2 and drive_report.full(gone) is None
    assert drive_report.rings()[gone] == ring and plain not in drive_report.rings()
    assert storage.load_json(drive_report.RINGS_FILE, {}) == {gone: ring}  # the ring only: no route map
    assert drive_report.prune(root) == 0 and drive_report.rings()[gone] == ring
    # a saved file that can't be read is never written over, and the reports stay
    fp, later = storage.path(drive_report.RINGS_FILE), "0000000e--1234567890"
    storage.save_json(drive_report.report_file(later), {"route": later, "ring": ring})
    with open(fp) as f:
      good = f.read()
    with open(fp, "w") as f:
      f.write(good[:-5])
    with pytest.raises(ValueError):
      drive_report.prune(root)
    os.chmod(fp, 0)
    if not os.access(fp, os.R_OK):  # root reads it anyway
      with pytest.raises(PermissionError):
        drive_report.prune(root)
    os.chmod(fp, 0o600)
    with open(fp) as f:
      assert f.read() == good[:-5] and drive_report.full(later)
    with open(fp, "w") as f:
      f.write(good)
    # nor is a report that can't be read deleted or made again
    real_open, rep_fp = open, storage.path(drive_report.report_file(later))

    def bad_open(p, *a, **k):
      if p == rep_fp:
        raise OSError(5, "EIO")
      return real_open(p, *a, **k)
    drive_report._summary_cache.clear()
    with unittest.mock.patch("builtins.open", bad_open), unittest.mock.patch.object(drive_report, "build_report", side_effect=AssertionError):
      assert drive_report.summary(later) is None and drive_report.prune(root) == 0
      assert drive_report.make_next([{"route": later}], root, lambda: True) is None
    assert drive_report.summary(later)["ring"] == ring and later not in drive_report._read_fails
    assert drive_report.prune(root) == 1 and storage.load_json(drive_report.RINGS_FILE, {}) == {gone: ring, later: ring}
    # stopped part way through a segment when the car turns on
    calls = [0]

    def keep_going():
      calls[0] += 1
      return calls[0] < 3
    assert drive_report.build_report(route, drive_report._seg_dirs(root, route), keep_going) is None
    # a drive still recording waits
    assert drive_report.make_next([{**drives[0], "recording": True}], root, lambda: True) is None

  def _push_qlog(self, path, t0, torque, gas=lambda x: False, secs=60):
    """60 s at 10 Hz with openpilot on: torque(x) and gas(x) x s into the segment."""
    msgs = []
    for w in ("selfdriveState", "carControl"):
      m = messaging.new_message(w)
      m.logMonoTime = int(t0 * 1e9)
      if w == "carControl":
        m.carControl.latActive = True
      else:
        m.selfdriveState.enabled = True
      msgs.append(m.to_bytes())
    for i in range(secs * 10):
      cs = messaging.new_message("carState")
      cs.logMonoTime = int((t0 + i / 10) * 1e9) + 1
      cs.carState.vEgo, cs.carState.steeringTorque, cs.carState.gasPressed = 10.0, float(torque(i / 10)), gas(i / 10)
      cs.carState.steeringPressed = abs(cs.carState.steeringTorque) > 15
      msgs.append(cs.to_bytes())
    os.makedirs(os.path.dirname(path), exist_ok=True)
    with open(path, "wb") as f:
      f.write(zstandard.ZstdCompressor().compress(b"".join(msgs)))

  def test_drive_report_overrides(self):
    root, route = tempfile.mkdtemp(), "0000000d--1234567890"

    def torque(x):
      if x < 8:
        return 22  # a resting hand: pressed for the car, not a push
      if 10 <= x < 10.6:
        return 45  # a bump
      if 20 <= x < 22 or 23 <= x < 25:
        return -40  # one override: the pause is short
      return 35 if 40 <= x < 42 and abs(x - 41) > 0.05 else 0  # one sample lets go
    self._push_qlog(os.path.join(root, f"{route}--0", "qlog.zst"), 100, lambda x: 0)
    self._push_qlog(os.path.join(root, f"{route}--1", "qlog.zst"), 160, torque, lambda x: 50 <= x < 53)
    drives = [{"route": route, "recording": False}]
    rep = drive_report.make_next(drives, root, lambda: True)
    assert [(e["k"], e["seg"], e["s"], e["dur"]) for e in rep["events"]] == [("steer", 1, 20.0, 4.9), ("steer", 1, 40.0, 1.9), ("gas", 1, 50.0, 2.9)]
    assert rep["overrides"] == {"steer": 2, "gas": 1} and rep["bar"] == [[0, 0.0, 2], [1, 0.0, 2]]
    assert rep["times"]["help"] == 10 and rep["times"]["you"] == 0 and abs(sum(rep["times"].values()) - rep["duration_s"]) <= 1
    assert rep["ring"]["help"] == 10 and rep["ring"]["both"] == rep["times"]["steer"] and sum(rep["ring"].values()) == rep["ring"]["both"] + 10
    assert drive_report.summary(route)["ring"] == rep["ring"]
    s = drive_report.summary(route)["strip"]  # 1.2 s a character: helped 80.0-84.9, 100.0-101.9 and 110.0-112.9 s
    assert len(s) == 100 and set(s) == {"2", "3"} and [i for i, c in enumerate(s) if c == "3"] == [*range(66, 71), 83, 84, *range(91, 95)]
    assert drive_report.strip({"duration_s": 60}) == "" and drive_report.strip({"bar": []}) == ""  # no timeline: no bar
    # a report from before the timeline: only the new parts are added, the rest and the route map stay, and nothing is announced again
    fp = drive_report.report_file(route)
    old = {**{k: v for k, v in rep.items() if k not in drive_report.TIMELINE_KEYS}, "miles": 99, "path": [[0, 1.0, 43.0, -88.0, 2, 20]]}
    storage.save_json(fp, old)
    drive_report._complete.discard(route)
    assert drive_report.make_next(drives, root, lambda: True) is None
    assert drive_report.full(route) == {**old, **{k: rep[k] for k in drive_report.TIMELINE_KEYS}}
    # its first minute was deleted since: no half timeline, the old report stays as it was
    storage.save_json(fp, old)
    drive_report._complete.discard(route)
    os.unlink(os.path.join(root, f"{route}--0", "qlog.zst"))
    assert drive_report.make_next(drives, root, lambda: True) is None
    assert drive_report.full(route) == {**old, "bar": [], "ring": None}
    # the same for a report that has its timeline but not the ring's split: the timeline stays
    old = {**{k: v for k, v in rep.items() if k != "ring"}, "miles": 99}
    storage.save_json(fp, old)
    drive_report._complete.discard(route)
    assert drive_report.make_next(drives, root, lambda: True) is None
    assert drive_report.full(route) == {**old, "ring": None}

  def test_drive_report_ring(self):
    # (steering, cruise, MADS, m/s) -> ring part
    for lat, cruise, mads, v, part in ((True, True, True, 10, "both"), (True, True, False, 10, "both"), (True, False, True, 10, "steer"),
                                       (False, True, True, 0, "stop"), (False, False, True, 0, "stop"), (False, True, False, 10, "cruise"),
                                       (False, False, True, 10, "you"), (False, False, False, 10, "you"), (False, False, False, 0, "you")):
      b = drive_report._Builder()
      b.lat_active, b.enabled, b.mads = lat, cruise, mads
      for i in range(101):
        cs = messaging.new_message("carState").carState
        cs.vEgo = float(v)
        b.car_state(i / 10, cs)
      assert {k: x for k, x in b.timeline()["ring"].items() if x} == {part: 10}, (lat, cruise, mads, v)

  def test_drive_report_route_map(self):
    root = tempfile.mkdtemp()
    route = "0000000c--1234567890"
    for seg in (0, 1):
      msgs = []
      for i in range(300):  # 30 s at 10 Hz, heading north at 10 m/s, GPS once a second
        t = 100 + seg * 30 + i / 10
        cs = messaging.new_message("carState")
        cs.logMonoTime = int(t * 1e9)
        cs.carState.vEgo = 10.0
        msgs.append(cs.to_bytes())
        if i == 150 and seg == 1:  # openpilot starts steering half way through segment 1
          cc = messaging.new_message("carControl")
          cc.logMonoTime = int(t * 1e9) + 1
          cc.carControl.latActive = True
          msgs.append(cc.to_bytes())
        if i % 10 == 5:
          g = messaging.new_message("gpsLocationExternal")
          g.logMonoTime = int(t * 1e9) + 2
          g.gpsLocationExternal.hasFix, g.gpsLocationExternal.speed = True, 10.0
          g.gpsLocationExternal.latitude, g.gpsLocationExternal.longitude = 43.0 + (t - 100) * 10 / 111320, -88.0
          msgs.append(g.to_bytes())
      os.makedirs(os.path.join(root, f"{route}--{seg}"))
      with open(os.path.join(root, f"{route}--{seg}", "qlog.zst"), "wb") as f:
        f.write(zstandard.ZstdCompressor().compress(b"".join(msgs)))
    drives = [{"route": route, "recording": False, "start": 1000.0, "end": 1060.0}]
    rep = drive_report.make_next(drives, root, lambda: True)
    p = rep["path"]
    assert all(abs(b[2] - a[2]) * 111320 >= 29 or a[4] != b[4] for a, b in itertools.pairwise(p))  # a point every 30 m or on a change
    assert 15 <= len(p) <= 22 and p[0][:2] == [0, 0.5] and {x[0] for x in p} == {0, 1}
    assert [x[4] for x in p if x[0] == 1 and x[1] < 15] == [0] * len([x for x in p if x[0] == 1 and x[1] < 15]) and p[-1][4] == 2 and p[-1][5] == 22
    # made before the route map: the path is added once, without a second "report ready"
    old = {k: v for k, v in rep.items() if k != "path"}
    storage.save_json(drive_report.report_file(route), old)
    drive_report._complete.discard(route)
    assert drive_report.make_next(drives, root, lambda: True) is None
    again = drive_report.full(route)
    assert again["path"] == p and again["miles"] == rep["miles"]
    assert drive_report.make_next(drives, root, lambda: True) is None and drive_report.full(route) == again
    # the view fits the whole path; the report request leaves the path out
    v = drive_data.map_view(p)
    assert abs(v["lat"] - (p[0][2] + p[-1][2]) / 2) < 1e-4 and abs(v["lng"] + 88.0) < 1e-6 and 14 <= v["zoom"] <= 16
    assert drive_data.map_view([]) is None
    # map tiles: fetched by the C4 with the token, kept, limited; never without a token or for a bad tile
    from unittest import mock
    sw.params = Params()
    sw._tile_cache.clear()
    sw._tile_times.clear()
    fake = mock.Mock(status_code=200, content=b"\x89PNG fake")
    with mock.patch.object(sw, "mapbox_token", return_value=""), mock.patch("requests.get", return_value=fake) as g:
      assert sw.map_tile("dark", 3, 1, 2) is None and not g.called
    with mock.patch.object(sw, "mapbox_token", return_value="pk.test"), mock.patch("requests.get", return_value=fake) as g:
      assert sw.map_tile("dark", 3, 1, 2) == fake.content and sw.map_tile("dark", 3, 1, 2) == fake.content and g.call_count == 1
      assert g.call_args[0][0].endswith("/styles/v1/mapbox/dark-v11/tiles/512/3/1/2@2x") and g.call_args[1]["params"]["access_token"] == "pk.test"
      assert sw.map_tile("blue", 3, 1, 2) is None and sw.map_tile("dark", 3, 8, 2) is None and sw.map_tile("dark", 19, 0, 0) is None
      with mock.patch.object(sw, "TILE_LIMIT", 2):
        assert sw.map_tile("light", 3, 1, 2) is not None and sw.map_tile("light", 3, 1, 3) is None and g.call_count == 2  # over the limit
    with mock.patch.object(sw, "mapbox_token", return_value="pk.test"), mock.patch("requests.get", return_value=mock.Mock(status_code=200, content=b"<html>")):
      sw._tile_times.clear()
      assert sw.map_tile("dark", 4, 1, 2) is None  # not a picture
    # the deleter removed the drive: its report goes
    import shutil
    for seg in (0, 1):
      shutil.rmtree(os.path.join(root, f"{route}--{seg}"))
    os.makedirs(os.path.join(root, "0000000d--1234567890--0"))
    assert drive_report.prune(root) >= 1 and drive_report.full(route) is None

  # ---- push ----
  def test_rfc8291_vector(self):
    from cryptography.hazmat.primitives.asymmetric import ec
    asp = ec.derive_private_key(int.from_bytes(push.unb64u("yfWPiYE-n46HLnH0KqZOF1fJJU3MYrct3AELtAQ-oRw"), "big"), ec.SECP256R1())
    body = push.encrypt(b"When I grow up, I want to be a watermelon",
                        push.unb64u("BCVxsr7N_eNgVRqvHtD0zTZsEc6-VV-JvLexhqUzORcxaOzi6-AYWXvTBHm4bjyPjs7Vd8pZGH6SRpkNtoIAiw4"),
                        push.unb64u("BTBZMqHH6r4Tts7J_aSIgg"), as_private=asp, salt=push.unb64u("DGv6ra1nlYgDCS1FRnbzlw"))
    expected = ("DGv6ra1nlYgDCS1FRnbzlwAAEABBBP4z9KsN6nGRTbVYI_c7VJSPQTBtkgcy27mlmlMoZIIgDll6e3vCYLocInmYWAmS6TlzAC8wEqKK6PBru3jl7A_" +
                "yl95bQpu6cVPTpK4Mqgkf1CXztLVBSt2Ks3oZwbuwXPXLWyouBWLVWGNWQexSgSxsj_Qulcy4a-fN")  # RFC 8291 appendix A
    assert push.b64u(body) == expected

  def test_vapid_signature(self):
    from cryptography.hazmat.primitives import hashes
    from cryptography.hazmat.primitives.asymmetric import ec
    from cryptography.hazmat.primitives.asymmetric.utils import encode_dss_signature
    p = sw.PUSH
    hdr = push.vapid_header(p._key(), "https://web.push.apple.com/abc", "https://comma4.duckdns.org")
    t, k = hdr.removeprefix("vapid t=").split(", k=")
    assert k == p.public_key()
    head, claims, sig = t.split(".")
    c = json.loads(push.unb64u(claims))
    assert c["aud"] == "https://web.push.apple.com" and c["sub"] == "https://comma4.duckdns.org" and c["exp"] > time.time()  # noqa: TID251
    raw = push.unb64u(sig)
    pub = ec.EllipticCurvePublicKey.from_encoded_point(ec.SECP256R1(), push.unb64u(k))
    pub.verify(encode_dss_signature(int.from_bytes(raw[:32], "big"), int.from_bytes(raw[32:], "big")), f"{head}.{claims}".encode(), ec.ECDSA(hashes.SHA256()))
    assert push.Push().public_key() == k  # key kept on disk

  def _phone(self):
    from cryptography.hazmat.primitives.asymmetric import ec
    ua = ec.generate_private_key(ec.SECP256R1())
    return {"endpoint": "https://web.push.apple.com/QX", "keys": {"p256dh": push.b64u(push._pub_bytes(ua)), "auth": push.b64u(os.urandom(16))}}

  def test_push_subscribe_and_send(self, monkeypatch):
    sent = []

    class R:
      def __init__(self, code):
        self.status_code, self.ok, self.text = code, code < 300, ""
    codes = [201]
    import requests
    monkeypatch.setattr(requests, "post", lambda url, data, timeout, headers: (sent.append((url, headers)), R(codes[0]))[1])
    sub = self._phone()
    assert not sw.push_action({"action": "subscribe", "sub": {"endpoint": "http://x", "keys": sub["keys"]}}, "")[0]
    assert not sw.push_action({"action": "subscribe", "sub": {"endpoint": "https://evil.example.com/x", "keys": sub["keys"]}}, "")[0]
    assert sw.push_action({"action": "subscribe", "sub": sub, "events": ["update", "bogus"]}, "https://comma4.duckdns.org")[0]
    assert sw.push_action({"action": "get", "endpoint": sub["endpoint"]}, "")[2]["sub"] == {"events": ["update"]}
    assert sw.push_action({"action": "test", "endpoint": sub["endpoint"]}, "")[0]
    assert sent[-1][1]["Content-Encoding"] == "aes128gcm" and sent[-1][1]["Authorization"].startswith("vapid t=")
    assert sw.PUSH.send("report", "x", "y") == 0  # not subscribed to reports
    assert sw.PUSH.send("update", "Update ready", "y", url="/#/p/software") == 1
    # the phone's worker reports what it saw; kept short
    for i in range(35):
      assert sw.push_action({"action": "trace", "ev": "click", "hash": f"#/r/{i}" + "x" * 200}, "")[0]
    assert len(sw.PUSH_TRACE) == 30 and sw.PUSH_TRACE[-1]["hash"].startswith("#/r/34") and len(sw.PUSH_TRACE[-1]["hash"]) == 100
    codes[0] = 410  # phone gone
    assert sw.PUSH.send("update", "x", "y") == 0 and not sw.PUSH.has_subs()

  def test_push_is_declarative(self, monkeypatch):
    # iOS shows it and opens navigate on a tap itself (no worker, no dropped taps); sw.js still gets title/body/url
    d = json.loads(push.push_payload("Update ready", "b", "/#/p/software", "update", "https://comma4.duckdns.org/"))
    assert d["web_push"] == 8030
    assert d["notification"] == {"title": "Update ready", "body": "b", "navigate": "https://comma4.duckdns.org/#/p/software", "tag": "update"}
    assert "mutable" not in d["notification"] and d["url"] == "/#/p/software" and d["tag"] == "update"
    assert "web_push" not in json.loads(push.push_payload("t", "b", "/", "c4", ""))  # no https origin: no absolute link to give
    assert "web_push" not in json.loads(push.push_payload("t", "b", "https://evil.example.com/", "c4", "https://comma4.duckdns.org"))
    seen = []
    import requests
    monkeypatch.setattr(push, "encrypt", lambda payload, *a, **k: seen.append(json.loads(payload)) or b"x")
    monkeypatch.setattr(requests, "post", lambda url, data, timeout, headers: type("R", (), {"status_code": 201, "ok": True, "text": ""})())
    assert sw.push_action({"action": "subscribe", "sub": self._phone(), "events": ["update"]}, "https://comma4.duckdns.org")[0]
    assert sw.PUSH.send("update", "Update ready", "y", url="/#/p/software") == 1
    assert seen[-1]["notification"]["navigate"] == "https://comma4.duckdns.org/#/p/software"

  def test_notifier_once(self, monkeypatch):
    calls = []
    monkeypatch.setattr(sw.PUSH, "send", lambda ev, title, body, **kw: calls.append((ev, title)) or 1)
    n = sw.NOTIFIER
    desc = "0.11.3 / develop / abc1234 / 2026-12-06"
    procs = [{"name": "navd", "should": True, "running": False}, {"name": "ui", "should": True, "running": True}]
    assert n.check(desc, procs, {"thermal": "green", "storage_free": 50}, now=0.0) == ["update"]
    assert n.check(desc, procs, {"thermal": "green", "storage_free": 50}, now=30.0) == []  # navd not down long enough yet
    assert n.check(desc, procs, {"thermal": "red", "temp": 90, "storage_free": 5}, now=61.0) == ["proc:navd", "thermal", "storage"]
    assert n.check(desc, procs, {"thermal": "red", "temp": 90, "storage_free": 5}, now=120.0) == []
    assert sw.Notifier(sw.PUSH).check(desc, None, None) == []  # update remembered across restarts
    assert not n.report_ready({"route": "r", "end": time.time() - 7 * 3600})  # noqa: TID251 - old drive: no buzz
    assert n.report_ready({"route": "r", "end": time.time(), "miles": 3.2, "engaged_pct": 80, "disengagements": [{}], "hard_brakes": []})  # noqa: TID251
    assert calls[-1] == ("report", "Drive report")

  def test_notes_unread_until_opened(self, monkeypatch):
    notes, clock = push.Notes(), [1000.0]
    monkeypatch.setattr(push.time, "time", lambda: clock[0])
    notes._notes = []
    notes.add("Update ready", "x", "/#/p/software", "update")
    notes.add("Drive report", "3.6 mi", "/#/r/a", "report-a")
    clock[0] += 20
    n = notes.newest()
    assert (n["title"], n["url"], n["age"], n["read"], n["fresh"]) == ("Drive report", "#/r/a", 20, False, 2)
    clock[0] += push.Notes.FRESH_S
    assert notes.newest()["fresh"] == 0
    clock[0] -= push.Notes.FRESH_S
    assert [x["title"] for x in push.Notes().all()] == ["Drive report", "Update ready"]  # kept over a restart
    assert notes.read("#/r/a") and not notes.read("#/r/a") and notes.newest() is None  # an older unread one isn't pushed forward
    assert [x["read"] for x in notes.all()] == [True, False] and notes.read(notes.all()[1]["id"]) and all(x["read"] for x in notes.all())
    notes.add("Update ready", "newer", "/#/p/software", "update")
    notes.add("Update ready", "newest", "/#/p/software", "update")
    assert [x["read"] for x in notes.all()][:2] == [False, True]  # one per kind
    clock[0] = 500.0  # the C4 started with an old clock
    assert notes.newest() is None
    clock[0] = 1020.0 + push.Notes.SHOW_S
    assert notes.newest() is None
    for i in range(40):
      notes.add("t", "b", "/#/r/x", f"t{i}")
    ids = [x["id"] for x in notes.all()]
    assert len(ids) == push.Notes.KEEP and ids == sorted(set(ids), reverse=True)
    notes.add("C4 shutting down", "b", "/#/d/battery", "shutdown")
    assert notes.read("shutdown", key="tag") and notes.newest() is None
    for bad in ("x", {"a": 1}, [1, {"id": 1}]):
      storage.save_json(push.Notes.FILE, bad)
      assert push.Notes().all() == []

  def test_a_sent_push_is_remembered_and_a_failed_one_is_not(self, monkeypatch):
    import requests
    p, sent = push.Push(), []
    p.notes._notes = []
    monkeypatch.setattr(push, "encrypt", lambda *a: b"x")
    monkeypatch.setattr(push, "vapid_header", lambda *a: "v")
    p._data["subs"] = [{"endpoint": f"https://web.push.apple.com/{i}", "p256dh": "AA", "auth": "AA", "events": ["report"]} for i in range(2)]
    status = [500]
    monkeypatch.setattr(requests, "post", lambda *a, **k: sent.append(a) or type("R", (), {"status_code": status[0], "ok": status[0] < 300, "text": ""})())
    assert p.send("report", "Drive report", "b", url="/#/r/a", tag="t") == 0 and p.notes.newest() is None
    p._backoff.clear()
    status[0] = 201
    assert p.send("report", "Drive report", "b", url="/#/r/a", tag="t") == 2 and len(p.notes.all()) == 1
    monkeypatch.setattr(sw, "PUSH", p)
    assert sw.APP.state()["note"]["url"] == "#/r/a"
    for bad in (None, True, [], {}):
      assert not sw.push_action({"action": "read", "link": bad}, "")[0]
    assert sw.push_action({"action": "read", "link": "#/r/a"}, "")[0] and sw.APP.state()["note"] is None

  def test_every_notification_has_a_page(self):
    import re
    for mod in (push, sw):
      with open(mod.__file__) as f:
        assert not re.findall(r'send\([^\n]*url="/"', f.read())

  def test_report_notification_text(self, monkeypatch):
    bodies = []
    monkeypatch.setattr(sw.PUSH, "send", lambda ev, title, body, **kw: bodies.append(body) or 1)
    rep = {"route": "r", "end": time.time(), "miles": 25.4, "duration_s": 1975, "engaged_pct": 80, "disengagements": [{}]}  # noqa: TID251
    for fuel in ({"gallons": 1.05, "mpg": 24, "start": 48, "end": 40}, {"gallons": 0.01, "mpg": None, "start": 48, "end": 40}, None):
      sw.NOTIFIER.report_ready({**rep, "fuel": fuel})
    sw.NOTIFIER.report_ready({**rep, "duration_s": 3900})  # a report from before the fuel numbers
    sw.NOTIFIER.report_ready({**rep, "ring": {"both": 916, "steer": 91, "cruise": 3, "stop": 467, "help": 42, "you": 79}})
    assert "openpilot 92%" in bodies.pop()  # the ring's number
    assert bodies == ["25.4 mi · 33 min · 24 mpg · fuel 40% · openpilot 80% · 1 disengagement",
                      "25.4 mi · 33 min · fuel 40% · openpilot 80% · 1 disengagement",
                      "25.4 mi · 33 min · openpilot 80% · 1 disengagement",
                      "25.4 mi · 1 h 5 min · openpilot 80% · 1 disengagement"]

  def test_trip_fuel_read_for_the_report(self):
    self.params.put("TripFuel", {"r": {"counts": 15959, "m": 40877, "start": 47.5, "end": 39.5}}, block=True)
    assert sw._trip_fuel("r") == {"miles": 25.4, "gallons": 1.05, "mpg": 24, "start": 48, "end": 40} and sw._trip_fuel("other") is None

  def test_shutdown_notice_pushed_once_then_acked(self, monkeypatch):
    calls = []
    monkeypatch.setattr(sw.PUSH, "send", lambda ev, title, body, **kw: calls.append((ev, title, body, kw.get("urgent"))) or 1)

    class Stop:  # runs the loop `n` times
      def __init__(self, n): self.n = n
      def wait(self, _t):
        self.n -= 1
        return self.n < 0

    # no phone subscribed: acked at once, nothing sent
    monkeypatch.setattr(sw.PUSH, "has_subs", lambda: False)
    self.params.put("ShutdownNotice", {"id": "a", "reason": "parked 24 h"}, block=True)
    sw.shutdown_notice_loop(Stop(1))
    assert calls == [] and self.params.get("ShutdownNoticeSent") == "a"

    monkeypatch.setattr(sw.PUSH, "has_subs", lambda: True)
    self.params.put("ShutdownNotice", {"id": "b", "reason": "car battery 11.9 V (limit 12.0 V)"}, block=True)
    sw.shutdown_notice_loop(Stop(3))  # the same notice is pushed once
    assert calls == [("problem", "C4 shutting down", "Shutting down now: car battery 11.9 V (limit 12.0 V).", True)]  # urgent: even in backoff
    assert self.params.get("ShutdownNoticeSent") == "b" and self.params.get("ShutdownNotice") is None

    monkeypatch.setattr(sw.PUSH, "send", lambda *a, **kw: 0)  # a push that fails still lets the power-off go
    self.params.put("ShutdownNotice", {"id": "c", "reason": "parked 10 min"}, block=True)
    sw.shutdown_notice_loop(Stop(1))
    assert self.params.get("ShutdownNoticeSent") == "c"

  def test_update_installed_push(self, monkeypatch):
    calls = []
    monkeypatch.setattr(sw.PUSH, "send", lambda ev, title, body, **kw: calls.append((ev, title, body)) or 1)
    monkeypatch.setattr(sw.PUSH, "wants", lambda ev: True)
    n = sw.NOTIFIER
    assert not n.installed("aaaa111122223333", "develop")  # the first commit seen is only remembered
    assert not n.installed("aaaa111122223333", "develop")
    assert n.installed("bbbb111122223333", "develop")
    assert calls == [("update", "Update installed", "Now running bbbb111122 (develop).")]
    assert not sw.Notifier(sw.PUSH).installed("bbbb111122223333", "develop")  # remembered across restarts
    monkeypatch.setattr(sw.PUSH, "send", lambda *a, **kw: 0)
    assert not n.installed("cccc111122223333", "develop") and sw.PUSH.state("running") == "bbbb111122223333"  # failed: tried again later
    monkeypatch.setattr(sw.PUSH, "wants", lambda ev: False)  # no phone wants update alerts: remembered, never announced later
    assert not n.installed("dddd111122223333", "develop") and sw.PUSH.state("running") == "dddd111122223333"

  def test_low_tire_told_once_until_filled(self, monkeypatch):
    calls, ok = [], [1]
    monkeypatch.setattr(sw.PUSH, "send", lambda ev, title, body, **kw: calls.append((ev, title, body, kw["url"])) or ok[0])
    n = sw.NOTIFIER
    tires = lambda fr, rr, rl, fl: {"psi": [fr, rr, rl, fl], "t": [1.0] * 4}  # noqa: E731
    assert not n.tires(None) and not n.tires(tires(35.0, 30.0, 31.0, None)) and not calls  # 30.0 is not below 30
    ok[0] = 0
    assert not n.tires(tires(35.0, 29.9, 35.0, 35.0)) and len(calls) == 1  # no phone took it: tried again
    ok[0] = 1
    assert n.tires(tires(35.0, 29.9, 35.0, 35.0))
    assert calls[-1] == ("problem", "Low tire pressure", "Rear right 29.9 psi. Add air when you can.", "/#/x/vehicle")
    # still low, around the limit, asleep, or the app restarted: not again
    for psi in (29.0, 30.4, 29.8, None, 29.7):
      assert not sw.Notifier(sw.PUSH).tires(tires(35.0, psi, 35.0, 35.0))
    assert n.tires(tires(35.0, 29.0, 35.0, 28.0)) and calls[-1][2] == "Rear right 29.0 psi, Front left 28.0 psi. Add air when you can."
    assert not n.tires(tires(35.0, 35.0, 35.0, 28.0))  # one filled
    assert n.tires(tires(35.0, 29.0, 35.0, 28.0)) and len(calls) == 4  # and low again

  def test_low_tire_after_a_rotation(self, monkeypatch):
    calls = []
    monkeypatch.setattr(sw.PUSH, "send", lambda ev, title, body, **kw: calls.append(body) or 1)
    low = {"psi": [35.0, 28.6, 35.0, 35.0], "t": [1.0] * 4}
    sides_open = {"order": ["rear", "front", "front", "rear"]}
    assert sw.NOTIFIER.tires(low, sides_open) and calls == ["One front tire 28.6 psi. Add air when you can."]
    # the same tire gets its name back: not told again, another one is
    named = {"order": ["rear_right", "front_right", "front_left", "rear_left"]}
    assert not sw.NOTIFIER.tires(low, named)
    assert sw.NOTIFIER.tires({"psi": [35.0, 28.6, 28.0, 35.0], "t": [1.0] * 4}, named) and calls[-1].startswith("Front right 28.6 psi, Front left 28.0")

  def test_vehicle_page_follows_a_rotation(self):
    from openpilot.sunnypilot.selfdrive.car import tire_pressure
    from opendbc.car.structs import car
    self.params.put("TirePressures", {"psi": [35.4, 28.6, 31.0, 35.2], "t": [5.0] * 4}, block=True)
    self.params.put("TireRotation", {"order": ["rear", "front_left", "front_right", "rear"]}, block=True)
    self.params.put("CarParamsPersistent", car.CarParams.new_message(carFingerprint="MAZDA_CX5_2022").to_bytes(), block=True)
    t = sw.vehicle_state()["tires"]
    self.params.put("TireRotation", tire_pressure.swap(self.params.get("TireRotation"), "front_left", "front_right"), block=True)  # on the C4
    swapped = sw.vehicle_state()["tires"]
    self.params.remove("TireRotation")
    assert swapped["wheels"]["front_right"]["psi"] == 28.6 and swapped["wheels"]["front_left"]["psi"] == 31.0
    assert t["wheels"]["front_left"]["psi"] == 28.6 and t["unsure"] == ["rear_left", "rear_right"]

  def test_set_tire_side(self):
    act = lambda **kw: sw.vehicle_action({"action": "tire_side", **kw})  # noqa: E731
    self.params.remove("TireRotation")
    assert not act(tire=1, side="left")[0] and self.params.get("TireRotation") is None  # every side known
    self.params.put("TireRotation", {"order": ["rear", "front_left", "front_right", "rear"], "seen": ["a"]}, block=True)
    assert not act()[0] and not act(tire=2, side="left")[0] and not act(tire="1", side="left")[0]
    assert act(tire=4, side="left") == (True, "Tire sides saved")
    assert self.params.get("TireRotation") == {"order": ["rear_right", "front_left", "front_right", "rear_left"], "seen": ["a"]}
    assert not act(tire=4, side="right")[0]
    self.params.remove("TireRotation")

  def test_vehicle_page_tires_only_on_the_car_that_is_read(self):
    from opendbc.car.structs import car
    self.params.put("TirePressures", {"psi": [35.4, 28.6, 31.0, 35.2], "t": [5.0] * 4}, block=True)
    for fp, shown in (("MAZDA_CX5_2022", True), ("MAZDA_CX9_2021", False)):
      self.params.put("CarParamsPersistent", car.CarParams.new_message(carFingerprint=fp).to_bytes(), block=True)
      t = sw.vehicle_state()["tires"]
      assert (t is not None) == shown
      if shown:
        assert t["t"] == 5.0 and t["wheels"]["rear_right"] == {"psi": 28.6, "level": "very_low", "celsius": None} and t["wheels"]["rear_left"]["level"] == "low"

  def test_battery_warning_once_per_parking(self, monkeypatch):
    calls = []
    monkeypatch.setattr(sw.PUSH, "send", lambda ev, title, body, **kw: calls.append((ev, title, body)) or 1)
    n = sw.NOTIFIER
    assert not n.battery(12.2, 3.0, 12.0, False)  # more than 0.15 V above
    assert not n.battery(None, None, 12.0, False) and not n.battery(12.1, 1.0, None, False)  # no parked median / rule off
    assert n.battery(12.15, 1.5, 12.0, False)
    assert calls[-1] == ("problem", "Car battery getting low", "Car battery 12.15 V. The C4 turns off at 12.0 V, in about 1.5 h at this rate.")
    assert not n.battery(12.1, 1.0, 12.0, False)  # once per parking
    assert not n.battery(12.6, None, 12.0, True)  # a drive
    assert n.battery(12.05, 0.5, 12.0, False) and calls[-1][2].endswith("in about 30 min at this rate.")
    n.battery(12.6, None, 12.0, True)
    assert n.battery(12.1, None, 12.0, False) and calls[-1][2].endswith("soon at this rate.")

  def test_battery_log(self):
    b = sw.BatteryLog()
    t0 = 1_800_000_000
    for i in range(15):
      b.add(t0 + i * 60, 13.9, True)
    assert b.recent_median() is None  # driving
    for i in range(15, 15 + 65):  # parked, falling 0.1 V/h, one load dip
      b.add(t0 + i * 60, 11.6 if i == 70 else 12.3 - (i - 15) / 600, False)
      if i == 19:
        assert b.recent_median() is None  # the last 10 minutes still include the drive
    assert abs(b.recent_median() - (12.3 - 59.5 / 600)) < 0.01
    hours = b.hours_to(12.0)  # the trend is the parking only, not the 13.9 V drive before it
    assert hours is not None and abs(hours - (b.recent_median() - 12.0) / 0.1) < 0.25
    assert b.hours_to(13.0) == 0.0
    b.save(0, force=True)
    again = sw.BatteryLog()
    assert again.samples == b.samples
    c = again.chart()
    assert len(c) <= 17 and all(x[0] % 300 == 0 for x in c) and c[0][2] == 1 and c[-1][2] == 0
    b.add(t0 + 49 * 3600, 12.4, False)  # older than 48 h are dropped
    assert b.samples[0][0] >= t0 + 3600
    step = sw.BatteryLog()  # the wall clock steps back: readings "from the future" go, the rest stay in order
    step.samples = []
    for i in range(40):
      step.add(t0 + i * 60, 12.2, False)
    step.add(t0 + 10 * 60, 12.1, False)
    assert [x[0] for x in step.samples] == sorted(x[0] for x in step.samples) and step.samples[-1] == [t0 + 600, 12.1, 0]
    assert step.hours_to(12.0) is None and step.chart()
    flat = sw.BatteryLog()
    flat.samples = []
    for i in range(60):
      flat.add(t0 + i * 60, 12.2, False)
    assert flat.hours_to(12.0) is None  # not falling

  def test_battery_health(self):
    t0 = 1_800_000_000

    def log(drive_min, parked, gap=None, after_ign=False, v0=12.6):  # drive, `parked` falling minutes, then optionally the C4 off `gap` s
      b = sw.BatteryLog()
      b.samples, b.health = [], []
      for i in range(drive_min + 1):
        b.add(t0 + i * 60, 14.0, True, 12.0)
      end = t0 + drive_min * 60
      for i in range(1, parked + 1):
        b.add(end + i * 60, v0 - i / 1000, False, 12.0)
      if gap:
        b.add(end + parked * 60 + gap, 14.0 if after_ign else 12.3, after_ign, 12.0)
      return b, end

    b, end = log(20, 60)  # read once, 25-35 min after the drive, median
    assert b.health == [[end, round(12.6 - 30 / 1000, 3), 20]]
    b.save(0, force=True)
    again = sw.BatteryLog()  # a restart reads it back and never scores the same parking twice
    assert again.health == b.health
    again.add(end + 61 * 60, 12.5, False)
    assert again.health == b.health
    assert log(10, 60)[0].health == []  # too short a drive
    assert log(20, 30)[0].health == []  # the window isn't over yet
    b, end = log(20, 10, gap=3 * 3600, after_ign=True, v0=12.1)  # the C4 turned off 10 min in at the 12.0 V limit: a weak day
    assert b.health == [[end, None, 20]]
    assert log(20, 10, gap=3 * 3600, after_ign=True)[0].health == []  # off at 12.59 V: a restart (install, Power Off), not the battery
    assert log(20, 10, gap=60, after_ign=True)[0].health == []  # drove again: not a parking that counts
    b, end = log(20, 28, gap=3 * 3600)  # off in the middle of the window with too few readings: neither
    assert b.health == []
    started_parked = sw.BatteryLog()
    started_parked.samples, started_parked.health = [], []
    for i in range(60):
      started_parked.add(t0 + i * 60, 12.4, False)
    assert started_parked.health == []
    b, end = log(20, 40)
    b.add(end - 86400, 12.4, False)  # the wall clock steps back a day: health history stays
    assert len(b.health) == 1
    b.add(end + 91 * 86400, 12.4, False)  # 90 days kept
    assert b.health == []

  def test_turns_off_in(self, monkeypatch):
    class P:
      def __init__(self, d):
        self.d = d

      def get(self, k, return_default=False):
        return self.d.get(k)

      def get_bool(self, k):
        return bool(self.d.get(k))
    now = 10_000.0
    monkeypatch.setattr(sw.time, "monotonic", lambda: now)
    set_p = lambda **d: monkeypatch.setattr(sw, "params", P(d))  # noqa: E731
    off_in = lambda hours, parked=True: sw.turns_off_in(hours, parked)  # noqa: E731
    set_p(ParkedSince={"off": now - 3600, "started": True}, MaxTimeOffroad=1440)
    assert off_in(None) == (23 * 3600, "time")
    assert off_in(2.0) == (7200, "voltage")  # the earlier rule wins
    set_p(ParkedSince={"off": now - 60, "started": True}, MaxTimeOffroad=0)
    assert off_in(0.0) == (240, "voltage")  # not in the first 5 min parked
    set_p(ParkedSince={"off": 100.0, "started": False}, MaxTimeOffroad=0)
    monkeypatch.setattr(sw.time, "monotonic", lambda: 1000.0)
    assert off_in(0.0) == (2600, "voltage")  # no drive since boot: not in the first hour
    assert off_in(None) == (None, None)  # both rules off
    set_p(ParkedSince={"off": None, "started": True}, MaxTimeOffroad=1440)
    assert off_in(1.0) == (None, None)  # driving
    set_p(ParkedSince={"off": 100.0, "started": True}, MaxTimeOffroad=1440, DisablePowerDown=True)
    assert off_in(1.0) == (None, None)
    set_p(MaxTimeOffroad=1440)
    assert off_in(1.0) == (None, None)  # hardwared hasn't written it yet
    set_p(ParkedSince={"off": 100.0, "started": True}, MaxTimeOffroad=1440)
    assert off_in(None, parked=False) == (None, None)  # ignition on (startup blocked) or on USB: never shuts down
    set_p(ParkedSince={"off": 100.0, "started": True}, MaxTimeOffroad=-1)
    assert off_in(None) == (100 + 30 * 3600 - 1000, "time")  # negative = the 30 h default, as power_monitoring

  def test_push_backs_off_failing_phone(self, monkeypatch):
    import requests
    posts = []

    class R:
      status_code, ok, text = 500, False, ""
    monkeypatch.setattr(requests, "post", lambda url, data, timeout, headers: (posts.append(url), R())[1])
    sub = self._phone()
    assert sw.push_action({"action": "subscribe", "sub": sub}, "https://comma4.duckdns.org")[0]
    assert sw.PUSH.send("update", "x", "y") == 0 and len(posts) == 1
    assert sw.PUSH.send("update", "x", "y") == 0 and len(posts) == 1  # waiting: not tried again right away
    assert not sw.push_action({"action": "test", "endpoint": sub["endpoint"]}, "")[0] and len(posts) == 2  # a Test always tries
    n, nxt = sw.PUSH._backoff[sub["endpoint"]]
    assert n == 2 and nxt - sw.time.monotonic() > 50
    assert sw.PUSH.send("problem", "x", "y", urgent=True) == 0 and len(posts) == 3  # the shutdown notice: tried even while waiting
    ok = {**self._phone(), "endpoint": "https://web.push.apple.com/OK"}  # a working phone subscribed after the failing one
    assert sw.push_action({"action": "subscribe", "sub": ok}, "https://comma4.duckdns.org")[0]
    sw.PUSH.send("problem", "x", "y", urgent=True)
    assert posts[-2:] == [ok["endpoint"], sub["endpoint"]]  # it goes first: a slow failing phone can't use up hardwared's wait

  def test_notifier_retries_failed_sends(self, monkeypatch):
    ok = [0]
    monkeypatch.setattr(sw.PUSH, "send", lambda ev, title, body, **kw: ok[0])
    n = sw.Notifier(sw.PUSH)
    down = [{"name": "navd", "should": True, "running": False}]
    assert n.check("v1 / b / c / d", down, None, now=0.0) == []
    assert n.check("v1 / b / c / d", down, None, now=61.0) == []  # offline: nothing taken
    ok[0] = 1
    assert n.check("v1 / b / c / d", down, None, now=91.0) == ["update", "proc:navd"]  # tried again
    up = [{"name": "navd", "should": True, "running": True}]
    n.check(None, up, None, now=100.0)
    n.check(None, down, None, now=110.0)
    assert n.check(None, down, None, now=171.0) == ["proc:navd"]  # failed again after recovering: alerts again

  # ---- HTTP ----
  def test_http(self):
    srv = ThreadingHTTPServer(("127.0.0.1", 0), sw.Handler)
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    base = f"http://127.0.0.1:{srv.server_address[1]}"

    def req(path, body=None, app=True):
      h = {"Content-Type": "application/json", "X-C4": "1"} if body is not None else ({"X-C4": "1"} if app else {})
      r = urllib.request.Request(base + path, data=json.dumps(body).encode() if body is not None else None, headers=h)
      try:
        with urllib.request.urlopen(r) as resp:
          raw = resp.read()
          return resp.status, (json.loads(raw) if raw.startswith(b"{") else raw)
      except urllib.error.HTTPError as e:
        return e.code, json.loads(e.read() or b"{}")
    try:
      assert req("/api/backup", app=False)[0] == 403  # the logins only go to the app, not a plain link
      code, data = req("/api/backup")
      assert code == 200 and data["format"] == "c4-settings-backup"
      data["params"]["GithubSshKeys"] = {"type": "STRING", "value": "ssh-ed25519 " + "A" * 30000}  # bigger than the 16 KB limit for other calls
      code, r = req("/api/backup", {"action": "restore", "backup": data})
      assert code == 200 and r["ok"], r
      assert req("/api/backup?status=1")[1]["undo"]
      assert req("/api/history")[0] == 200
      assert req("/api/set", {"key": "MazdaTjaButton", "value": "x" * 20000})[0] == 400  # other endpoints keep the 16 KB limit
      assert req("/api/report?route=00000001--abcdef1234")[0] == 404
      assert req("/api/report?route=../../etc")[0] == 404
      assert len(req("/api/push")[1]["key"]) > 80
      sw.BATTERY = sw.BatteryLog()
      for i in range(12):
        sw.BATTERY.add(1_000_000 + i * 60, 12.2, False)
      code, b = req("/api/battery")
      assert code == 200 and b["samples"][0][1] == 12.2 and (b["limit"] is None or b["limit"] >= 11.8)
      assert b["rest"] == 12.2 and b["health"] == [] and "off_in" in b and "off_by" in b
      sw.BATTERY = None
      code, body = req("/sw.js")
      assert code == 200 and b"showNotification" in body
    finally:
      srv.shutdown()
      srv.server_close()
