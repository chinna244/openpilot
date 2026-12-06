"""Backup/restore, settings history, drive reports and push notifications of the phone app."""
import json
import os
import tempfile
import threading
import time
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer

import zstandard

import openpilot.cereal.messaging as messaging
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
import openpilot.system.settings_web.settings_web as sw
from openpilot.system.settings_web import backup, drive_report, push, storage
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
    rep = drive_report.make_next(drives, root, lambda: True)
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
    # stopped part way through a segment when the car turns on
    calls = [0]

    def keep_going():
      calls[0] += 1
      return calls[0] < 3
    assert drive_report.build_report(route, drive_report._seg_dirs(root, route), keep_going) is None
    # a drive still recording waits
    assert drive_report.make_next([{**drives[0], "recording": True}], root, lambda: True) is None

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
    codes[0] = 410  # phone gone
    assert sw.PUSH.send("update", "x", "y") == 0 and not sw.PUSH.has_subs()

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
      code, body = req("/sw.js")
      assert code == 200 and b"showNotification" in body
    finally:
      srv.shutdown()
      srv.server_close()
