"""Tests for the helper that makes ap0, and for the phone app's bridge on networkd. The hotspot itself: system/tests/test_networkd.py"""
import struct
import threading
import time

import pytest

from openpilot.common.parameterized import parameterized
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.ui.mici.layouts.settings.network import phone_bridge
from openpilot.system import networkd
from openpilot.system.tests.test_networkd import HOME_IP, LAN, OWN, home, on_home, world  # noqa: F401
from openpilot.system.ui.lib import wifi_ap_iface
from openpilot.system.ui.lib.wifi_manager import NO_STATE, networkd_state


class TestApIfaceHelper(OpenpilotTestCase):
  def test_new_interface_payload(self):
    attrs = wifi_ap_iface.parse_attrs(wifi_ap_iface.new_interface_payload(7, "ap0"))
    assert struct.unpack("I", attrs[wifi_ap_iface.NL80211_ATTR_IFINDEX])[0] == 7
    assert attrs[wifi_ap_iface.NL80211_ATTR_IFNAME] == b"ap0\0"
    assert struct.unpack("I", attrs[wifi_ap_iface.NL80211_ATTR_IFTYPE])[0] == wifi_ap_iface.NL80211_IFTYPE_AP

  def test_ap_mac_unique_and_local(self):
    station = "00:03:7f:12:34:56"
    macs = {wifi_ap_iface.ap_mac(station, n) for n in ("ap0", "ap1")}
    assert len(macs) == 2 and station not in macs
    assert all(int(m.split(":")[0], 16) & 0x02 for m in macs)

  @parameterized.expand([(["x"],), (["x", "add", "wlan0"],), (["x", "rm", "ap0"],)])
  def test_usage(self, argv):
    assert wifi_ap_iface.main(argv) == 2

  def test_never_deletes_station(self, mocker):
    sock = mocker.patch.object(wifi_ap_iface.socket, "socket")
    wifi_ap_iface.del_ap("wlan0")
    sock.assert_not_called()

  def test_networkd_finds_it(self):
    assert networkd.AP_HELPER.samefile(wifi_ap_iface.__file__)


@pytest.fixture
def bridge(home):  # noqa: F811
  wm = phone_bridge.BridgeWifiManager()
  wm._tethering_ssid = OWN
  wm.set_ipv4_forward(True)
  home.step(1, (home.wm, wm))
  assert wm.ready.is_set()
  return wm


def pump(world, wm, done, timeout=10.):  # noqa: F811
  end = time.monotonic() + timeout
  while not done():
    assert time.monotonic() < end
    world.step(0.25, (world.wm, wm))
    time.sleep(0.005)


class TestPhoneBridge:
  def test_hotspot_shows_on_both(self, home, bridge):  # noqa: F811
    phone_bridge.apply_request(bridge, {"op": "tethering", "value": True})
    assert not phone_bridge.status(bridge)["active"]  # it's only starting
    home.step(2, (home.wm, bridge))
    assert phone_bridge.status(bridge) == {"active": True, "band": "bg", "password": "swagswagcomma", "ssid": OWN, "metered": 0, "on_station": False}
    assert home.wm.is_tethering_active() and on_home(home)
    home.wm.set_tethering_active(False)  # on the C4
    home.step(1, (home.wm, bridge))
    assert not phone_bridge.status(bridge)["active"]

  def test_metered(self, home, bridge):  # noqa: F811
    phone_bridge.apply_request(bridge, {"op": "metered", "value": 1})
    home.step(1, (bridge,))
    assert phone_bridge.status(bridge)["metered"] == 1

  def test_scan(self, home, bridge, monkeypatch):  # noqa: F811
    monkeypatch.setattr(phone_bridge, "POLL_S", 0.01)
    wpa, ess = "[WPA2-PSK-CCMP]", "[ESS]"
    home.visible = [("home", -90, wpa + ess), ("home", -52, wpa + "[WPA2-SAE-CCMP]" + ess), ("cafe", -58, ess), ("office", -60, "[WPA2-EAP-CCMP]" + ess),
                    ("new", -60, "[WPA2-SAE-CCMP]" + ess), ("old", -60, "[WEP]" + ess),
                    (OWN, -20, wpa + ess), ("a:b\\\\c", -80, wpa + ess), ("", -50, wpa + ess)]
    picker = phone_bridge.WifiPicker(bridge)
    before = len(home.scans)
    home.wm.set_active(False)  # the C4's page is closed
    home.step(20, (home.wm, bridge))
    assert len(home.scans) == before
    assert picker.request({"op": "scan"})

    def step():  # the driver has the results a moment after networkd asks
      if len(home.scans) > before:
        home.supplicants["wlan0"].peer = home.daemon.ctrl.sock.getsockname()
        home.supplicants["wlan0"].event("CTRL-EVENT-SCAN-RESULTS ")
      return not picker.scanning
    pump(home, bridge, step)
    assert not picker.scan_failed
    assert picker.state()["nets"] == [{"ssid": "home", "signal": 80, "secure": True, "saved": True},
                                      {"ssid": "cafe", "signal": 70, "secure": False, "saved": False},
                                      {"ssid": "a:b\\c", "signal": 33, "secure": True, "saved": False}]
    home.step(1, (bridge,))
    scans = len(home.scans)
    home.step(20, (home.wm, bridge))
    assert len(home.scans) == scans  # and it stops

  def test_join(self, home, bridge):  # noqa: F811
    home.aps["phone"] = (LAN, "phonepassword")
    home.wm.set_tethering_active(True)
    home.step(2, (home.wm, bridge))
    picker = phone_bridge.WifiPicker(bridge, poll=0.01)
    home.supplicants["wlan0"].peer = home.daemon.ctrl.sock.getsockname()
    for password, state, on in (("wrong password", "failed", "home"), ("phonepassword", "joined", "phone")):
      assert picker.request({"op": "join", "value": {"ssid": "phone", "password": password}})
      pump(home, bridge, lambda: picker.join["state"] != "joining" and not picker._busy.locked())
      assert picker.join["state"] == state and home.client == on and bridge.connected_ssid == on
      assert bridge.is_connection_saved("phone") == (state == "joined") and home.hotspot_on("ap0")

  def test_join_out_of_range(self, home, bridge):  # noqa: F811
    picker = phone_bridge.WifiPicker(bridge, poll=0.01)
    assert picker.request({"op": "join", "value": {"ssid": "gone", "password": "some password"}})
    pump(home, bridge, lambda: picker.join["state"] != "joining")
    assert picker.join["state"] == "failed" and on_home(home) and not bridge.is_connection_saved("gone")

  def test_without_networkd(self, home, bridge):  # noqa: F811
    home.wm.set_tethering_active(True)
    home.step(2, (home.wm, bridge))
    home.daemon.server.close()
    networkd.SOCKET.unlink()
    for sock in home.daemon.clients:
      sock.close()
    home.daemon.clients.clear()
    bridge.process_callbacks()
    assert not phone_bridge.status(bridge)["active"] and bridge.connected_ssid is None
    assert networkd_state() == NO_STATE

  def test_networkd_state(self, home):  # noqa: F811
    home.wm.set_tethering_active(True)
    on_home(home)
    got: list[dict] = []
    reader = threading.Thread(target=lambda: got.append(networkd_state()))
    reader.start()
    pump(home, home.wm, lambda: got)
    reader.join()
    assert got[0]["ssid"] == "home" and got[0]["ip"] == HOME_IP and got[0]["connected"] and got[0]["hotspot_up"] and not got[0]["on_station"]
