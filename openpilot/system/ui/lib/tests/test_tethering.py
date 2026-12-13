"""Tests for the hotspot running next to the Wi-Fi client (ap0) and its fallback to wlan0."""
import queue
import struct
from types import SimpleNamespace

from jeepney.low_level import MessageType

from openpilot.common.parameterized import parameterized
from openpilot.common.test import Mocker, OpenpilotTestCase
from openpilot.system.ui.lib import wifi_ap_iface
from openpilot.system.ui.lib.wifi_manager import WifiManager, WifiState, ConnectStatus, ap_channel

STATION_DEV = "/org/freedesktop/NetworkManager/Devices/3"
HOTSPOT = "/org/freedesktop/NetworkManager/Settings/10"
HOME = "/org/freedesktop/NetworkManager/Settings/1"


def reply(body, error=False):
  return SimpleNamespace(header=SimpleNamespace(message_type=MessageType.error if error else MessageType.method_return), body=body)


def _make_wm(mocker: Mocker):
  mocker.patch.object(WifiManager, '_initialize')
  wm = WifiManager.__new__(WifiManager)
  wm._exit = True
  wm._wifi_device = STATION_DEV
  wm._router_main = mocker.MagicMock()
  wm._nm = mocker.MagicMock()
  wm._tethering_ssid = "weedle-ff7d"
  wm._tethering_band = 'bg'
  wm._tethering_mode = None
  wm._tethering_gen = 0
  wm._ap_channel_plan = None
  wm._tethering_password = "secret123"
  wm._connections = {"weedle-ff7d": HOTSPOT, "Home": HOME}
  wm._wifi_state = WifiState(ssid="Home", status=ConnectStatus.CONNECTED)
  wm._user_epoch = 0
  wm._ipv4_forward = True  # no sysctl timer in tests
  wm._requests = queue.Queue()
  return wm


def run_request(wm):
  wm._requests.get_nowait()()


class TestApChannel(OpenpilotTestCase):
  @parameterized.expand([
    ('a', 5785, ('a', 157)),   # home on 5 GHz ch157: 5 GHz hotspot shares it (tested on the C4)
    ('a', 5180, ('a', 36)),
    ('a', 2437, ('a', 36)),    # home on 2.4: 5 GHz hotspot on its own band
    ('a', 5500, ('bg', 6)),    # home on a radar channel: can't share it, use 2.4 GHz
    ('a', None, ('a', 36)),
    ('bg', 2437, ('bg', 6)),   # home on 2.4 ch6: shares it
    ('bg', 2412, ('bg', 1)),
    ('bg', 2467, ('bg', 6)),   # ch12 is not a US AP channel
    ('bg', 5785, ('bg', 6)),   # home on 5 GHz + 2.4 hotspot (tested on the C4)
    ('bg', None, ('bg', 6)),
  ])
  def test_channel(self, band, mhz, expected):
    assert ap_channel(band, mhz) == expected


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


class TestStationConnectionFilter(OpenpilotTestCase):
  def test_skips_hotspot_on_ap_device(self, mocker):
    wm = _make_wm(mocker)
    mocker.patch.object(wm, '_get_active_connections', return_value=["/ac/hotspot", "/ac/home"])
    wm._router_main.send_and_get_reply.side_effect = [
      reply([{'Type': ('s', '802-11-wireless'), 'Connection': ('o', HOTSPOT), 'Devices': ('ao', ["/dev/ap0"])}]),
      reply([{'Type': ('s', '802-11-wireless'), 'Connection': ('o', HOME), 'Devices': ('ao', [STATION_DEV])}]),
    ]
    assert wm._get_active_wifi_connection()[0] == HOME


class TestRefreshTethering(OpenpilotTestCase):
  def _refresh(self, mocker, wm, active: dict, ap_conns: list):
    mocker.patch.object(wm, '_get_active_connections', return_value=list(active))
    mocker.patch.object(wm, '_ap_active_connections', return_value=ap_conns)
    deactivated = []

    def send(msg):
      if getattr(msg, 'body', None) and isinstance(msg.body, tuple) and len(msg.body) == 1 and msg.body[0] in active:
        deactivated.append(msg.body[0])
        return reply(None)
      return reply([active[send.order.pop(0)]])
    send.order = list(active)
    wm._router_main.send_and_get_reply.side_effect = send
    mocker.patch('openpilot.system.ui.lib.wifi_manager.new_method_call', side_effect=lambda addr, method, sig=None, body=(): SimpleNamespace(body=body))
    wm._refresh_tethering()
    return deactivated

  def test_concurrent(self, mocker):
    wm = _make_wm(mocker)
    self._refresh(mocker, wm, {
      "/ac/1": {'Type': ('s', '802-11-wireless'), 'Connection': ('o', HOME), 'Devices': ('ao', [STATION_DEV])},
      "/ac/2": {'Type': ('s', '802-11-wireless'), 'Connection': ('o', HOTSPOT), 'Devices': ('ao', ["/dev/ap0"])},
    }, ["/ac/2"])
    assert wm._tethering_mode == "concurrent"
    assert wm.is_tethering_active()

  def test_fallback_on_wlan0(self, mocker):
    wm = _make_wm(mocker)
    self._refresh(mocker, wm, {"/ac/2": {'Type': ('s', '802-11-wireless'), 'Connection': ('o', HOTSPOT), 'Devices': ('ao', [STATION_DEV])}}, [])
    assert wm._tethering_mode == "wlan0"

  def test_off(self, mocker):
    wm = _make_wm(mocker)
    wm._tethering_mode = "concurrent"
    self._refresh(mocker, wm, {"/ac/1": {'Type': ('s', '802-11-wireless'), 'Connection': ('o', HOME), 'Devices': ('ao', [STATION_DEV])}}, [])
    assert wm._tethering_mode is None
    assert not wm.is_tethering_active()

  def test_drops_home_network_on_ap_iface(self, mocker):
    wm = _make_wm(mocker)
    dropped = self._refresh(mocker, wm, {"/ac/9": {'Type': ('s', '802-11-wireless'), 'Connection': ('o', HOME), 'Devices': ('ao', ["/dev/ap0"])}}, ["/ac/9"])
    assert dropped == ["/ac/9"]


class TestSetTetheringActive(OpenpilotTestCase):
  def test_concurrent_keeps_client_state(self, mocker):
    wm = _make_wm(mocker)
    mocker.patch.object(wm, '_start_concurrent_tethering', return_value=True)
    activate = mocker.patch.object(wm, 'activate_connection')
    wm.set_tethering_active(True)
    run_request(wm)
    activate.assert_not_called()
    assert wm._wifi_state == WifiState(ssid="Home", status=ConnectStatus.CONNECTED)
    assert wm._user_epoch == 0

  def test_falls_back_to_wlan0(self, mocker):
    wm = _make_wm(mocker)
    mocker.patch.object(wm, '_start_concurrent_tethering', return_value=False)
    stop = mocker.patch.object(wm, '_stop_concurrent_tethering')
    activate = mocker.patch.object(wm, 'activate_connection')
    wm.set_tethering_active(True)
    run_request(wm)
    stop.assert_called_once()
    activate.assert_called_once_with("weedle-ff7d", block=True)

  def test_keep_station_stays_on_home_wifi(self, mocker):
    # boot restore: a failed concurrent start must not take wlan0 off home Wi-Fi
    wm = _make_wm(mocker)
    mocker.patch.object(wm, '_start_concurrent_tethering', return_value=False)
    mocker.patch.object(wm, '_stop_concurrent_tethering')
    activate = mocker.patch.object(wm, 'activate_connection')
    wm.set_tethering_active(True, keep_station=True)
    run_request(wm)
    activate.assert_not_called()
    # no Wi-Fi around: the wlan0 hotspot is still used
    wm._wifi_state = WifiState(ssid=None, status=ConnectStatus.DISCONNECTED)
    wm.set_tethering_active(True, keep_station=True)
    run_request(wm)
    activate.assert_called_once_with("weedle-ff7d", block=True)

  def test_off_concurrent_leaves_wlan0(self, mocker):
    wm = _make_wm(mocker)
    mocker.patch.object(wm, '_refresh_tethering', side_effect=lambda: setattr(wm, '_tethering_mode', "concurrent"))
    stop = mocker.patch.object(wm, '_stop_concurrent_tethering')
    deactivate = mocker.patch.object(wm, '_deactivate_connection')
    wm.set_tethering_active(False)
    run_request(wm)
    stop.assert_called_once()
    deactivate.assert_not_called()

  @parameterized.expand([('a', 5785, 'a', 157), ('a', 5500, 'bg', 6), ('bg', 5785, 'bg', 6)])
  def test_start_uses_chosen_band(self, choice, station_mhz, band, channel):
    from unittest import mock
    with mock.patch.object(WifiManager, '_initialize'):
      wm = WifiManager.__new__(WifiManager)
    wm._exit = True
    wm._tethering_band, wm._tethering_gen, wm._tethering_password = choice, 0, "secret123"
    wm._connections = {"weedle-ff7d": HOTSPOT}
    wm._tethering_ssid = "weedle-ff7d"
    wm._station_frequency = mock.MagicMock(return_value=station_mhz)
    wm._refresh_tethering = mock.MagicMock()
    wm._activate_ap = mock.MagicMock(return_value=True)
    with mock.patch('openpilot.system.ui.lib.wifi_manager.os.path.exists', return_value=True):
      assert wm._start_concurrent_tethering()
    wm._activate_ap.assert_called_once_with("ap0", HOTSPOT, band, channel)

class TestUpdateTetheringConnection(OpenpilotTestCase):
  def test_sends_psk_back(self, mocker):
    wm = _make_wm(mocker)
    mocker.patch.object(wm, '_get_connection_settings', return_value={'connection': {'interface-name': ('s', 'wlan0')}, '802-11-wireless': {}})
    sent = []
    wm._router_main.send_and_get_reply.side_effect = lambda msg: sent.append(msg.body[0]) or reply(None)
    assert wm._update_tethering_connection(HOTSPOT, "pw12345678", lambda s: s['connection'].pop('interface-name'))
    assert sent[0]['802-11-wireless-security']['psk'] == ('s', "pw12345678")
    assert 'interface-name' not in sent[0]['connection']


class TestFailureAndRacePaths(OpenpilotTestCase):
  def test_exception_falls_back_to_wlan0(self, mocker):
    wm = _make_wm(mocker)
    mocker.patch.object(wm, '_start_concurrent_tethering', side_effect=TypeError("bad reply"))
    stop = mocker.patch.object(wm, '_stop_concurrent_tethering')
    activate = mocker.patch.object(wm, 'activate_connection')
    wm.set_tethering_active(True)
    run_request(wm)
    stop.assert_called_once()
    activate.assert_called_once_with("weedle-ff7d", block=True)

  def test_password_change_restarts_concurrent(self, mocker):
    wm = _make_wm(mocker)
    mocker.patch.object(wm, '_update_tethering_connection', return_value=True)
    mocker.patch.object(wm, '_refresh_tethering', side_effect=lambda: setattr(wm, '_tethering_mode', "concurrent"))
    stop = mocker.patch.object(wm, '_stop_concurrent_tethering')
    start = mocker.patch.object(wm, '_start_tethering_or_fallback')
    wm.set_tethering_password("newpass123")
    run_request(wm)
    stop.assert_called_once()
    start.assert_called_once()

  @parameterized.expand([(('a', 36), 5785, True), (('a', 157), 5785, False)])
  def test_retune_on_channel_change(self, plan, station_mhz, restarts):
    from unittest import mock
    with mock.patch.object(WifiManager, '_initialize'):
      wm = WifiManager.__new__(WifiManager)
    wm._tethering_mode, wm._ap_channel_plan, wm._tethering_band = "concurrent", plan, 'a'
    wm._refresh_tethering = mock.MagicMock()
    wm._station_frequency = mock.MagicMock(return_value=station_mhz)
    wm._stop_concurrent_tethering = mock.MagicMock()
    wm._start_tethering_or_fallback = mock.MagicMock()
    wm._exit = True
    wm._retune_tethering()
    assert wm._start_tethering_or_fallback.called == restarts

  def test_stale_refresh_does_not_overwrite(self, mocker):
    wm = _make_wm(mocker)
    wm._tethering_mode = "concurrent"

    def active_connections():
      wm._tethering_gen += 1  # a hotspot start/stop finishes while this refresh is reading NM
      return []
    mocker.patch.object(wm, '_get_active_connections', side_effect=active_connections)
    mocker.patch.object(wm, '_ap_active_connections', return_value=[])
    assert wm._refresh_tethering()
    assert wm._tethering_mode == "concurrent"

  def test_activated_queues_retune_only_when_concurrent(self, mocker):
    for mode, queued in ((None, 0), ("concurrent", 1)):
      wm = _make_wm(mocker)
      wm._tethering_mode = mode
      wm._conn_monitor = mocker.MagicMock()
      wm._callback_queue, wm._activated = [], []
      wm._update_active_connection_info = mocker.MagicMock()
      wm._get_active_wifi_connection = mocker.MagicMock(return_value=(None, None))
      from openpilot.system.ui.lib.networkmanager import NMDeviceState
      wm._handle_state_change(NMDeviceState.ACTIVATED, NMDeviceState.SECONDARIES, 0)
      assert wm._requests.qsize() == queued


class TestTetheringBand(OpenpilotTestCase):
  def test_band_change_restarts_concurrent(self, mocker):
    wm = _make_wm(mocker)
    sent = []
    mocker.patch.object(wm, '_update_tethering_connection', side_effect=lambda path, psk, change: sent.append(change) or True)
    mocker.patch.object(wm, '_refresh_tethering', side_effect=lambda: setattr(wm, '_tethering_mode', "concurrent"))
    stop = mocker.patch.object(wm, '_stop_concurrent_tethering')
    start = mocker.patch.object(wm, '_start_tethering_or_fallback')
    wm.set_tethering_band('a')
    run_request(wm)
    settings = {'802-11-wireless': {'band': ('s', 'bg'), 'channel': ('u', 6)}}
    sent[0](settings)
    assert settings['802-11-wireless']['band'] == ('s', 'a')
    assert settings['802-11-wireless']['channel'] == ('u', 0)  # NM rejects band a with 2.4 GHz channel 6
    assert wm.tethering_band == 'a'
    stop.assert_called_once()
    start.assert_called_once()

  def test_bad_band_ignored(self, mocker):
    wm = _make_wm(mocker)
    update = mocker.patch.object(wm, '_update_tethering_connection')
    wm.set_tethering_band('x')
    run_request(wm)
    update.assert_not_called()
    assert wm.tethering_band == 'bg'

  def test_fallback_off_reenables_wlan0_autoconnect(self, mocker):
    wm = _make_wm(mocker)
    mocker.patch.object(wm, '_refresh_tethering', side_effect=lambda: setattr(wm, '_tethering_mode', "wlan0"))
    mocker.patch.object(wm, '_deactivate_connection')
    mocker.patch.object(wm, '_stop_concurrent_tethering')
    props = mocker.patch('openpilot.system.ui.lib.wifi_manager.Properties')
    wm.set_tethering_active(False)
    run_request(wm)
    props.return_value.set.assert_called_once_with('Autoconnect', 'b', True)


class TestActivateAp(OpenpilotTestCase):
  def _wm(self, mocker, band_choice):
    wm = _make_wm(mocker)
    wm._tethering_band = band_choice
    self.changes = []
    mocker.patch.object(wm, '_update_tethering_connection', side_effect=lambda path, psk, change: self.changes.append(change) or True)
    return wm

  def _profile_after(self):
    settings = {'802-11-wireless': {'band': ('s', 'a'), 'channel': ('u', 0)}}
    for change in self.changes:
      change(settings)
    return settings['802-11-wireless']

  def test_activation_that_never_comes_up_fails(self, mocker):
    wm = self._wm(mocker, 'bg')
    mocker.patch.object(wm, '_run_ap_helper', return_value=True)
    mocker.patch.object(wm, '_wait_for_ap_device', return_value="/dev/ap0")
    mocker.patch.object(wm, '_wait_for_activated', return_value=False)
    wm._router_main.send_and_get_reply.return_value = reply(["/ac/5"])
    assert not wm._activate_ap("ap0", HOTSPOT, 'bg', 6)

  def test_failed_start_keeps_saved_band(self, mocker):
    # user chose 5 GHz, client on a radar channel -> plan is 2.4 GHz, and the start fails
    wm = self._wm(mocker, 'a')
    mocker.patch.object(wm, '_run_ap_helper', return_value=False)
    assert not wm._activate_ap("ap0", HOTSPOT, 'bg', 6)
    assert self._profile_after()['band'] == ('s', 'a')
    assert self._profile_after()['channel'] == ('u', 0)

  def test_wait_for_activated(self, mocker):
    wm = _make_wm(mocker)
    mocker.patch('openpilot.system.ui.lib.wifi_manager.time.sleep')
    wm._router_main.send_and_get_reply.side_effect = [reply([('u', 1)]), reply([('u', 2)])]
    assert wm._wait_for_activated("/ac/5")
    wm._router_main.send_and_get_reply.side_effect = [reply([('u', 1)]), reply("gone", error=True)]
    assert not wm._wait_for_activated("/ac/5")

  def test_start_bumps_generation_before_final_refresh(self, mocker):
    wm = _make_wm(mocker)
    mocker.patch('openpilot.system.ui.lib.wifi_manager.os.path.exists', return_value=True)
    mocker.patch.object(wm, '_station_frequency', return_value=None)
    seen = []
    mocker.patch.object(wm, '_activate_ap', side_effect=lambda *a: seen.append(wm._tethering_gen) or True)
    mocker.patch.object(wm, '_refresh_tethering', side_effect=lambda: seen.append(wm._tethering_gen))
    assert wm._start_concurrent_tethering()
    assert seen[1] > seen[0]  # a refresh that began during activation holds an older gen and is dropped
