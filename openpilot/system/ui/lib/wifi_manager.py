import json
import socket
from collections.abc import Callable
from dataclasses import dataclass
from enum import IntEnum
from typing import Any

from openpilot.system import networkd

try:
  from openpilot.common.params import Params
except (ImportError, OSError):
  Params = None

# what networkd sends
NO_STATE = {"ssid": None, "connected": False, "ip": "", "metered": 0, "networks": [], "saved": [], "wrong_password": None,
            "hotspot": False, "hotspot_password": "", "seen": 0,
            "hotspot_up": False, "on_station": False, "band": "bg", "scans": 0}  # fork: the hotspot next to the Wi-Fi client, on its band


def networkd_state() -> dict[str, Any]:
  """fork: the state right now, for who isn't the UI"""
  with socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET) as sock:
    sock.settimeout(3)
    try:
      sock.connect(str(networkd.SOCKET))
      return {**NO_STATE, **json.loads(sock.recv(1 << 20))}
    except (OSError, ValueError):
      return NO_STATE


def normalize_ssid(ssid: str) -> str:
  return ssid.replace("’", "'")  # for iPhone hotspots


class SecurityType(IntEnum):
  OPEN = 0
  WPA = 1
  WPA2 = 2
  WPA3 = 3
  UNSUPPORTED = 4


class MeteredType(IntEnum):
  UNKNOWN = 0
  YES = 1
  NO = 2


@dataclass(frozen=True)
class Network:
  ssid: str
  strength: int
  security_type: SecurityType
  is_tethering: bool


class ConnectStatus(IntEnum):
  DISCONNECTED = 0
  CONNECTING = 1
  CONNECTED = 2


@dataclass(frozen=True)
class WifiState:
  ssid: str | None = None
  status: ConnectStatus = ConnectStatus.DISCONNECTED


def get_security_type(flags: str) -> SecurityType:
  if "PSK" in flags.replace("FT/PSK", ""):  # the driver can't do only 802.11r
    return SecurityType.WPA
  flags = flags.replace("[OWE-TRANS-OPEN]", "")  # an open network, whose encrypted twin has another name
  return SecurityType.UNSUPPORTED if "WPA" in flags or "RSN" in flags or "WEP" in flags or "OWE" in flags else SecurityType.OPEN


def parse_scan_results(results: list[list[str]], tethering_ssid: str | None) -> list[Network]:
  """The strongest access point of each network"""
  networks: dict[str, Network] = {}
  for _, dbm, flags, ssid in sorted(results, key=lambda r: int(r[1])):  # the strongest of a name last
    strength = round((max(-100, min(-40, int(dbm))) + 100) / 60 * 100)  # NetworkManager's scale
    if ssid.strip("\0"):
      networks[ssid] = Network(ssid, strength, get_security_type(flags), False)
  if tethering_ssid is not None:  # a scan doesn't show it
    networks[tethering_ssid] = Network(tethering_ssid, 100, SecurityType.WPA, True)
  return list(networks.values())


class WifiManager:
  """networkd runs Wi-Fi. This sends it what the user wants, and shows the state it sends back"""
  def __init__(self):
    self._active = True  # networkd scans while this is on
    self._ipv4_forward = False

    self._sock: socket.socket | None = None
    self._sent = 0
    self._state: dict[str, Any] = NO_STATE  # what the user just picked is in here at once
    self._networks: list[Network] = []  # an unsorted list of available Networks. a Network can be comprised of multiple APs
    self._forgetting: list[str] = []

    self._tethering_ssid = "weedle"
    if Params is not None:
      dongle_id = Params().get("DongleId")
      if dongle_id:
        self._tethering_ssid += "-" + dongle_id[:4]

    # Callbacks
    self._need_auth: list[Callable[[str], None]] = []
    self._activated: list[Callable[[], None]] = []
    self._forgotten: list[Callable[[str | None], None]] = []
    self._networks_updated: list[Callable[[list[Network]], None]] = []
    self._disconnected: list[Callable[[], None]] = []

  def add_callbacks(self, need_auth: Callable[[str], None] | None = None,
                    activated: Callable[[], None] | None = None,
                    forgotten: Callable[[str | None], None] | None = None,
                    networks_updated: Callable[[list[Network]], None] | None = None,
                    disconnected: Callable[[], None] | None = None):
    if need_auth is not None:
      self._need_auth.append(need_auth)
    if activated is not None:
      self._activated.append(activated)
    if forgotten is not None:
      self._forgotten.append(forgotten)
    if networks_updated is not None:
      self._networks_updated.append(networks_updated)
    if disconnected is not None:
      self._disconnected.append(disconnected)

  @property
  def networks(self) -> list[Network]:
    # Sort by connected/connecting, then known, then strength, then alphabetically. This is a pure UI ordering and should not affect underlying state.
    ssid = self.wifi_state.ssid
    return sorted(self._networks, key=lambda n: (n.ssid != ssid, not self.is_connection_saved(n.ssid), -n.strength, n.ssid.lower()))

  @property
  def wifi_state(self) -> WifiState:
    state = self._state  # fork: once, the phone app's bridge reads it from other threads
    ssid = self._tethering_ssid if state["on_station"] else state["ssid"]
    if ssid is None:
      return WifiState()
    return WifiState(ssid, ConnectStatus.CONNECTED if state["connected"] else ConnectStatus.CONNECTING)

  @property
  def ipv4_address(self) -> str:
    return self._state["ip"]

  @property
  def current_network_metered(self) -> MeteredType:
    return MeteredType(self._state["metered"])

  @property
  def connecting_to_ssid(self) -> str | None:
    wifi_state = self.wifi_state
    return wifi_state.ssid if wifi_state.status == ConnectStatus.CONNECTING else None

  @property
  def connected_ssid(self) -> str | None:
    wifi_state = self.wifi_state
    return wifi_state.ssid if wifi_state.status == ConnectStatus.CONNECTED else None

  @property
  def tethering_ssid(self) -> str:
    return self._tethering_ssid

  @property
  def tethering_password(self) -> str:
    return self._state["hotspot_password"]

  def is_tethering_active(self) -> bool:
    return self._state["hotspot"]

  def tethering_on_station(self) -> bool:
    """fork: the hotspot has wlan0, so there's no client network"""
    return self._state["on_station"]

  @property
  def tethering_band(self) -> str:
    return self._state["band"]

  def is_connection_saved(self, ssid: str) -> bool:
    return ssid in self._state["saved"]

  # *** requests ***

  def _request(self, *request, **state):
    self._state = {**self._state, **state}
    self._send(*request)
    if self._sock is None:  # networkd hangs up when nobody reads for minutes, like under the big screen's keyboard
      self._connect()
      self._send(*request)

  def _send(self, *request):
    self._sent += 1
    try:
      if self._sock is not None:
        self._sock.send(json.dumps(request).encode())
    except OSError:
      self._disconnect()

  def set_active(self, active: bool):
    self._active = active
    self._request("active", active, **({} if active else {"wrong_password": None}))  # no dialog when it's opened hours later

  def set_ipv4_forward(self, enabled: bool):
    self._ipv4_forward = enabled

  def connect_to_network(self, ssid: str, password: str, hidden: bool = False):
    self._request("connect", ssid, password, hidden, wrong_password="", **self._joining(ssid))

  def activate_connection(self, ssid: str):
    self._request("activate", ssid, wrong_password="", **self._joining(ssid))

  def _joining(self, ssid: str | None) -> dict[str, Any]:
    # fork: this turns off a hotspot on wlan0. One on ap0 stays
    return {"ssid": ssid, "connected": False, "ip": "", "on_station": False, "hotspot": self._state["hotspot"] and not self._state["on_station"]}

  def forget_connection(self, ssid: str):
    self._forgetting.append(ssid)
    self._request("forget", ssid)

  def set_tethering_active(self, active: bool):
    # fork: networkd starts it next to the Wi-Fi client, and only takes wlan0 when that fails and there's no client network
    client = self._joining(None) if self._state["on_station"] else {}
    self._request("hotspot", active, self._tethering_ssid, self._ipv4_forward, **{**client, "hotspot": active})

  def set_tethering_band(self, band: str):
    if band in ("bg", "a"):  # 2.4 or 5 GHz
      self._request("hotspot_band", self._tethering_ssid, band, band=band)

  def set_tethering_password(self, password: str):
    self._request("hotspot_password", self._tethering_ssid, password)

  def set_current_network_metered(self, metered: MeteredType):
    self._request("metered", self.wifi_state.ssid, int(metered))

  # *** networkd's state ***

  def _connect(self):
    if not networkd.SOCKET.exists():  # like on a PC
      return
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_SEQPACKET | socket.SOCK_NONBLOCK)
    try:
      sock.connect(str(networkd.SOCKET))
    except OSError:  # it isn't up yet
      sock.close()
      return
    self._sock, self._sent = sock, 0
    self._send("active", self._active)

  def _disconnect(self):
    if self._sock is not None:
      self._sock.close()
      self._sock = None

  def process_callbacks(self):
    # Call from UI thread to follow networkd and run any pending callbacks
    if self._sock is None:
      self._connect()
    latest = None
    try:
      while self._sock is not None:
        if not (data := self._sock.recv(1 << 20)):
          raise ConnectionResetError
        state = {**NO_STATE, **json.loads(data)}
        if state["seen"] == self._sent:  # or it's from before our last request
          latest = state
    except BlockingIOError:
      pass
    except OSError:
      self._disconnect()
    if latest is not None:
      self._update(latest)
    elif self._sock is None and (self.wifi_state != WifiState() or self._forgetting or self._state["hotspot"]):
      self._update({**self._state, "ssid": None, "connected": False, "ip": "", "hotspot": False, "hotspot_up": False, "on_station": False})

  def _update(self, state: dict[str, Any]):
    prev, prev_wrong = self.wifi_state, self._state["wrong_password"]
    self._state = state
    # fork: wlan0 may see our own hotspot on ap0
    self._networks = parse_scan_results([n for n in state["networks"] if n[3] != self._tethering_ssid], state["ssid"] if state["on_station"] else None)
    self._call(self._networks_updated, self.networks)
    if state["wrong_password"] and prev_wrong == "":  # not from before we were started
      self._call(self._need_auth, state["wrong_password"])
    # also if it's what the user wanted, or if it's trying another one by now
    if self.wifi_state.status == ConnectStatus.DISCONNECTED or (self.wifi_state.status == ConnectStatus.CONNECTING and self.wifi_state.ssid != prev.ssid):
      self._call(self._disconnected)
    elif self.wifi_state != prev and self.wifi_state.status == ConnectStatus.CONNECTED:
      self._call(self._activated)
    forgetting, self._forgetting = self._forgetting, []
    for ssid in forgetting:
      self._call(self._forgotten, ssid)

  def _call(self, callbacks: list[Callable], *args):
    for cb in callbacks:
      cb(*args)
