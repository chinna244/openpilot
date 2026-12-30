"""fork: networkd with the hotspot on ap0 next to the Wi-Fi client, against a fake wpa_supplicant on its real control sockets."""
import os
import re
import select
import socket
import subprocess
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import pytest

from openpilot.system import networkd
from openpilot.system.ui.lib.wifi_manager import ConnectStatus, WifiManager, WifiState

OWN = "weedle-ff7d"
HOME_IP, LAN = "192.168.1.74", 5785


class Supplicant(threading.Thread):
  """wpa_supplicant's control socket for one interface. aps: {ssid: (frequency, password)} in range"""
  def __init__(self, world, iface: str):
    super().__init__(daemon=True)
    self.world, self.iface = world, iface
    self.nets: dict[str, dict[str, str]] = {}
    self.enabled: set[str] = set()
    self.current = ""
    self.peer = None
    self.requests: list[str] = []
    path = f"{os.path.dirname(networkd.CTRL_PATH)}/{iface}"
    Path(path).unlink(missing_ok=True)
    self.sock = socket.socket(socket.AF_UNIX, socket.SOCK_DGRAM)
    self.sock.bind(path)
    self.sock.settimeout(0.05)
    self.alive = True
    self.start()

  def die(self):
    self.alive = False
    self.join()
    self.sock.close()

  # what Popen has
  def poll(self): return None if self.alive else 1
  def terminate(self): self.die()
  def kill(self): self.die()
  def wait(self, timeout=None): return 0

  def run(self):
    while self.alive:
      try:
        data, peer = self.sock.recvfrom(65536)
      except TimeoutError:
        continue
      self.requests.append(data.decode())
      reply = self.handle(data.decode())
      self.sock.sendto(reply.encode(), peer)

  def event(self, text: str):
    if self.peer is not None:
      self.sock.sendto(f"<3>{text}".encode(), self.peer)

  def usable(self, nid: str) -> bool:
    net = self.nets[nid]
    ssid = bytes.fromhex(net["ssid"]).decode()
    if net.get("mode") == "2":
      if self.iface in self.world.refuse:
        return False
      self.world.hotspots.append((self.iface, int(net["frequency"]), net["psk"]))
      return True
    if ssid not in self.world.aps:
      return False
    if networkd.wpa_psk(ssid, self.world.aps[ssid][1]) != net.get("psk"):
      self.event(f'CTRL-EVENT-SSID-TEMP-DISABLED id={nid} ssid="{ssid}" auth_failures=1 duration=10 reason=WRONG_KEY')
      return False
    return True

  def join_best(self):
    for nid in sorted(self.enabled & set(self.nets), key=lambda n: -int(self.nets[n].get("priority", 0))):
      if self.usable(nid):
        self.current = nid
        return

  def handle(self, cmd: str) -> str:
    name, *args = cmd.split(" ", 3)
    if name == "ATTACH":
      self.peer = None  # events aren't needed before the first network
    elif name == "PING":
      return "PONG"
    elif name == "ADD_NETWORK":
      nid = str(max((int(n) for n in self.nets), default=-1) + 1)
      self.nets[nid] = {}
      return nid
    elif name == "SET_NETWORK":
      self.nets[args[0]][args[1]] = args[2].strip('"')
    elif name == "REMOVE_NETWORK":
      del self.nets[args[0]]
      if self.current == args[0]:
        self.current = ""
    elif name in ("SELECT_NETWORK", "ENABLE_NETWORK", "DISABLE_NETWORK", "REASSOCIATE"):
      if name == "SELECT_NETWORK":
        self.enabled, self.current = {args[0]}, ""
      elif name == "ENABLE_NETWORK":
        self.enabled = set(self.nets)
      elif name == "DISABLE_NETWORK":
        self.enabled -= {args[0]}
        self.current = "" if self.current == args[0] else self.current
      if not self.current:
        self.join_best()
    elif name == "SCAN":
      self.world.scans.append(self.iface)
      self.scanned = True
      self.world.scan_times.append((self.world.now, cmd))
      if self.world.scan_events:
        self.event("CTRL-EVENT-SCAN-RESULTS ")
    elif name == "BSS" and "0x1a85" in cmd:
      return "".join(f"id={i}\nfreq={freq}\nlevel={level}\nage={age}\nflags={flags}\nssid={ssid}\n"
                     for i, (ssid, freq, level, age, flags) in enumerate(self.world.air))
    elif name == "BSS":
      return "id=1\n" if "0x1" in cmd.split("MASK=")[1] and "0x1881" not in cmd else "".join(
        f"id={i}\nlevel={level}\nflags={flags}\nssid={ssid}\n" for i, (ssid, level, flags) in enumerate(self.world.visible))
    elif name == "STATUS":
      if not self.current:
        return "wpa_state=SCANNING\n"
      net = self.nets[self.current]
      ssid = bytes.fromhex(net["ssid"]).decode()
      ap = net.get("mode") == "2"
      freq = net["frequency"] if ap else self.world.aps[ssid][0]
      return (f"bssid=02:00:00:00:00:00\nfreq={freq}\nssid={ssid}\nid={self.current}\n" + (f"id_str={net['id_str']}\n" if net.get("id_str") else "") +
              f"mode={'AP' if ap else 'station'}\nwpa_state=COMPLETED\n")
    return "OK\n"


class World:
  """The C4 around networkd: the interfaces, the processes, the air, and a clock that only step() moves"""
  def __init__(self, tmp_path: Path, monkeypatch):
    self.aps = {"home": (LAN, "homepassword")}
    self.visible: list[tuple[str, int, str]] = []
    self.air: list[tuple[str, int, int, int, str]] = []  # (ssid, MHz, dBm, seconds ago, flags)
    self.scan_times: list[tuple[float, str]] = []
    self.scan_events = False
    self.ips: dict[str, str] = {}  # another address than lan_ip
    self.internet = "204"
    self.curls = 0
    self.offroad = tmp_path / "IsOffroad"
    self.refuse: set[str] = set()  # interfaces on which the driver refuses a hotspot
    self.no_ap0 = False
    self.ap0 = False
    self.lan_ip = HOME_IP
    self.supplicants: dict[str, Supplicant] = {}
    self.dnsmasq: dict[str, bool] = {}
    self.rules: set[tuple] = set()
    self.forward = False
    self.hotspots: list[tuple[str, int, str]] = []
    self.scans: list[str] = []
    self.now = 1000.
    self.errors: list[Exception] = []
    self.flags = tmp_path / "flags"
    self.flags.write_text("0x1003")
    self.keyfiles = tmp_path / "keyfiles"
    self.keyfiles.mkdir()
    (tmp_path / "wpa").mkdir()
    world = self

    real_path, real_exists = networkd.Path, os.path.exists
    monkeypatch.setattr(networkd, "CTRL_PATH", str(tmp_path / "wpa/wlan0"))
    monkeypatch.setattr(networkd, "KEYFILE_DIR", str(self.keyfiles))
    monkeypatch.setattr(networkd, "RUN", tmp_path)
    monkeypatch.setattr(networkd, "SOCKET", tmp_path / "socket")
    monkeypatch.setattr(networkd, "PARAMS", tmp_path)
    monkeypatch.setattr(networkd, "Path", lambda p: self.flags if str(p) == "/sys/class/net/wlan0/flags" else real_path(p))
    monkeypatch.setattr(networkd.os.path, "exists", lambda p: self.ap0 if str(p) == "/sys/class/net/ap0" else real_exists(p))
    monkeypatch.setattr(networkd.shutil, "chown", lambda *a: None)
    monkeypatch.setattr(networkd.socket, "if_nameindex", lambda: [(3, "wlan0")] + ([(9, "ap0")] if self.ap0 else []))
    monkeypatch.setattr(networkd, "run", self.run)
    monkeypatch.setattr(networkd, "flush", lambda iface: None)
    monkeypatch.setattr(networkd, "subprocess", SimpleNamespace(
      Popen=self.popen, TimeoutExpired=subprocess.TimeoutExpired, SubprocessError=subprocess.SubprocessError, PIPE=subprocess.PIPE))
    monkeypatch.setattr(networkd, "time", SimpleNamespace(monotonic=lambda: self.now, time=time.time, sleep=time.sleep))  # noqa: TID251
    monkeypatch.setattr(networkd, "select", SimpleNamespace(select=lambda r, w, x, timeout: select.select(r, w, x, 0)))

    class Dhcp:
      def __init__(self, iface, ip):
        assert iface == "wlan0"
        self.bound, self.expires, self.next_send = world.ips.get(world.client or "", world.lan_ip), float("inf"), float("inf")
        self.sock, self.other = socket.socketpair()
      def start(self, ip): pass
      def step(self): pass
    monkeypatch.setattr(networkd, "Dhcp", Dhcp)
    self.daemon = networkd.Networkd()

  def run(self, *cmd, may_fail=False) -> bool:
    if cmd[:2] == ("wpa_supplicant", "-B"):
      assert "wlan0" not in self.supplicants
      self.supplicants["wlan0"] = Supplicant(self, "wlan0")
    elif cmd[0] == "pkill":
      for iface in list(self.supplicants):
        if cmd[-1] == "wpa_supplicant" or re.search(cmd[-1], f"wpa_supplicant -s -D nl80211 -i {iface} -c x"):
          self.supplicants.pop(iface).die() if self.supplicants[iface].alive else self.supplicants.pop(iface)
      for iface in list(self.dnsmasq):
        if re.search(cmd[-1], f"dnsmasq --bind-interfaces --interface={iface} --no-ping"):
          del self.dnsmasq[iface]
    elif cmd[-2:] == ("add", "ap0"):
      assert not self.ap0
      self.ap0 = not self.no_ap0
      return self.ap0
    elif cmd[-2:] == ("del", "ap0"):
      assert "ap0" not in {i for i, s in self.supplicants.items() if s.alive}, "deleted under a running wpa_supplicant"
      self.ap0 = False
    elif cmd[0] == "iptables":
      rule = (cmd[2], *cmd[4:])
      if cmd[3] == "-A":
        self.rules.add(rule)
      else:
        self.rules.discard(rule)
    elif cmd[0] == "sysctl":
      self.forward = cmd[1] == "net.ipv4.ip_forward=1"
    return True

  def popen(self, cmd, **kwargs):
    if cmd[0] == "curl":
      self.curls += 1
      if self.internet == "no curl":
        raise FileNotFoundError("curl")
      return SimpleNamespace(poll=lambda: 0, communicate=lambda: (self.internet.encode(), None))
    if cmd[0] == "wpa_supplicant":
      assert self.ap0 and cmd[cmd.index("-i") + 1] == "ap0"
      self.supplicants["ap0"] = Supplicant(self, "ap0")
      return self.supplicants["ap0"]
    iface = next(a for a in cmd if a.startswith("--interface=")).removeprefix("--interface=")
    self.dnsmasq[iface] = True
    return SimpleNamespace(poll=lambda: None if iface in self.dnsmasq else 1)

  def step(self, seconds: float = 0.5, wms: tuple = ()):
    end = self.now + seconds
    while self.now < end:
      self.now += 0.25
      try:
        self.daemon.step()
      except Exception as e:  # as main() does
        self.errors.append(e)
      for wm in wms:
        wm.process_callbacks()
    return self

  @property
  def client(self) -> str | None:
    """The network wlan0 is on"""
    s = self.supplicants.get("wlan0")
    return bytes.fromhex(s.nets[s.current]["ssid"]).decode() if s is not None and s.current else None

  def hotspot_on(self, iface: str) -> bool:
    rules = {i for i in ("wlan0", "ap0") if all((t, *r) in self.rules for t, r in networkd.HOTSPOT_RULES[i])}
    return set(self.dnsmasq) == {iface} and rules == {iface}

  def save(self, ssid: str, password: str, name: str = "", mtime: int = 1000, **sections):
    cp = networkd.new_keyfile(ssid, password)
    for section, values in sections.items():
      cp[section].update(values)
    networkd.write_keyfile(cp, f"{self.keyfiles}/{name or ssid}.nmconnection", mtime)

  def close(self):
    for s in self.supplicants.values():
      if s.alive:
        s.die()
    self.daemon.server.close()


@pytest.fixture
def world(tmp_path, monkeypatch):
  w = World(tmp_path, monkeypatch)
  yield w
  w.close()
  assert not w.errors


@pytest.fixture
def home(world):
  """On home Wi-Fi, with the UI connected"""
  world.save("home", "homepassword")
  world.wm = WifiManager()
  world.wm._tethering_ssid = OWN
  world.wm.set_ipv4_forward(True)
  world.step(2, (world.wm,))
  assert world.client == "home" and world.wm.connected_ssid == "home" and world.wm.ipv4_address == HOME_IP
  return world


def on_home(world) -> bool:
  world.step(1, (world.wm,))
  s = world.supplicants["wlan0"]
  return world.client == "home" and world.wm.wifi_state == WifiState("home", ConnectStatus.CONNECTED) and world.wm.ipv4_address == HOME_IP and s.alive


@pytest.mark.parametrize("band, mhz, expected", [
  ("a", 5785, 5785),   # home on 5 GHz ch157: 5 GHz hotspot shares it (tested on the C4)
  ("a", 5180, 5180),
  ("a", 2437, 5180),   # home on 2.4: 5 GHz hotspot on its own band
  ("a", 5500, 2437),   # home on a radar channel: can't share it, use 2.4 GHz
  ("a", 5260, 2437),
  ("a", 0, 5180),
  ("bg", 2437, 2437),
  ("bg", 2412, 2412),
  ("bg", 2467, 2437),  # ch12 is not a US AP channel
  ("bg", 5785, 2437),  # home on 5 GHz + 2.4 hotspot (tested on the C4)
  ("bg", 0, 2437),
])
def test_ap_frequency(band, mhz, expected):
  assert networkd.ap_frequency(band, mhz) == expected


class TestHotspotOnAp0:
  def test_on_and_off_keep_the_client(self, home):
    wlan0 = home.supplicants["wlan0"]
    joins = len([r for r in wlan0.requests if r.startswith("SELECT")])
    home.wm.set_tethering_active(True)
    assert home.wm.is_tethering_active() and home.wm.connected_ssid == "home"  # at once, before networkd answers
    assert on_home(home) and home.hotspot_on("ap0") and home.forward
    assert home.hotspots == [("ap0", 2437, networkd.wpa_psk(OWN, "swagswagcomma"))]
    assert home.wm.is_tethering_active() and not home.wm.tethering_on_station()
    home.wm.set_tethering_active(False)
    assert on_home(home) and not home.dnsmasq and not home.rules and not home.ap0 and not home.forward and not home.wm.is_tethering_active()
    assert home.supplicants["wlan0"] is wlan0 and len([r for r in wlan0.requests if r.startswith("SELECT")]) == joins

  def test_no_forwarding(self, home):
    home.wm.set_ipv4_forward(False)
    home.wm.set_tethering_active(True)
    assert on_home(home) and home.hotspot_on("ap0") and not home.forward

  def test_same_request_again_changes_nothing(self, home):
    for _ in range(3):
      home.wm.set_tethering_active(True)
      assert on_home(home)
    assert len(home.hotspots) == 1

  def test_joining_another_network_keeps_it(self, home):
    home.aps["phone"] = (2412, "phonepassword")
    home.wm.set_tethering_active(True)
    assert on_home(home)
    home.wm.connect_to_network("phone", "phonepassword")
    assert home.wm.is_tethering_active()
    home.step(3, (home.wm,))
    assert home.wm.connected_ssid == "phone" and home.hotspot_on("ap0")
    assert [f for _, f, _ in home.hotspots] == [2437, 2412]  # it followed, only one can run

  def test_switched_while_joining(self, home):
    home.wm.connect_to_network("phone", "phonepassword")  # it isn't there yet
    home.step(1, (home.wm,))
    for on in (True, False):
      home.wm.set_tethering_active(on)
      home.step(2, (home.wm,))
      assert home.wm.connecting_to_ssid == "phone" and home.wm.is_tethering_active() == on
    home.aps["phone"] = (LAN, "phonepassword")
    home.supplicants["wlan0"].join_best()
    home.step(1, (home.wm,))
    assert home.wm.connected_ssid == "phone"

  def test_wrong_password_goes_back_and_keeps_it(self, home):
    home.aps["phone"] = (LAN, "phonepassword")
    home.wm.set_tethering_active(True)
    assert on_home(home)
    wlan0, asked = home.supplicants["wlan0"], []
    wlan0.peer = home.daemon.ctrl.sock.getsockname()
    home.wm.add_callbacks(need_auth=asked.append)
    home.wm.connect_to_network("phone", "not the password")
    home.step(2, (home.wm,))
    assert on_home(home) and home.hotspot_on("ap0") and asked == ["phone"] and not home.wm.is_connection_saved("phone")
    assert len(home.hotspots) == 1 and len(list(home.keyfiles.iterdir())) == 1

  def test_scans_with_it_on(self, home):
    home.visible = [("home", -50, "[WPA2-PSK-CCMP][ESS]"), (OWN, -20, "[WPA2-PSK-CCMP][ESS]")]
    home.wm.set_active(True)
    home.wm.set_tethering_active(True)
    home.step(12, (home.wm,))
    assert len(home.scans) >= 2
    assert [n.ssid for n in home.wm.networks] == ["home"]  # our own isn't one to join

  @pytest.mark.parametrize("band, frequencies", [("bg", [2437, 2412]), ("a", [LAN, 5180])])
  def test_follows_the_client(self, home, band, frequencies):
    home.wm.set_tethering_band(band)
    home.wm.set_tethering_active(True)
    assert on_home(home)
    home.aps["home"] = (2412, "homepassword")  # it roamed
    assert on_home(home)
    assert on_home(home) and [f for _, f, _ in home.hotspots] == frequencies and home.hotspot_on("ap0")

  def test_leaves_a_radar_channel(self, home):
    home.wm.set_tethering_band("a")
    home.wm.set_tethering_active(True)
    assert on_home(home)
    home.aps["home"] = (5500, "homepassword")
    on_home(home)
    assert on_home(home) and [f for _, f, _ in home.hotspots] == [LAN, 2437]
    assert home.wm.tethering_band == "a"  # still the choice

  def test_client_drops(self, home):
    home.wm.set_tethering_active(True)
    assert on_home(home)
    router = home.aps.pop("home")
    home.supplicants["wlan0"].current = ""
    home.step(60, (home.wm,))
    assert home.wm.wifi_state == WifiState() and home.wm.is_tethering_active() and home.hotspot_on("ap0") and len(home.hotspots) == 1
    home.aps["home"] = router
    home.supplicants["wlan0"].join_best()
    assert on_home(home) and home.hotspot_on("ap0") and len(home.hotspots) == 1

  def test_network_with_our_addresses(self, home):
    home.aps["phone"] = (2437, "phonepassword")
    home.wm.set_tethering_active(True)
    assert on_home(home)
    home.lan_ip = "192.168.43.17"  # an Android hotspot
    home.wm.connect_to_network("phone", "phonepassword")
    home.step(3, (home.wm,))
    assert home.wm.connected_ssid == "phone" and not home.ap0 and not home.dnsmasq and not home.wm.is_tethering_active()


class TestAp0Fails:
  @pytest.fixture(params=["no interface", "refused", "wpa_supplicant ends"])
  def broken(self, request, home, monkeypatch):
    if request.param == "no interface":
      home.no_ap0 = True
    elif request.param == "refused":
      home.refuse = {"ap0"}
    else:
      popen = home.popen
      def ends(cmd):
        process = popen(cmd)
        process.die()
        return process
      monkeypatch.setattr(networkd.subprocess, "Popen", lambda cmd: ends(cmd) if cmd[0] == "wpa_supplicant" else popen(cmd))
    return home

  def test_client_stays(self, broken):
    selected = [r for r in broken.supplicants["wlan0"].requests if r.startswith("SELECT")]
    broken.wm.set_tethering_active(True)
    for _ in range(40):
      assert on_home(broken)
    assert not broken.wm.is_tethering_active() and not broken.ap0 and not broken.dnsmasq and not broken.rules and not broken.forward
    assert [r for r in broken.supplicants["wlan0"].requests if r.startswith("SELECT")] == selected

  def test_wlan0_without_a_client(self, broken):
    del broken.aps["home"]
    broken.supplicants["wlan0"].current = ""
    broken.step(20, (broken.wm,))
    broken.wm.set_tethering_band("a")
    broken.wm.set_tethering_active(True)
    broken.step(15, (broken.wm,))
    assert broken.hotspot_on("wlan0") and broken.hotspots[-1][:2] == ("wlan0", 5180) and broken.wm.tethering_on_station()
    assert broken.wm.wifi_state == WifiState(OWN, ConnectStatus.CONNECTED) and broken.wm.ipv4_address == networkd.HOTSPOT_IP
    broken.wm.set_tethering_active(True)  # again: nothing happens
    broken.wm.set_tethering_password("another password")
    broken.step(2, (broken.wm,))
    assert broken.hotspot_on("wlan0") and broken.hotspots[-1] == ("wlan0", 5180, networkd.wpa_psk(OWN, "another password"))
    broken.wm.set_tethering_active(False)
    broken.step(1, (broken.wm,))
    broken.wm.set_tethering_active(True)  # wlan0 had no client meanwhile
    broken.step(15, (broken.wm,))
    assert broken.hotspot_on("wlan0")
    broken.aps["home"] = (LAN, "homepassword")
    broken.wm.set_tethering_active(False)
    assert on_home(broken) and not broken.dnsmasq and not broken.rules and not broken.wm.is_tethering_active()

  def test_client_that_just_dropped_gets_wlan0_back(self, broken):
    router = broken.aps.pop("home")
    broken.supplicants["wlan0"].current = ""
    broken.step(1, (broken.wm,))
    broken.wm.set_tethering_active(True)
    broken.step(12, (broken.wm,))
    assert not broken.wm.is_tethering_active() and not broken.dnsmasq
    broken.aps["home"] = router
    broken.supplicants["wlan0"].join_best()
    assert on_home(broken)

  def test_comes_back(self, home):
    home.wm.set_tethering_active(True)
    assert on_home(home)
    home.supplicants["ap0"].die()
    home.step(4, (home.wm,))
    assert on_home(home) and home.hotspot_on("ap0") and len(home.hotspots) == 2 and home.wm.is_tethering_active()

  def test_gives_up(self, home):
    home.wm.set_tethering_active(True)
    assert on_home(home)
    home.refuse = {"ap0"}
    home.supplicants["ap0"].die()
    for _ in range(60):
      assert on_home(home)
    assert not home.wm.is_tethering_active() and not home.ap0 and not home.dnsmasq

  def test_clients_wpa_supplicant_dies(self, home):
    home.wm.set_tethering_active(True)
    assert on_home(home)
    home.supplicants["wlan0"].die()
    home.supplicants.pop("wlan0")
    Path(networkd.CTRL_PATH).unlink()
    home.daemon.ctrl.sock.close()
    home.step(5, (home.wm,))
    assert on_home(home) and home.hotspot_on("ap0") and home.wm.is_tethering_active()


class TestRestarts:
  def test_ui(self, home):
    home.wm.set_tethering_band("a")
    home.wm.set_tethering_password("a new password")
    home.wm.set_tethering_active(True)
    assert on_home(home)
    home.wm._disconnect()
    home.wm = WifiManager()
    home.wm._tethering_ssid = OWN
    assert on_home(home) and home.wm.is_tethering_active() and home.wm.tethering_band == "a" and home.wm.tethering_password == "a new password"
    assert home.hotspot_on("ap0") and home.hotspots[-1] == ("ap0", LAN, networkd.wpa_psk(OWN, "a new password"))

  def test_networkd_killed(self, home):
    """It leaves the hotspot's processes, rules and ap0 behind"""
    home.wm.set_tethering_band("a")
    home.wm.set_tethering_active(True)
    assert on_home(home)
    home.daemon.server.close()
    for sock in home.daemon.clients:
      sock.close()
    home.daemon = networkd.Networkd()
    home.daemon.step()
    assert not home.ap0 and not home.dnsmasq and not home.rules and not home.forward and "ap0" not in home.supplicants
    home.step(3, (home.wm,))
    assert on_home(home) and not home.wm.is_tethering_active() and home.wm.tethering_band == "a"
    home.wm.set_tethering_active(True)
    assert on_home(home) and home.hotspot_on("ap0")


class TestHotspotSettings:
  def test_restarts_it(self, home):
    home.wm.set_tethering_active(True)
    assert on_home(home)
    home.wm.set_tethering_band("a")
    assert on_home(home) and on_home(home) and home.hotspots[-1][:2] == ("ap0", LAN)
    home.wm.set_tethering_password("another password")
    assert on_home(home) and on_home(home) and home.hotspots[-1] == ("ap0", LAN, networkd.wpa_psk(OWN, "another password"))
    assert home.hotspot_on("ap0") and home.wm.tethering_band == "a" and len(home.hotspots) == 3

  def test_bad_ones(self, home):
    home.wm.set_tethering_band("x")
    home.wm._request("hotspot_band", OWN, "x")
    home.wm.set_tethering_password("short")
    assert on_home(home) and home.wm.tethering_band == "bg" and home.wm.tethering_password == "swagswagcomma"
    assert len(list(home.keyfiles.iterdir())) == 1
    assert [str(e) for e in home.errors] == ["bad hotspot band", "bad hotspot password"]
    home.errors.clear()


# As they are on the C4: NetworkManager's own keyfiles, and those netplan makes from its YAML in /run
NM_HOTSPOT = """[connection]
id=Hotspot
uuid=11111111-1111-1111-1111-111111111111
type=wifi
autoconnect=false
autoconnect-retries=0

[wifi]
band=a
mode=ap
ssid=weedle-ff7d

[wifi-security]
group=ccmp;
key-mgmt=wpa-psk
pairwise=ccmp;
proto=rsn;
psk=my hotspot pass

[ipv4]
address1=192.168.43.1/24
gateway=192.168.43.1
method=shared
never-default=true

[ipv6]
addr-gen-mode=default
method=ignore

[proxy]
"""
NM_OLD_5GHZ = NM_HOTSPOT.replace("id=Hotspot", "id=Hotspot 5GHz").replace("1111-1111-1111", "1111-1111-2222")
NM_OLD_5GHZ = NM_OLD_5GHZ.replace("ff7d", "ff7d-5G").replace("my hotspot", "leftover")
NM_ONEPLUS = """[connection]
id=OnePlus 12
uuid=fae5c5b3-0000-0000-0000-000000000000
type=wifi
metered=1
#Netplan: passthrough setting

[wifi]
ssid=OnePlus 12
mode=infrastructure

[wifi-security]
key-mgmt=wpa-psk
auth-alg=open
psk=oneplus password

[ipv4]
dns-priority=600
method=auto

[ipv6]
method=ignore
"""


class TestSavedNetworks:
  @pytest.mark.parametrize("netplan", [False, True])
  def test_first_boot(self, world, tmp_path, monkeypatch, netplan):
    run_keyfiles, yaml = tmp_path / "run", tmp_path / "netplan"
    monkeypatch.setattr(networkd, "NETPLAN_KEYFILES", run_keyfiles)
    monkeypatch.setattr(networkd, "NETPLAN", yaml)
    run_keyfiles.mkdir()
    yaml.mkdir()
    for text in (NM_HOTSPOT, NM_OLD_5GHZ, NM_ONEPLUS):
      uuid = re.search("uuid=(.*)", text)[1]
      (run_keyfiles / f"netplan-NM-{uuid}-x.nmconnection" if netplan else world.keyfiles / f"{uuid}.nmconnection").write_text(text)
      if netplan:
        (yaml / f"90-NM-{uuid}.yaml").write_text("network:")
    networkd.take_from_networkmanager()
    assert not list(run_keyfiles.iterdir()) and not list(yaml.iterdir())
    files = [networkd.configparser.ConfigParser(interpolation=None) for _ in world.keyfiles.glob("*.nmconnection")]
    for cp, path in zip(files, sorted(world.keyfiles.glob("*.nmconnection")), strict=True):
      cp.read_string(path.read_text())  # what NetworkManager gets back after a rollback
    assert sorted(cp["connection"]["id"] for cp in files) == ["Hotspot", "Hotspot 5GHz", "OnePlus 12"]
    assert all(cp["connection"]["uuid"] and cp["connection"]["type"] == "wifi" and cp["wifi-security"]["psk"] and cp["ipv4"]["method"] for cp in files)

    world.daemon.server.close()
    world.daemon = networkd.Networkd()
    assert world.daemon.hotspot_password == "my hotspot pass" and world.daemon.hotspot_band == "a"
    world.aps = {"OnePlus 12": (2462, "oneplus password")}
    wm = WifiManager()
    wm._tethering_ssid = OWN
    world.step(2, (wm,))
    assert wm.connected_ssid == "OnePlus 12" and wm.current_network_metered == 1
    assert wm._state["saved"] == ["OnePlus 12"] and wm.tethering_password == "my hotspot pass" and wm.tethering_band == "a"

  def test_rollback_after_changes(self, home):
    """The keyfiles as our NetworkManager version reads them: one hotspot profile with this ssid, band, no interface-name"""
    (home.keyfiles / "hotspot.nmconnection").write_text(NM_HOTSPOT)
    home.wm.set_tethering_password("another password")
    home.wm.set_tethering_band("a")
    home.wm.set_current_network_metered(1)
    assert on_home(home) and home.wm.current_network_metered == 1
    saved = {networkd.keyfile_ssid(cp): cp for _, cp in networkd.read_keyfiles()}
    assert set(saved) == {"home", OWN} and len(list(home.keyfiles.glob("*"))) == 2
    hotspot = saved[OWN]
    assert hotspot["wifi"]["band"] == "a" and hotspot["wifi"]["mode"] == "ap" and "channel" not in hotspot["wifi"]
    assert "interface-name" not in hotspot["connection"] and hotspot["connection"]["autoconnect"] == "false"
    assert hotspot["wifi-security"]["psk"] == "another\\spassword" and hotspot["ipv4"]["method"] == "shared"
    assert saved["home"]["connection"]["metered"] == "1"
    assert all(p.stat().st_mode & 0o777 == 0o600 for p in home.keyfiles.iterdir())


PSK = "[WPA2-PSK-CCMP][ESS]"


class TestUnmeteredFirst:
  """Parked on a metered network, change to a saved unmetered one in range"""
  @pytest.fixture
  def phone(self, world):
    world.save("home", "homepassword", mtime=1000)
    world.save("phone", "phonepassword", mtime=2000, connection={"metered": "1"})
    world.aps["phone"] = (2412, "phonepassword")
    world.air = [("phone", 2412, -34, 0, PSK), ("home", LAN, -45, 0, PSK)]
    world.scan_events = True
    world.wm = WifiManager()
    world.wm._tethering_ssid = OWN
    self.park(world)
    return world

  def park(self, world):
    """networkd starts with the saved networks, then the car is off"""
    world.offroad.write_text("0")
    world.daemon.reset("wlan0")
    world.step(2)
    world.supplicants["wlan0"].peer = world.daemon.ctrl.sock.getsockname()  # the fake one sends no events before this
    assert world.client == "phone" and not world.scan_times
    world.offroad.write_text("1")

  def test_changes_after_a_minute(self, phone):
    phone.step(50)
    assert phone.client == "phone"
    phone.step(20)
    assert phone.client == "home" and phone.curls == 1 and len(phone.scan_times) == 2
    assert all(cmd == "SCAN TYPE=ONLY" for _, cmd in phone.scan_times)
    phone.step(3000)
    assert phone.client == "home" and len(phone.scan_times) == 2 and phone.curls == 1  # no scans on an unmetered one
    assert int(os.path.getmtime(f"{phone.keyfiles}/home.nmconnection")) == 1000  # the user's last choice stays

  @pytest.mark.parametrize("state", ["0", None])
  def test_not_while_driving(self, phone, state):
    phone.offroad.write_text(state) if state else phone.offroad.unlink()
    phone.scan_times.clear()
    phone.step(1000)
    assert phone.client == "phone" and not phone.scan_times
    phone.offroad.write_text("1")
    phone.step(70)
    assert phone.client == "home"

  def test_drive_between_looks_starts_over(self, phone):
    phone.step(30)
    phone.offroad.write_text("0")
    phone.step(100)
    phone.offroad.write_text("1")
    phone.step(50)
    assert phone.client == "phone"
    phone.step(20)
    assert phone.client == "home"

  @pytest.mark.parametrize("ap", [("home", LAN, -75, 0, PSK), ("home", LAN, -45, 100, PSK), ("home", LAN, -45, 0, "[ESS]"), ("other", LAN, -45, 0, PSK)],
                           ids=["weak", "gone", "open one of that name", "not saved"])
  def test_not_one(self, phone, ap):
    phone.air = [ap]
    phone.step(60)
    phone.scan_times.clear()
    phone.step(3000)
    assert phone.client == "phone" and len(phone.scan_times) == 10  # every 5 minutes

  def test_the_users_pick_stays_until_it_drops(self, phone):
    phone.step(70)
    assert phone.client == "home"
    phone.wm.activate_connection("phone")
    phone.step(3, (phone.wm,))
    assert phone.client == "phone"
    phone.step(3000)
    assert phone.client == "phone"
    phone.supplicants["wlan0"].current = ""
    phone.step(1)
    phone.supplicants["wlan0"].join_best()
    assert phone.client == "phone"
    phone.step(70)
    assert phone.client == "home"

  @pytest.mark.parametrize("why", ["000", "302", "no curl"])
  def test_no_internet_goes_back(self, phone, why):
    phone.internet = why
    phone.step(64)
    assert phone.client == "home"
    phone.step(20)
    assert phone.client == "phone" and phone.curls == 3
    phone.internet = "204"
    phone.step(1600)
    assert phone.client == "phone"
    phone.step(700)
    assert phone.client == "home"

  @pytest.mark.parametrize("why", ["refuses", "new password"])
  def test_cannot_join_goes_back(self, phone, why):
    asked = []
    phone.wm.add_callbacks(need_auth=asked.append)
    if why == "refuses":
      del phone.aps["home"]
    else:
      phone.aps["home"] = (LAN, "another one")
    phone.step(110, (phone.wm,))
    assert phone.client == "phone" and phone.daemon.ip and "home" in phone.daemon.avoid and not asked

  def test_iphone(self, phone):
    """Not marked metered, but its address says it"""
    phone.save("iphone", "iphonepassword")
    phone.aps["iphone"] = (LAN, "iphonepassword")
    phone.ips["iphone"] = "172.20.10.3"
    phone.air = [("iphone", LAN, -30, 0, PSK)]
    self.park(phone)
    phone.step(80)
    assert phone.client == "phone" and "iphone" in phone.daemon.avoid
    phone.step(5000)
    assert phone.client == "phone" and len([r for r in phone.supplicants["wlan0"].requests if r.startswith("SELECT")]) == 2  # there and back, once
    phone.air = [("home", LAN, -45, 0, PSK)]
    phone.step(400)
    assert phone.client == "home"

  def test_the_faster_one(self, phone):
    phone.save("work", "workpassword")
    phone.aps["work"] = (2437, "workpassword")
    phone.air = [("work", 2437, -40, 0, PSK), ("home", LAN, -50, 0, PSK)]
    self.park(phone)
    phone.step(70)
    assert phone.client == "home"

  def test_keeps_the_hotspot(self, phone):
    phone.wm.set_tethering_active(True)
    phone.step(3, (phone.wm,))
    assert phone.hotspot_on("ap0")
    phone.step(75, (phone.wm,))
    assert phone.client == "home" and phone.hotspot_on("ap0") and phone.wm.is_tethering_active()

  def test_pick_during_the_change_wins(self, phone):
    phone.internet = "000"
    phone.step(63)
    assert phone.client == "home" and phone.daemon.check is not None
    phone.wm.activate_connection("home")
    phone.step(200, (phone.wm,))
    assert phone.client == "home" and phone.daemon.picked

  def test_never_asks_for_a_password(self, phone):
    """Only for a network the user picked"""
    asked = []
    phone.wm.add_callbacks(need_auth=asked.append)
    phone.internet = "000"
    phone.step(63, (phone.wm,))
    assert phone.client == "home"
    phone.aps["phone"] = (2412, "another one")
    phone.step(60, (phone.wm,))
    assert phone.client == "home" and phone.daemon.ip and not asked  # better than none

  def test_drive_starts_while_joining(self, phone):
    home = phone.aps.pop("home")
    phone.step(63)
    assert phone.daemon.attempt is not None and phone.client is None
    phone.offroad.write_text("0")
    phone.step(2)
    assert phone.client == "phone" and phone.daemon.ip and not phone.daemon.avoid  # at once
    phone.aps["home"] = home
    phone.step(500)
    assert phone.client == "phone"

  def test_drive_starts_during_the_check(self, phone):
    phone.internet = "000"
    phone.step(63)
    assert phone.client == "home" and phone.daemon.check is not None
    phone.offroad.write_text("0")
    phone.step(2)
    curls = phone.curls
    assert phone.client == "phone" and phone.daemon.ip and not phone.daemon.avoid
    phone.step(100)
    assert phone.client == "phone" and phone.curls == curls

  def test_offroad_mode_is_not_parked(self, phone):
    (phone.offroad.parent / "OffroadMode").write_text("1")
    phone.step(1000)
    assert phone.client == "phone" and not phone.scan_times

  def test_network_with_the_hotspots_addresses(self, phone):
    phone.ips["home"] = "192.168.43.17"
    phone.ips["phone"] = "10.0.0.2"
    self.park(phone)
    phone.wm.set_tethering_active(True)
    phone.step(200, (phone.wm,))
    assert phone.client == "phone" and "home" in phone.daemon.avoid and phone.hotspot_on("ap0") and phone.wm.is_tethering_active()

  def test_unstable_one_is_avoided(self, phone):
    phone.step(100)
    assert phone.client == "home" and phone.daemon.check is None
    phone.supplicants["wlan0"].current = ""
    phone.step(1)
    phone.supplicants["wlan0"].join_best()
    phone.step(1000)
    assert phone.client == "phone"
    phone.step(1300)
    assert phone.client == "home"
