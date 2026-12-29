#!/usr/bin/env python3
"""Add or delete a Wi-Fi AP interface next to wlan0, so a hotspot runs while wlan0 stays a client.

The device has no `iw`, so this talks nl80211 over a raw generic netlink socket. stdlib only:
networkd runs it as root with `python3 -IB wifi_ap_iface.py add|del <ifname>`.
"""
import os
import socket
import struct
import subprocess
import sys

NETLINK_GENERIC = 16
GENL_ID_CTRL = 16
CTRL_CMD_GETFAMILY = 3
CTRL_ATTR_FAMILY_ID = 1
CTRL_ATTR_FAMILY_NAME = 2
NLM_F_REQUEST = 0x1
NLM_F_ACK = 0x4
NLMSG_ERROR = 2

NL80211_CMD_NEW_INTERFACE = 7
NL80211_CMD_DEL_INTERFACE = 8
NL80211_ATTR_IFINDEX = 3
NL80211_ATTR_IFNAME = 4
NL80211_ATTR_IFTYPE = 5
NL80211_IFTYPE_AP = 3

STATION_IFACE = "wlan0"


def nlattr(attr_type: int, payload: bytes) -> bytes:
  return struct.pack("HH", 4 + len(payload), attr_type) + payload + b"\0" * (-len(payload) % 4)


def parse_attrs(data: bytes) -> dict[int, bytes]:
  attrs, off = {}, 0
  while off + 4 <= len(data):
    length, attr_type = struct.unpack_from("HH", data, off)
    if length < 4:
      break
    attrs[attr_type & 0x3fff] = data[off + 4:off + length]
    off += (length + 3) & ~3
  return attrs


def genl_msg(family: int, cmd: int, payload: bytes, seq: int) -> bytes:
  body = struct.pack("BBH", cmd, 1, 0) + payload
  return struct.pack("IHHII", 16 + len(body), family, NLM_F_REQUEST | NLM_F_ACK, seq, 0) + body


def new_interface_payload(parent_ifindex: int, ifname: str) -> bytes:
  return (nlattr(NL80211_ATTR_IFINDEX, struct.pack("I", parent_ifindex)) +
          nlattr(NL80211_ATTR_IFNAME, ifname.encode() + b"\0") +
          nlattr(NL80211_ATTR_IFTYPE, struct.pack("I", NL80211_IFTYPE_AP)))


def _request(sock: socket.socket, family: int, cmd: int, payload: bytes, seq: int) -> dict[int, bytes]:
  """Send one request, return the attributes of its reply (if any); raise OSError on a netlink error."""
  sock.settimeout(5)  # networkd waits for this
  sock.send(genl_msg(family, cmd, payload, seq))
  reply: dict[int, bytes] = {}
  while True:
    data, off = sock.recv(65536), 0
    while off + 16 <= len(data):
      length, msg_type, _, msg_seq, _ = struct.unpack_from("IHHII", data, off)
      if msg_seq == seq:
        if msg_type == NLMSG_ERROR:
          err = struct.unpack_from("i", data, off + 16)[0]
          if err:
            raise OSError(-err, os.strerror(-err))
          return reply
        reply = parse_attrs(data[off + 20:off + length])
      off += (length + 3) & ~3


def _nl80211(sock: socket.socket) -> int:
  attrs = _request(sock, GENL_ID_CTRL, CTRL_CMD_GETFAMILY, nlattr(CTRL_ATTR_FAMILY_NAME, b"nl80211\0"), 1)
  return struct.unpack("H", attrs[CTRL_ATTR_FAMILY_ID][:2])[0]


def ap_mac(station_mac: str, ifname: str) -> str:
  """Locally administered MAC, unique per AP interface, derived from the station MAC."""
  b = bytearray(int(x, 16) for x in station_mac.split(":"))
  b[0] |= 0x02
  b[5] ^= 0x10 + int(ifname[2:] or 0)
  return ":".join(f"{x:02x}" for x in b)


def _mac(ifname: str) -> str:
  with open(f"/sys/class/net/{ifname}/address") as f:
    return f.read().strip()


def add_ap(ifname: str) -> None:
  if os.path.exists(f"/sys/class/net/{ifname}"):
    return
  with socket.socket(socket.AF_NETLINK, socket.SOCK_RAW, NETLINK_GENERIC) as sock:
    sock.bind((0, 0))
    _request(sock, _nl80211(sock), NL80211_CMD_NEW_INTERFACE, new_interface_payload(socket.if_nametoindex(STATION_IFACE), ifname), 2)
  # the driver may hand the new interface wlan0's MAC; two interfaces with one MAC confuse clients and DHCP
  if _mac(ifname) == _mac(STATION_IFACE):
    subprocess.run(["ip", "link", "set", "dev", ifname, "address", ap_mac(_mac(STATION_IFACE), ifname)], check=True)


def del_ap(ifname: str) -> None:
  if ifname == STATION_IFACE or not os.path.exists(f"/sys/class/net/{ifname}"):
    return
  with socket.socket(socket.AF_NETLINK, socket.SOCK_RAW, NETLINK_GENERIC) as sock:
    sock.bind((0, 0))
    _request(sock, _nl80211(sock), NL80211_CMD_DEL_INTERFACE, nlattr(NL80211_ATTR_IFINDEX, struct.pack("I", socket.if_nametoindex(ifname))), 2)


def main(argv: list[str]) -> int:
  if len(argv) != 3 or argv[1] not in ("add", "del") or not (argv[2].startswith("ap") and argv[2][2:].isdigit()):
    print("usage: wifi_ap_iface.py add|del ap<N>", file=sys.stderr)
    return 2
  try:
    (add_ap if argv[1] == "add" else del_ap)(argv[2])
  except (OSError, subprocess.CalledProcessError) as e:
    print(f"{argv[1]} {argv[2]} failed: {e}", file=sys.stderr)
    return 1
  return 0


if __name__ == "__main__":
  sys.exit(main(sys.argv))
