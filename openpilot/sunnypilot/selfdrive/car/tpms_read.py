"""
One read of the four tire pressures from the Mazda instrument cluster at each drive start (UDS 0x22, 0x720 -> 0x728).

card calls it right after fingerprinting, while pandad still holds the panda in ELM327: once the Mazda safety mode is set
these frames are blocked. Read only, at most BUDGET_S, and it never raises: with no answer the drive starts as without it.
The raw frames are in the rlog (sendcan and can); the tpms_read event has them decoded. Tires are numbered 1-4 because the
cluster's order is not matched to the wheels yet, and the DIDs come from other Mazdas, not confirmed on this one.
"""
import time

from opendbc.car.can_definitions import CanData, CanRecvCallable, CanSendCallable
from opendbc.car.mazda.values import CAR
from openpilot.common.swaglog import cloudlog

TX_ADDR, RX_ADDR, BUS = 0x720, 0x728, 0
DIDS = (0x2A05, 0x2A06, 0x2A07, 0x2A08)
KPA_PER_COUNT = 1.373
KPA_PER_PSI = 6.894757

BUDGET_S = 0.5   # all four together
REPLY_S = 0.15   # one answer; the cluster answers tester present within about 0.06 s in the logged firmware queries


def parse_reply(dat: bytes, did: int) -> tuple[str, int] | None:
  """("raw", count), ("refused", NRC), or None when the frame is not the final answer to this DID."""
  if len(dat) >= 5 and dat[0] == 4 and dat[1] == 0x62 and (dat[2] << 8 | dat[3]) == did:
    return "raw", dat[4]
  if len(dat) >= 4 and dat[0] == 3 and dat[1] == 0x7F and dat[2] == 0x22 and dat[3] != 0x78:  # 0x78: answer still coming
    return "refused", dat[3]
  return None


def _ask(can_recv: CanRecvCallable, can_send: CanSendCallable, did: int, deadline: float) -> tuple[str, int] | None:
  can_recv()  # drop what came before the request
  can_send([CanData(TX_ADDR, bytes([0x03, 0x22, did >> 8, did & 0xFF, 0, 0, 0, 0]), BUS)])
  end = min(time.monotonic() + REPLY_S, deadline)
  while time.monotonic() < end:
    for packet in can_recv(wait_for_one=True):
      for msg in packet:
        if msg.address == RX_ADDR and msg.src == BUS:
          reply = parse_reply(msg.dat, did)
          if reply is not None:
            return reply
  return None


def read_tpms(can_recv: CanRecvCallable, can_send: CanSendCallable, car_fingerprint: str) -> list[float | None] | None:
  """psi per tire 1-4 (None: no pressure for it), or None when this car is not asked."""
  if car_fingerprint != CAR.MAZDA_CX5_2022:
    return None
  psi: list[float | None] = [None] * len(DIDS)
  try:
    start = time.monotonic()
    replies: list[tuple[str, int] | None] = []
    for i, did in enumerate(DIDS):
      if time.monotonic() - start >= BUDGET_S:
        break
      reply = _ask(can_recv, can_send, did, start + BUDGET_S)
      replies.append(reply)
      if reply is None:
        break  # a silent cluster is not asked again
      if reply[0] == "raw":
        psi[i] = round(reply[1] * KPA_PER_COUNT / KPA_PER_PSI, 1)
    cloudlog.event("tpms_read", psi=psi, replies=replies, took=round(time.monotonic() - start, 3))
  except Exception:
    cloudlog.exception("tpms_read failed")
  return psi
