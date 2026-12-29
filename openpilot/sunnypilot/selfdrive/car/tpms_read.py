"""
The four tire pressures from the Mazda instrument cluster while driving (UDS 0x22, 0x720 -> 0x728): logged, and saved for the
C4 screen and the phone app (tire_pressure.py), with the tire temperatures of the same round.

The cluster has them but does not broadcast them. Every PERIOD_S card sends its reads, one at a time, along with its other
frames and picks the answer up from the CAN it reads anyway, so nothing waits for the cluster. The panda lets out these
eight exact requests and nothing else to the cluster (mazda_tpms_read_ok in opendbc's mazda.h).

Seen on a 2025 CX-5: each request answered with one byte within 0.02 s, 0 until the car has rolled (sensors asleep).
KPA_PER_COUNT and 0xFF for "no reading" are from other Mazdas. The temperatures (count - 50 C) fit this car in 11 drives: within
4 C of the outside temperature at the start of 9 of them, and 1 to 1.5 psi more for each 10 F while the tires warm up. A cluster without
temperatures is soon only asked for the pressures. tire_pressure.WHEELS has the order.
"""
from collections.abc import Callable

from opendbc.car.can_definitions import CanData
from opendbc.car.mazda.values import CAR
from openpilot.common.swaglog import cloudlog

TX_ADDR, RX_ADDR, BUS = 0x720, 0x728, 0
DIDS = (0x2A05, 0x2A06, 0x2A07, 0x2A08)
TEMP_DIDS = (0x2A0A, 0x2A0B, 0x2A0C, 0x2A0D)  # same tires, same order
KPA_PER_COUNT = 1.373
KPA_PER_PSI = 6.894757
NO_READING = 0xFF

PERIOD_S = 30.0     # the sensors themselves report about once a minute
REPLY_S = 0.5
MAX_MISSES = 3      # rounds in a row without one answer, then no more requests until the next start


def request(did: int) -> CanData:
  return CanData(TX_ADDR, bytes([0x03, 0x22, did >> 8, did & 0xFF, 0, 0, 0, 0]), BUS)


def to_psi(reply: tuple[str, int] | None) -> float | None:
  if reply is None or reply[0] != "raw" or reply[1] == NO_READING:
    return None
  return round(reply[1] * KPA_PER_COUNT / KPA_PER_PSI, 1)


def to_celsius(reply: tuple[str, int] | None) -> int | None:
  return reply[1] - 50 if reply is not None and reply[0] == "raw" and reply[1] not in (0, NO_READING) else None


def parse_reply(dat: bytes, did: int) -> tuple[str, int] | None:
  """("raw", count), ("refused", NRC), or None when the frame is not the final answer to this DID."""
  if len(dat) >= 5 and dat[0] == 4 and dat[1] == 0x62 and (dat[2] << 8 | dat[3]) == did:
    return "raw", dat[4]
  if len(dat) >= 4 and dat[0] == 3 and dat[1] == 0x7F and dat[2] == 0x22 and dat[3] != 0x78:  # 0x78: answer still coming
    return "refused", dat[3]
  return None


class TpmsPoller:
  """One request in flight at a time. card calls recv with every CAN batch and send with every sendcan; neither raises."""

  def __init__(self, car_fingerprint: str, replay: bool = False, save: Callable[[list[float | None], list[int | None]], None] | None = None):
    self.active = car_fingerprint == CAR.MAZDA_CX5_2022 and not replay
    self.replies: list[tuple[str, int] | None] = []  # this round's, in dids order
    self.dids = DIDS + TEMP_DIDS
    self.temp_misses = 0
    self.sent_t: float | None = None                 # when the request in flight went out
    self.next_t = 0.0                                # when the next round starts
    self.misses = 0
    self.save = save                                 # gets a round's pressures and temperatures, None for a tire without one

  def recv(self, can_list) -> None:
    if self.sent_t is None:
      return
    try:
      for _, frames in can_list:
        for addr, dat, src in frames:
          if addr == RX_ADDR and src == BUS and self.sent_t is not None:
            reply = parse_reply(dat, self.dids[len(self.replies)])
            if reply is not None:
              self._answered(reply)
    except Exception:
      self._fail()

  def send(self, now: float) -> list[CanData]:
    if not self.active:
      return []
    try:
      if self.sent_t is not None:
        if now - self.sent_t < REPLY_S:
          return []
        self._answered(None)
      if len(self.replies) == len(self.dids) or None in self.replies:  # a silent cluster is not asked for the other tires
        self._round_done()
      if not self.active or (not self.replies and now < self.next_t):
        return []
      if not self.replies:
        self.next_t = now + PERIOD_S
      self.sent_t = now
      return [request(self.dids[len(self.replies)])]
    except Exception:
      self._fail()
      return []

  def _answered(self, reply: tuple[str, int] | None) -> None:
    self.replies.append(reply)
    self.sent_t = None

  def _round_done(self) -> None:
    pressures, temps = self.replies[:len(DIDS)], self.replies[len(DIDS):]
    psi = [to_psi(r) for r in pressures]
    self.misses = 0 if any(r is not None and r[0] == "raw" for r in pressures) else self.misses + 1
    if temps:
      self.temp_misses = 0 if any(r is not None and r[0] == "raw" for r in temps) else self.temp_misses + 1
      if self.temp_misses >= MAX_MISSES:
        self.dids = DIDS
    self.active = self.misses < MAX_MISSES
    celsius = [to_celsius(r) for r in temps]
    cloudlog.event("tpms_read", psi=psi, celsius=celsius, replies=self.replies, active=self.active)
    self.replies = []
    if self.save is not None and any(psi):  # nothing new when all are asleep
      self.save([p or None for p in psi] + [None] * (len(DIDS) - len(psi)), celsius + [None] * (len(DIDS) - len(celsius)))

  def _fail(self) -> None:
    self.active, self.sent_t = False, None
    cloudlog.exception("tpms_read failed, off until the next start")
