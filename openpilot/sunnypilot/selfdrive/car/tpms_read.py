"""
The four tire pressures from the Mazda instrument cluster while driving (UDS 0x22, 0x720 -> 0x728), logged only.

The cluster has them but does not broadcast them. Every PERIOD_S card sends one read per tire along with its other
frames and picks the answer up from the CAN it reads anyway, so nothing waits for the cluster. The panda lets out these
four exact requests and nothing else to the cluster (mazda_tpms_tx in opendbc's mazda_fork.h).

Seen parked on a 2025 CX-5: each request answered with one byte within 0.02 s, all 0 (sensors asleep). KPA_PER_COUNT is
from other Mazdas. Tires are numbered 1-4: the cluster's order is not matched to the wheels yet.
"""
from opendbc.car.can_definitions import CanData
from opendbc.car.mazda.values import CAR
from openpilot.common.swaglog import cloudlog

TX_ADDR, RX_ADDR, BUS = 0x720, 0x728, 0
DIDS = (0x2A05, 0x2A06, 0x2A07, 0x2A08)
KPA_PER_COUNT = 1.373
KPA_PER_PSI = 6.894757

PERIOD_S = 30.0     # the sensors themselves report about once a minute
REPLY_S = 0.5
MAX_MISSES = 3      # rounds in a row without one pressure, then no more requests until the next start


def request(did: int) -> CanData:
  return CanData(TX_ADDR, bytes([0x03, 0x22, did >> 8, did & 0xFF, 0, 0, 0, 0]), BUS)


def parse_reply(dat: bytes, did: int) -> tuple[str, int] | None:
  """("raw", count), ("refused", NRC), or None when the frame is not the final answer to this DID."""
  if len(dat) >= 5 and dat[0] == 4 and dat[1] == 0x62 and (dat[2] << 8 | dat[3]) == did:
    return "raw", dat[4]
  if len(dat) >= 4 and dat[0] == 3 and dat[1] == 0x7F and dat[2] == 0x22 and dat[3] != 0x78:  # 0x78: answer still coming
    return "refused", dat[3]
  return None


class TpmsPoller:
  """One request in flight at a time. card calls recv with every CAN batch and send with every sendcan; neither raises."""

  def __init__(self, car_fingerprint: str, replay: bool = False):
    self.active = car_fingerprint == CAR.MAZDA_CX5_2022 and not replay
    self.replies: list[tuple[str, int] | None] = []  # this round's, in DIDS order
    self.sent_t: float | None = None                 # when the request in flight went out
    self.next_t = 0.0                                # when the next round starts
    self.misses = 0

  def recv(self, can_list) -> None:
    if self.sent_t is None:
      return
    try:
      for _, frames in can_list:
        for addr, dat, src in frames:
          if addr == RX_ADDR and src == BUS and self.sent_t is not None:
            reply = parse_reply(dat, DIDS[len(self.replies)])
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
      if len(self.replies) == len(DIDS) or None in self.replies:  # a silent cluster is not asked for the other tires
        self._round_done()
      if not self.active or (not self.replies and now < self.next_t):
        return []
      if not self.replies:
        self.next_t = now + PERIOD_S
      self.sent_t = now
      return [request(DIDS[len(self.replies)])]
    except Exception:
      self._fail()
      return []

  def _answered(self, reply: tuple[str, int] | None) -> None:
    self.replies.append(reply)
    self.sent_t = None

  def _round_done(self) -> None:
    psi = [round(r[1] * KPA_PER_COUNT / KPA_PER_PSI, 1) if r is not None and r[0] == "raw" else None for r in self.replies]
    self.misses = 0 if any(p is not None for p in psi) else self.misses + 1
    self.active = self.misses < MAX_MISSES
    cloudlog.event("tpms_read", psi=psi, replies=self.replies, active=self.active)
    self.replies = []

  def _fail(self) -> None:
    self.active, self.sent_t = False, None
    cloudlog.exception("tpms_read failed, off until the next start")
