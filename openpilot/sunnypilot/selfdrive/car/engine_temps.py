"""
Engine oil and transmission fluid temperature of the Mazda CX-5, for the phone app's Vehicle page (UDS 0x22 reads, like
tpms_read.py). card asks every PERIOD_S along with its other frames; the app reads the answers off the CAN bus itself
(settings_web/vehicle_live.py), so nothing is saved here. The panda lets out these two exact requests and nothing else to
the engine and transmission computers (mazda_temps_tx in opendbc's mazda_fork.h).

Both computers answer openpilot's version query on this bus at every start (PW67 / PW66). The two reads and their scale are
from the OBDb list, with recorded 2025 CX-5 replies.
"""
from opendbc.car.can_definitions import CanData
from opendbc.car.mazda.values import CAR
from openpilot.common.swaglog import cloudlog

BUS = 0
OIL, TRANS = "oil", "trans"
READS = {TRANS: (0x7E1, 0x1E1C), OIL: (0x7E0, 0x1310)}  # request address (the answer comes 8 above), DID
PERIOD_S = 5.0
REPLY_S = 0.5
MAX_MISSES = 3  # in a row without the value, then that computer is not asked again until the next start


def request(name: str) -> CanData:
  addr, did = READS[name]
  return CanData(addr, bytes([0x03, 0x22, did >> 8, did & 0xFF, 0, 0, 0, 0]), BUS)


def parse_reply(addr: int, dat: bytes) -> tuple[str, float] | None:
  """(name, Celsius) when the frame answers one of the two reads."""
  for name, (tx, did) in READS.items():
    if addr == tx + 8 and len(dat) >= 6 and dat[0] == 5 and dat[1] == 0x62 and (dat[2] << 8 | dat[3]) == did:
      raw = dat[4] << 8 | dat[5]
      return name, raw / 100 - 40 if name == OIL else (raw - 0x10000 if raw & 0x8000 else raw) / 16
  return None


class EngineTempsPoller:
  """One request in flight at a time. card calls recv with every CAN batch and send with every sendcan; neither raises."""

  def __init__(self, car_fingerprint: str, replay: bool = False):
    self.misses = dict.fromkeys(READS, 0) if car_fingerprint == CAR.MAZDA_CX5_2022 and not replay else {}  # who is still asked
    self.round: list[str] = []   # still to ask in this round
    self.asked: str | None = None  # in flight
    self.sent_t = 0.0
    self.next_t = 0.0

  def recv(self, can_list) -> None:
    if self.asked is None:
      return
    try:
      for _, frames in can_list:
        for addr, dat, src in frames:
          if src == BUS and self.asked is not None and addr == READS[self.asked][0] + 8:
            reply = parse_reply(addr, dat)
            if reply is not None:
              self._done(True)
            elif len(dat) >= 4 and dat[0] == 3 and dat[1] == 0x7F and dat[2] == 0x22 and dat[3] != 0x78:  # refused
              self._done(False)
    except Exception:
      self._fail()

  def send(self, now: float) -> list[CanData]:
    if not self.misses:
      return []
    try:
      if self.asked is not None:
        if now - self.sent_t < REPLY_S:
          return []
        self._done(False)
      if not self.round and now >= self.next_t:
        self.round, self.next_t = list(self.misses), now + PERIOD_S
      if not self.round:
        return []
      name = self.round.pop(0)
      msg = request(name)
      self.asked, self.sent_t = name, now
      return [msg]
    except Exception:
      self._fail()
      return []

  def _done(self, answered: bool) -> None:
    name, self.asked = self.asked, None
    self.misses[name] = 0 if answered else self.misses[name] + 1
    if self.misses[name] >= MAX_MISSES:
      del self.misses[name]
      cloudlog.event("engine_temps no answer", read=name)

  def _fail(self) -> None:
    self.misses, self.round, self.asked = {}, [], None
    cloudlog.exception("engine_temps failed, off until the next start")
