"""
The last tire pressures card read (tpms_read.py), for the C4 screen and the phone app: which wheel each one is and how
good it is.

WHEELS is the cluster's order on the 2025 CX-5, found on 2026-12-23 by letting air out of one tire at a time. It has to
be found again after the wheels are rotated.
"""
import math

PARAM = "TirePressures"  # {"psi": [one per WHEELS, None = no reading yet], "t": [wall time of each, None = not known]}
WHEELS = ("front_right", "rear_right", "rear_left", "front_left")

LOW_PSI = 32.0        # below: orange
VERY_LOW_PSI = 30.0   # below: red, and a phone notification


def level(psi: float | None) -> str | None:
  if psi is None:
    return None
  return "very_low" if psi < VERY_LOW_PSI else "low" if psi < LOW_PSI else "good"


def _tires(saved) -> list[tuple[float | None, float | None]]:
  """(psi, t) per WHEELS from the param's value, whatever is in it."""
  def number(x) -> float | None:
    return float(x) if isinstance(x, int | float) and math.isfinite(x) and x > 0 else None
  n = len(WHEELS)
  psi, t = (saved.get("psi"), saved.get("t")) if isinstance(saved, dict) else (None, None)
  if not isinstance(psi, list) or len(psi) != n:
    return [(None, None)] * n
  if not isinstance(t, list) or len(t) != n:
    t = [None] * n
  return [(number(p), number(a) if number(p) is not None else None) for p, a in zip(psi, t, strict=True)]


def merge(saved, psi: list[float | None], t: float | None) -> dict:
  """The param's next value: a tire without a reading this time keeps its last one, with that one's time."""
  tires = [(p, t) if p else old for p, old in zip(psi, _tires(saved), strict=True)]
  return {"psi": [p for p, _ in tires], "t": [a for _, a in tires]}


def view(saved) -> dict:
  """{"wheels": {wheel: {"psi", "level"}}, "t"} from the param's value. t is the oldest reading's time (None: not known), so
  no number is older than it says; every psi is None until there was a reading."""
  tires = _tires(saved)
  times = [a for p, a in tires if p is not None]
  return {"wheels": {w: {"psi": p, "level": level(p)} for w, (p, _) in zip(WHEELS, tires, strict=True)},
          "t": min(times) if times and None not in times else None}
