"""
The last tire pressures card read (tpms_read.py), for the C4 screen and the phone app: which wheel each one is and how
good it is.

WHEELS is the cluster's order on the 2025 CX-5, found on 2026-12-23 by letting air out of one tire at a time. The numbers
belong to the sensors, so tire_rotation.py finds the order again after the wheels are rotated and saves it in ROTATION_PARAM.
"""
import math
from collections import Counter

PARAM = "TirePressures"  # {"psi": [one per WHEELS, None = no reading yet], "t": [wall time of each, None = not known]}
WHEELS = ("front_right", "rear_right", "rear_left", "front_left")

ROTATION_PARAM = "TireRotation"  # tire_rotation.py's state; "order" is one of WHEELS, "front" or "rear" (side not known) per tire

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


def order(rotation) -> tuple[str, ...]:
  """The wheel of each tire from ROTATION_PARAM's value; WHEELS unless it holds two front and two rear tires."""
  o = rotation.get("order") if isinstance(rotation, dict) else None
  if not isinstance(o, list) or not all(isinstance(w, str) for w in o):
    return WHEELS
  axles = [Counter(w for w in o if w.startswith(a)) for a in ("front", "rear")]
  ok = len(o) == len(WHEELS) and all(c in (Counter([a] * 2), Counter([f"{a}_left", f"{a}_right"])) for a, c in zip(("front", "rear"), axles, strict=True))
  return tuple(o) if ok else WHEELS


def set_side(rotation, tire, side) -> dict | None:
  """ROTATION_PARAM's value after the driver said on which side tire (1 to 4) is, its axle's other one gets the other side.
  None unless that side is not known."""
  o = list(order(rotation))
  if type(tire) is not int or not 1 <= tire <= len(o) or side not in ("left", "right") or o[tire - 1] not in ("front", "rear"):
    return None
  axle, other = o[tire - 1], "right" if side == "left" else "left"
  o = [w if w != axle else f"{axle}_{side if i == tire - 1 else other}" for i, w in enumerate(o)]
  return {**rotation, "order": o}


def name(wheel: str, unsure) -> str:
  """For a sentence: "rear left", or "one rear tire" while its side is not known."""
  return f"one {wheel.partition('_')[0]} tire" if wheel in unsure else wheel.replace("_", " ")


def view(saved, rotation=None) -> dict:
  """{"wheels": {wheel: {"psi", "level"}}, "tire": {wheel: 1 to 4}, "unsure": [wheel], "t"} from the two params' values.
  Two tires whose side is not known take their axle's two places and are in "unsure". t is the oldest reading's time (None: not
  known), so no number is older than it says; every psi is None until there was a reading."""
  tires, unsure, places = _tires(saved), [], []
  for w in order(rotation):
    if w in ("front", "rear"):
      w = f"{w}_right" if f"{w}_left" in places else f"{w}_left"
      unsure.append(w)
    places.append(w)
  times = [a for p, a in tires if p is not None]
  return {"wheels": {w: {"psi": p, "level": level(p)} for w, (p, _) in zip(places, tires, strict=True)},
          "tire": {w: i + 1 for i, w in enumerate(places)}, "unsure": unsure,
          "t": min(times) if times and None not in times else None}
