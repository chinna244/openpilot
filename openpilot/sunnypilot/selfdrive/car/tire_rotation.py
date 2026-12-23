"""
Which wheel each tire is on after a rotation (Mazda CX-5 2022). The cluster numbers the sensors and does not know where they
are, so this works it out from what the car measures, one finished drive at a time (tire_rotationd.py):

- front or rear: the front tires get warmer (temperature) and gain more pressure than the rear ones. When that is the other
  way round on SWAP_DRIVES drives more than not, the two pairs changed places.
- left or right: each tire has its own rolling size, seen as the left minus right wheel speed of its axle on straight road.
  A pair takes its difference along to the other axle: the same sign means straight, the opposite sign crossed. The front
  to rear difference is not used, it belongs to the car (weight, driven wheels).

Not clear means not named: such a pair is "front" or "rear" (side not known) and is looked at again on every drive. Not seen:
tires that change sides on the same axle.
"""
import numpy as np

from openpilot.sunnypilot.selfdrive.car.tire_pressure import WHEELS, order

SWAP_DRIVES = 3         # drives with the rear pair warmer, less those with the front pair, and drives needed to name the sides
BASELINE_DRIVES = 8     # drives with the front pair warmer before the opposite means anything,
BASELINE_RATIO = 8      # and this many of them for each one that had the rear pair warmer;
KEEP_RATIO = 3          # with fewer than this the signal is not proven any more
MIN_CELSIUS = 1.0       # front minus rear pair: less than this says nothing
MIN_PSI = 0.1
MIN_SIDE_PCT = (0.05, 0.07)  # left minus right, to name the front and the rear sides: less than this says nothing
SIDE_DRIVES = 5         # the last drives on an axle that give a pair's own difference
KEEP_DRIVES = 30

# one drive's data
MIN_KPH, MAX_STEER_DEG, MAX_ACCEL = 50.0, 3.0, 1.0
MIN_STRAIGHT_S = 30.0
MOVING_KPH = 20.0
MIN_READINGS = 5        # per tire while moving, about 2 min
LAST_READINGS = 3
MAX_PSI_STEP = 0.5      # between two readings: somebody let air in or out


def summarize(t, speeds, t_cs, steer, accel, psi, celsius) -> dict:
  """One drive. speeds: (n, 4) kph, FL FR RL RR at times t; steer and accel at t_cs; psi and celsius: [(t, value)] per tire.
  {"side": [front, rear] left minus right in %, "celsius": [4], "psi": [4] gained}, None for what the drive cannot tell."""
  out: dict = {"side": None, "celsius": None, "psi": None}
  t, speeds = np.asarray(t, float), np.asarray(speeds, float).reshape(-1, 4)
  if len(t) < 2 or len(t_cs) < 2:
    return out
  straight = (speeds.min(axis=1) > MIN_KPH) & (np.abs(np.interp(t, t_cs, steer)) < MAX_STEER_DEG) & (np.abs(np.interp(t, t_cs, accel)) < MAX_ACCEL)
  if straight.sum() * float(np.median(np.diff(t))) >= MIN_STRAIGHT_S:
    v = speeds[straight]
    d = (v / v.mean(axis=1, keepdims=True)).mean(axis=0) * 100
    out["side"] = [round(float(d[0] - d[1]), 4), round(float(d[2] - d[3]), 4)]

  mean = speeds.mean(axis=1)
  def moving(tires):
    kept = [[x for a, x in one if np.interp(a, t, mean) > MOVING_KPH] for one in tires]
    return kept if len(kept) == len(WHEELS) and all(len(x) >= MIN_READINGS for x in kept) else None
  if (c := moving(celsius)) is not None:
    out["celsius"] = [round(float(np.mean(x[-LAST_READINGS:])), 1) for x in c]
  if (p := moving(psi)) is not None and all(np.abs(np.diff(x)).max() <= MAX_PSI_STEP for x in p):
    out["psi"] = [round(float(np.mean(x[-LAST_READINGS:]) - x[0]), 2) for x in p]
  return out


def _pair_heat(drive: dict, key: str, wheels) -> float | None:
  """Front minus rear pair, None when the drive has none."""
  x = drive.get(key)
  if x is None:
    return None
  front = [v for v, w in zip(x, wheels, strict=True) if w.startswith("front")]
  rear = [v for v, w in zip(x, wheels, strict=True) if w.startswith("rear")]
  return float(np.mean(front) - np.mean(rear))


def _zone(drives: list[dict]) -> tuple[int, int]:
  """(score, index of its first drive) of the votes for a swap: up with each one, down to 0 with each one against."""
  score, start = 0, len(drives)
  for i, d in enumerate(drives):
    if d["vote"] is not None:
      start = i if score == 0 else start
      score = score + 1 if d["vote"] else max(0, score - 1)
  return score, start if score else len(drives)


def _signs(drives: list[dict], wheels) -> list[list[bool | None]]:
  """For temperature and pressure: True for each drive with the front pair warmer, False with the rear pair, None unclear."""
  heat = [[_pair_heat(d, key, wheels) for d in drives] for key in ("celsius", "psi")]
  return [[None if h is None or abs(h) < least else h > 0 for h in one] for one, least in zip(heat, (MIN_CELSIUS, MIN_PSI), strict=True)]


def _votes(drives: list[dict], wheels, proven: list[bool]) -> list[bool | None]:
  """For a swap or against it on each drive, None when the proven signals say nothing or disagree."""
  out = []
  for signs in zip(*_signs(drives, wheels), strict=True):
    said = {x for x, ok in zip(signs, proven, strict=True) if ok} - {None}
    out.append(False in said if len(said) == 1 else None)
  return out


def _side(drives: list[dict], axle: int, least: float) -> float | None:
  """The axle's left minus right difference over the last of these drives that have one, None when it is under least,
  changes sign or is not known."""
  x = [d["side"][axle] for d in drives if d.get("side") is not None][-SIDE_DRIVES:]
  if len(x) < SWAP_DRIVES or abs(m := float(np.median(x))) < least or not all(v * m > 0 for v in x):
    return None
  return m


def _remember_pairs(state: dict, before: list[dict]) -> None:
  """Keep what tells the two tires of each axle apart, measured on the drives before a swap. A pair without a side keeps what
  was known of it from earlier."""
  for axle, here in enumerate(("front", "rear")):
    side = _side(before, axle, MIN_SIDE_PCT[1 - axle])  # it is compared on the other axle
    if side is not None and here not in state["order"]:
      left, right = state["order"].index(f"{here}_left"), state["order"].index(f"{here}_right")
      state["pairs"] = [p for p in state["pairs"] if left not in p[:2]] + [[left, right, side]]


def _name_sides(state: dict) -> None:
  for axle, here in enumerate(("front", "rear")):
    if here not in state["order"]:
      continue
    now = _side(state["drives"], axle, MIN_SIDE_PCT[axle])
    pair = next((p for p in state["pairs"] if state["order"][p[0]] == here), None)
    if now is None or pair is None:
      continue
    left, right, was = pair
    if was * now < 0:
      left, right = right, left
    state["order"][left], state["order"][right] = f"{here}_left", f"{here}_right"


def new_state(saved=None) -> dict:
  """The saved state, or a fresh one when it is not usable."""
  fresh = {"order": list(order(saved)), "drives": [], "pairs": [], "proven": [False, False], "seen": []}
  if not isinstance(saved, dict) or saved.get("order") != fresh["order"] or not all(isinstance(saved.get(k), list) for k in fresh):
    return fresh
  return {k: list(saved[k]) for k in fresh}


def update(state: dict, drive: dict) -> dict:
  """The state after one more drive (summarize)."""
  state = {k: list(v) for k, v in state.items()}
  # which signals can be trusted, from the drives that are not already in doubt
  _, start = _zone(state["drives"])
  for i, signs in enumerate(_signs(state["drives"][:start], state["order"])):
    warm, cold = signs.count(True), signs.count(False)
    state["proven"][i] = warm >= KEEP_RATIO * cold if state["proven"][i] else warm >= max(BASELINE_DRIVES, BASELINE_RATIO * cold)
  vote, = _votes([drive], state["order"], state["proven"])
  state["drives"] = [*state["drives"], {**drive, "vote": vote}][-KEEP_DRIVES:]

  score, start = _zone(state["drives"])
  if score >= SWAP_DRIVES:
    # single votes can be wrong: the old wheels are sure up to the third last drive with the front pair warmer, the new ones
    # from the second vote for the swap; the wheel speeds in between are not used
    against = [i for i, vote in enumerate(_votes(state["drives"][:start], state["order"], state["proven"])) if vote is False]
    _remember_pairs(state, state["drives"][:against[-3] + 1] if len(against) > 2 else [])
    state["order"] = ["rear" if w.startswith("front") else "front" for w in state["order"]]
    new = [i for i, d in enumerate(state["drives"]) if d["vote"] and i >= start][1]
    state["drives"] = [{**d, "vote": None, "side": d.get("side") if i >= new else None} for i, d in enumerate(state["drives"]) if i >= start]
  _name_sides(state)
  return state
