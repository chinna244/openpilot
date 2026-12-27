"""
V6 -> V6.1 straight, and V6.1 -> stock, on the simulated unit with the real images and the shipped patches, as the car's transport (hardware).
EPS_V6_CARLIKE: V6.1; EPS_V6_TODAY: the V6 the car holds. Nothing here is a flash of a real EPS.
"""
import json
import os

import pytest

from openpilot.sunnypilot.system.eps_flash import patch as P, session as S, vbf as V, view
from openpilot.sunnypilot.system.eps_flash.tests import test_eps_flash_v6_real as X

TODAY = os.environ.get("EPS_V6_TODAY", "")
pytestmark = [X.pytestmark, pytest.mark.skipif(not os.path.isfile(TODAY), reason="EPS_V6_TODAY not set")]
images = X.images
SHIPPED = [p for _, p in S.load_patches(S.PATCH_DIRS[:1])]
PINS = (S.V6_RESULT_SHA256, S.V6_EARLIER_SHA256)
BLOCKS = list(S.V6_STEP_BLOCKS)


@pytest.fixture
def car(tmp_path, monkeypatch, images):
  with open(TODAY, "rb") as f:
    today = f.read()

  def make(holds="today"):
    c = X.Real(tmp_path, monkeypatch, "v52" if holds == "v52" else "v6")
    monkeypatch.setattr(S, "V6_EARLIER_SHA256", PINS[1])
    assert S.V6_RESULT_SHA256 == PINS[0]
    c.give(SHIPPED)
    c.img["today"], c.sha["today"] = today, P.sha256(today)
    c.eps.images.append(today)
    c.eps.hardware = True
    st = c.d.store()
    if holds != "v52":
      c.eps.flash[:] = c.img[holds]
      # the car's own journal of 2026-12-25, and its empty record of refusals
      st.set_journal({"direction": "update", "phase": "done", "source_sha256": c.sha["v52"], "target_sha256": c.sha[holds], "prior_sha256": c.sha["v52"],
                      "target_f188": V.part_number(c.img[holds]), "before_v6_sha256": c.sha["v52"], "clean_before": True, "resume": False})
      with open(os.path.join(st.unit_dir, "v6_refusals.json"), "w") as f:
        f.write("[]")
    c.eps.reset()
    c.d._run("identify")
    return c
  return make


def whole(c) -> str | None:
  return next((n for n in ("stock", "v52", "today", "v6") if bytes(c.eps.flash) == c.img[n]), None)


def to_stock(c) -> bool:
  for _ in range(6):
    if whole(c) == "stock" and not c.eps.writ:
      return True
    c.recover()
    offers = c.page()[1]
    if whole(c) != "stock" and {"check", "restore_stock"} & set(offers):
      c.tap("check" if "check" in offers else "restore_stock")
  return whole(c) == "stock"


def test_straight_from_v6(car):
  c = car()
  assert c.start_v6(), c.d.result
  assert whole(c) == "v6" and c.eps.tried == [0x50000, *[a for a in c.eps.tried if a != 0x50000]] and sorted(c.eps.tried) == BLOCKS and not c.locked
  assert to_stock(c) and c.install_v52() and whole(c) == "v52"
  assert c.start_v6() and whole(c) == "v6", c.d.result


def test_from_v52_as_before(car):
  c = car("v52")
  assert c.start_v6() and whole(c) == "v6", c.d.result


def test_the_page(car):
  c = car()
  offers = c.d.snapshot()["offers"]
  assert offers["v6"] and offers["v6_why"] is None and "update_v6" in c.page()[1] and view.offered_name(c.d.snapshot()) == "V6.1"
  assert view.release_name(S.V6_RESULT_SHA256) == view.V6_NAME


def test_the_page_on_v61(car):
  c = car("v6")
  assert not c.d.snapshot()["offers"].get("v6") and "update_v6" not in c.page()[1] and "restore_stock" in c.page()[1]
  assert not c.start_v6() and not c.eps.tried and whole(c) == "v6"


def test_the_pair_alone(car):
  """One byte anywhere else in the source or in the target, and it is not this step."""
  a, b = car().img["today"], X.IMG["v6"]
  old, new = ({"build": S.A.V6_BUILD, "result_sha256": s} for s in S.V6_STEP)
  assert S.v6_change_outside(old, new, a, b) is None
  diff = [i for i in range(len(a)) if a[i] != b[i]]
  assert len(diff) == 36 and all(any(lo <= i < hi for lo, hi in S.V6_STEP_RANGES) for i in diff)
  assert S.v6_change_outside(new, old, b, a) is not None                                   # never back
  for img in (a, b):
    for at in (0x57565, 0x4C000, S.L.APP_TABLE[0] + 1, S.L.CAL6[0] + 40):
      x = bytearray(img)
      x[at] ^= 1
      assert S.v6_change_outside(old, new, *((bytes(x), b) if img is a else (a, bytes(x)))) is not None


@pytest.mark.parametrize("comma", [False, True])
@pytest.mark.parametrize("kind", ["announced", "half", "written", "erased", "saved"])
@pytest.mark.parametrize("block", BLOCKS)
def test_the_way_there_is_cut(car, block, kind, comma):
  c = car()
  c.cut_at(kind, block, comma)
  c.run("update")
  c.recover()
  assert whole(c) in ("today", "v6", "stock") and not c.eps.writ, c.d.result
  assert to_stock(c), (c.page(), c.d.result)
  assert c.install_v52() and whole(c) == "v52"


@pytest.mark.parametrize("comma", [False, True])
@pytest.mark.parametrize("kind", ["whole", "running", "restarted"])
def test_cut_at_the_end(car, kind, comma):
  c = car()
  c.cut_at(kind, None, comma)
  cut = c.eps.on_request
  c.eps.on_request = lambda req: cut(req) if len(c.eps.tried) == len(BLOCKS) else None      # not the restart of the look before the erase
  c.run("update")
  assert sorted(c.eps.tried) == BLOCKS and whole(c) == "v6"
  c.recover()
  assert whole(c) in ("v6", "stock") and not c.eps.writ and to_stock(c), c.d.result


@pytest.mark.parametrize("comma", [False, True])
@pytest.mark.parametrize("kind", ["announced", "half", "written", "erased", "saved"])
@pytest.mark.parametrize("block", X.BLOCKS)
def test_the_way_back_is_cut(car, block, kind, comma):
  c = car("v6")
  c.cut_at(kind, block, comma)
  c.run("restore_stock")
  assert to_stock(c), (c.page(), c.d.result)


@pytest.mark.parametrize("how", [["locked", "ok"], ["locked"] * 20, ["half", "ok"]])
@pytest.mark.parametrize("block", BLOCKS)
def test_a_block_refuses_on_the_way_there(car, block, how):
  """Refused and unchanged: V6 comes back whole, or another image that runs. Damaged by its erase and taken at the next try: an image that runs."""
  c = car()
  c.eps.erases = {block: list(how)}
  assert not c.start_v6()
  c.recover()
  c.recover()
  assert whole(c) is not None and not c.eps.writ, (c.d.result, [hex(x) for x in c.eps.tried])
  if how == ["locked"] * 20 and block != 0x50000:
    assert whole(c) == "today" and c.eps.tried.count(block) == 1


@pytest.mark.parametrize("holds", ["today", "v6"])
@pytest.mark.parametrize("refuses", [False, True])
def test_the_block_they_share_names_them(car, holds, refuses):
  """In its boot with only 0x30000 left, which V6 and V6.1 share, and a journal of another kit: a V6 image is completed where 0x30000 refuses."""
  c = car(holds)
  c.eps.flash[0x10000:0x20000] = X.IMG["stock"][0x10000:0x20000]
  c.eps.flash[0x40000:0x60000] = b"\xff" * 0x20000
  c.eps.writ = True
  if refuses:
    c.eps.erases = {0x30000: ["locked"] * 3}
  ee = "ee" * 32
  with open(c.d.store().journal_path, "w") as f:
    json.dump({"direction": "update", "phase": "aborted after erase", "source_sha256": ee, "target_sha256": "dd" * 32, "prior_sha256": ee,
               "lock_refusal": "later", "refused": {"0x30000": 1}, "open": ["0x40000", "0x50000"]}, f)
  S._UNSAVED.clear()
  c.eps.reset()
  c.d._run("identify")
  c.d._run("restore_stock")
  assert whole(c) == "today" and 0x30000 not in c.eps.tried and not c.eps.writ, c.d.result       # the earlier one: nothing tells them apart


def test_another_assist_set_is_refused(car, monkeypatch):
  c = car()
  monkeypatch.setattr(S, "raised_set", lambda ctx: (8, None))
  assert not c.start_v6() and whole(c) == "today" and not c.eps.tried


def test_a_v6_without_a_clean_record_is_told_so(car):
  c = car()
  st = c.d.store()
  st.set_journal({"direction": "check", "phase": "done", "source_sha256": c.sha["today"], "target_sha256": c.sha["today"], "before_v6_sha256": c.sha["v52"]})
  c.eps.reset()
  c.d._run("identify")
  if "check" in c.page()[1]:
    assert c.tap("check"), c.d.result
  c.boot_comma()                         # a later visit to the page
  c.eps.reset()
  c.d._run("identify")
  _, line = view.status(c.d.snapshot())
  assert "update_v6" not in c.page()[1] and str(line).startswith("V6. No V6.1: no clean install on record")
  assert not c.start_v6() and whole(c) == "today" and not c.eps.tried
