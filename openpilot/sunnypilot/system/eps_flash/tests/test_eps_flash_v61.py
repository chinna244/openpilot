"""
fork: V6.1 beside upstream's V6, on the simulated unit with the real images and the shipped patches as the car's transport (hardware): what is
offered where, and every way between stock, the first V6 ("V6.0"), V6.1 and V6, cut and refused. Every image is made from EPS_STOCK_IMAGE, which is
not in this repo. EPS_V61_IMAGE and EPS_V60_IMAGE, where set: the images as they were built, compared byte for byte.
Nothing here is a flash of a real EPS. The power gone at every point, twice and more: test_eps_flash_v6_cuts.py.
"""
import itertools
import json
import os

import pytest

from openpilot.sunnypilot.system.eps_flash import session as S, v6_layout as L, vbf as V, view
from openpilot.sunnypilot.system.eps_flash.tests import test_eps_flash_v6_real as X

pytestmark = X.pytestmark
images = X.images
SHIPPED = [p for _, p in S.load_patches(S.PATCH_DIRS[:1])]
ALL, STEP = list(L.V6_BLOCKS), [0x10000, 0x40000, 0x50000]             # between two V6 images 0x30000 stays: they have it alike
# name in IMG: its name for the driver, and the action that writes it
NAMES = {"v6": "V6.1", "v6 other": "V6", "v6 first": "V6.0"}
# (what runs, the action, what it writes, the blocks it erases)
WAYS = [("stock", "install", "v6", ALL), ("V5.2", "update", "v6", ALL), ("v6 first", "update", "v6", STEP), ("v6 other", "update", "v6", STEP),
        ("v6", "install_v6", "v6 other", STEP), ("stock", "install_v6", "v6 other", ALL), ("V5.2", "install_v6", "v6 other", ALL),
        ("v6 first", "install_v6", "v6 other", [0x40000, 0x50000]), ("v6", "restore_stock", "stock", ALL), ("v6 other", "restore_stock", "stock", ALL)]
IDS = [f"{a}-{b}" for a, b, _, _ in WAYS]
FULL = bool(os.environ.get("EPS_FLASH_ALL_CUTS"))              # half an hour, else five minutes
CUTS = [(k, b) for k in ("announced", "half", "written", "erased", "saved") if FULL or k in ("half", "saved") for b in ALL] + \
       [(k, None) for k in ("whole", "running", "restarted")]


@pytest.fixture
def car(tmp_path, monkeypatch, images):
  def make(holds):
    c = X.Real(tmp_path, monkeypatch, holds)
    c.give(SHIPPED)
    c.eps.hardware = True
    if holds.startswith("v6"):
      # as our kit of 2026-12-27 left them on the car: the V6 -> V6.1 step's journal and an empty record of refusals
      src = c.sha["v6 first"] if holds == "v6" else c.sha["V5.2"]
      st = c.d.store()
      st.set_journal({"direction": "update", "what": "update angle_16_r1.json -> angle_16_l1.json", "phase": "done", "source_sha256": src,
                      "target_sha256": c.sha[holds], "prior_sha256": src, "target_f188": V.part_number(c.img[holds]), "before_v6_sha256": c.sha["V5.2"],
                      "clean_before": True, "resume": False, "ts": "20261227-120000"})
      with open(os.path.join(st.unit_dir, "v6_refusals.json"), "w") as f:
        f.write("[]")
      st.set_cycles({0x10000: 2, 0x30000: 3, 0x40000: 4, 0x50000: 4})
    c.eps.reset()
    c.d._run("identify")
    return c
  return make


def whole(c) -> str | None:
  return next((n for n, i in c.img.items() if bytes(c.eps.flash) == i), None)


def to_stock(c) -> bool:
  for _ in range(6):
    if whole(c) == "stock" and not c.eps.writ:
      return True
    c.recover()
    offers = c.page()[1]
    if whole(c) != "stock" and {"check", "restore_stock"} & set(offers):
      c.tap("check" if "check" in offers else "restore_stock")
  return whole(c) == "stock"


@pytest.mark.parametrize("env,name", [("EPS_V61_IMAGE", "v6"), ("EPS_V60_IMAGE", "v6 first")])
def test_the_images_as_built(images, env, name):
  path = os.environ.get(env, "")
  if not os.path.isfile(path):
    pytest.skip(f"{env} not set")
  with open(path, "rb") as f:
    assert f.read() == X.IMG[name]


# ------------------------------------------------------------------ what is offered

def test_the_page_on_v61(car):
  """The car today: V6.1 is recognised, its backup good, nothing to update; V6 is there, behind, by its own name and with what it costs."""
  c = car("v6")
  st = c.d.snapshot()
  assert st["identity"]["recognized"] and st["identity"]["image"] == "V6.1" and not st["interrupted"] and not st["lock"]
  assert not st["offers"]["update"] and not st["offers"]["flash"] and st["offers"]["why"]["update"] == "already V6.1" and not st["offers"]["no_dump"]
  assert c.page() == (("Angle firmware", "V6.1"), ["restore_stock", "install_v6"]) and view.offered_name(st) is None
  assert view.brief(st)[:2] == ("up to date", "V6.1 installed") and set(c.d.home_alerts(st).values()) == {None}
  assert not c.start_v6() and not c.eps.tried and whole(c) == "v6"                     # by command neither
  for text in (view.slider("install_v6", st), view.button_text("install_v6", st), view.confirm("install_v6", st)):
    assert "less" in text and "torque" in text and "update" not in text.lower()
  assert "V6.1 to V6 has never been done on a car" in view.confirm("install_v6", st)


@pytest.mark.parametrize("holds", ["stock", "V5.2", "v6 first", "v6 other"])
def test_the_page_elsewhere(car, holds):
  """V6.1 is what Install and Update name, first; V6 only by its own button, and never on a unit that has it."""
  c = car(holds)
  (_, line), buttons = c.page()
  st = c.d.snapshot()
  assert buttons == ["install" if holds == "stock" else "update"] + ["restore_stock"] * (holds != "stock") + ["install_v6"] * (holds != "v6 other")
  assert view.offered_name(st) == "V6.1" and st["offers"]["patch"]["result_sha256"] == S.V6_RESULT_SHA256
  assert holds == "stock" or line == f"{NAMES.get(holds, holds)}, update to V6.1"
  # the home screen asks a car on an earlier image, not a driver who chose V6
  assert c.d.home_alerts(st)["Offroad_EpsUpdate"] == ("V6.1" if holds in ("V5.2", "v6 first") else None)


def test_a_car_of_another_assist_set(car):
  """V6.1 raises set 5 alone and is refused elsewhere, by the read of the unit itself; upstream's V6 is for every set."""
  from openpilot.sunnypilot.system.eps_flash.tests.test_eps_flash import assist_ram, FakeCcp
  c = car("V5.2")
  st = c.d.store()
  S._write_json(st.backup_path, [{k: v for k, v in e.items() if not k.startswith("assist")} for e in st.backups()])       # none on record
  c.eps.ccp = FakeCcp(b"", ram=assist_ram(8))
  assert "update" in c.page()[1] and not c.tap("update") and whole(c) == "V5.2" and not c.eps.tried
  assert c.page()[1] == ["restore_stock", "install_v6"] and "No V6.1" in c.page()[0][1]
  assert c.tap("install_v6") and whole(c) == "v6 other"


def test_only_the_two_images_can_be_asked_for(car):
  c = car("V5.2")
  for image in (*S.V6_EARLIER_SHA256, c.sha["V5.2"], c.sha["stock"], "ab" * 32, ""):
    with pytest.raises(S.Abort):
      S.run_flash(c.ctx(), "update", image=image)
  for way in ({"direction": "restore"}, {"direction": "update", "resume": True}, {"direction": "flash", "recovered": True}):
    with pytest.raises(S.Abort):
      S.run_flash(c.ctx(), way.pop("direction"), image=S.V6_OTHER_SHA256, **way)
  assert whole(c) == "V5.2" and not c.eps.tried


# ------------------------------------------------------------------ the ways, whole

@pytest.mark.parametrize("start,action,to,blocks", WAYS, ids=IDS)
def test_there(car, start, action, to, blocks):
  c = car(start)
  counts = c.d.store().cycles()
  assert c.tap(action), c.d.result
  assert whole(c) == to and sorted(c.eps.tried) == blocks and c.eps.tried[0] == 0x50000 and not c.locked and not c.eps.writ
  assert c.d.store().cycles() == {f"0x{a:05X}": n for a in ALL if (n := counts.get(f"0x{a:05X}", 0) + (a in blocks))}
  (title, _), buttons = c.page()
  assert title == ("Stock firmware" if to == "stock" else "Angle firmware") and "check" not in buttons
  assert to_stock(c) and c.tap("install") and whole(c) == "v6", c.d.result


def test_the_patch_of_v61_is_36_bytes_from_the_first(images):
  """What V6 -> V6.1 changes, which our kit allowed by a list of its own (V6_STEP) until the merge: the same bytes, and all in V6's places."""
  a, b = X.IMG["v6 first"], X.IMG["v6"]
  diff = [i for i in range(len(a)) if a[i] != b[i]]
  step = (L.MON_TABLE, L.CRC_B_WORD, L.APP_TABLE, (0x57565, 0x57566), *L.CAL_RANGES)
  assert len(diff) == 36 and 0x57565 in diff and all(any(lo <= i < hi for lo, hi in step) and any(lo <= i < hi for lo, hi in L.V6_RANGES) for i in diff)


@pytest.mark.parametrize("name", ["v6", "v6 other"])
@pytest.mark.parametrize("at", [0x5A000, 0x4F00B, 0x5BFF0, 0x52000, 0x30020, 0x37F18, 0x37ED6, 0x1D110, 0x1FFE0])
def test_a_byte_outside_the_places(images, name, at):
  img = bytearray(X.IMG[name])
  img[at] ^= 1
  assert f"0x{at:05X}" in S.v6_change_outside(X.IMG["stock"], bytes(img))


# ------------------------------------------------------------------ cut

@pytest.mark.parametrize("then,again,comma", [("finish", False, True), ("finish", True, False), ("restore_stock", False, False), ("restore_stock", True, True)]
                         if not FULL else [*itertools.product(("finish", "restore_stock"), (False, True), (False, True))])
@pytest.mark.parametrize("kind,block", CUTS)
@pytest.mark.parametrize("start,action,to,blocks", WAYS, ids=IDS)
def test_cut_and_on(car, start, action, to, blocks, kind, block, comma, then, again):
  """Finish ends on the image that was chosen, Restore on stock; cut again on that way (again), still. Never on a V6 nobody asked for."""
  if block is not None and block not in blocks:
    pytest.skip("not on this way")
  c = car(start)
  c.cut_at(kind, block, comma)
  if kind in ("running", "restarted"):    # after the last write, not after a look at the unit
    cut = c.eps.on_request
    c.eps.on_request = lambda req: cut(req) if len(c.eps.tried) == len(blocks) else None
  c.run(action)
  c.eps.on_request = lambda req: None
  tapped = False
  for _ in range(5):
    _, buttons = c.page()
    if c.eps.where == "app":
      break
    assert "restore_stock" in buttons and ("finish" in buttons) is (to != "stock" and not (tapped and then == "restore_stock")), buttons
    button = then if then in buttons else "restore_stock"
    if again and not tapped:
      c.cut_at("half", 0x40000, comma)
      c.run(button)
      c.eps.on_request = lambda req: None
    else:
      assert c.tap(button), c.d.result
    tapped = True
  want = (to if then == "finish" else "stock") if tapped else start if (kind, block) == ("announced", 0x50000) else to
  assert whole(c) == want and not c.eps.writ, (want, whole(c), c.d.result)
  assert to_stock(c), c.d.result


# ------------------------------------------------------------------ refused

HOW = {"once": ["locked", "ok"], "always": ["locked"] * 20, "damaged": ["half", "ok"]}


@pytest.mark.parametrize("how", HOW)
@pytest.mark.parametrize("block", ALL)
@pytest.mark.parametrize("start,action,to,blocks", WAYS, ids=IDS)
def test_a_block_refuses(car, start, action, to, blocks, block, how):
  """What ran, what was chosen or stock comes back whole, and no other V6."""
  if block not in blocks:
    pytest.skip("not erased on this way")
  c = car(start)
  c.eps.erases = {block: list(HOW[how])}
  assert not c.tap(action)
  c.recover()
  assert whole(c) in {start, to, "stock"} and not c.eps.writ, (whole(c), c.d.result, [hex(x) for x in c.eps.tried])
  if how != "damaged" and to != "stock":
    # unchanged: it is not asked for again, and only a stock unit may be tried once more, but for 0x10000 (V6 is closed then)
    assert whole(c) == start and c.eps.tried.count(block) == 1
    assert "install_v6" not in c.page()[1] or (start == "stock" and block != 0x10000)


@pytest.mark.parametrize("holds", ["v6", "v6 other", "v6 first"])
@pytest.mark.parametrize("journal", [True, False])
@pytest.mark.parametrize("left", [0x30000, 0x10000])
@pytest.mark.parametrize("refuses", [False, True])
def test_a_shared_block_never_names_v6_by_itself(car, holds, journal, left, refuses):
  """In its boot with one block of the image left, which another V6 has too, and a refusal of it. With the journal the image it names; with
  one of another kit the earliest that has the block, and never upstream's V6, which only the driver puts on."""
  c = car(holds)
  for a in ALL:
    if a != left:
      c.eps.flash[a:a + 0x10000] = X.IMG["stock"][0x10000:0x20000] if a == 0x10000 else b"\xff" * 0x10000
  c.eps.writ = True
  if refuses:
    c.eps.erases = {left: ["locked"] * 3}
  ee = "ee" * 32
  src, tgt = (c.sha["V5.2"], c.sha[holds]) if journal else (ee, "dd" * 32)
  with open(c.d.store().journal_path, "w") as f:
    json.dump({"direction": "update", "phase": "aborted after erase", "source_sha256": src, "target_sha256": tgt, "prior_sha256": src,
               "lock_refusal": "later", "refused": {f"0x{left:05X}": 1}, "open": ["0x40000", "0x50000"]}, f)
  S._UNSAVED.clear()
  c.eps.reset()
  c.d._run("identify")
  c.d._run("restore_stock")
  own = left == 0x10000 and holds == "v6"               # V6.1 alone has this 0x10000
  if left == 0x10000 and not journal:
    # 0x10000 names no image by itself (pick_image looks at the blocks every release writes): stock is tried, and that needs the erase
    assert whole(c) == (None if refuses else "stock"), c.d.result
    return
  assert whole(c) == (holds if journal or own else "v6 first") and left not in c.eps.tried and not c.eps.writ, c.d.result


def test_pick_image_puts_the_asked_one_last():
  """Pure: a shared block names the V6 images, upstream's after all others at the same cost; its own block, or the journal, names it as before."""
  E = S.KIT_BLOCKS
  crc = {"stock": (0, 0, 0, 0), "first": (1, 1, 1, 1), "v61": (2, 1, 2, 2), "other": (1, 1, 3, 3)}
  imgs = {n: (dict(zip(E, c, strict=True)), -1 if n == "stock" else 22) for n, c in crc.items()}

  def pick(got, named, refused):
    return S.pick_image(dict(zip(E, got, strict=True)), imgs, named, refused, last={"first", "v61", "other"}, asked={"other"}).sha
  for order in ("first v61 other stock", "other first v61 stock", "other v61 stock"):
    imgs = {n: imgs[n] for n in order.split()} | {n: v for n, v in imgs.items() if n not in order.split() and "first" in order}
    assert pick((9, 1, 9, 9), ["stock"], {0x30000: 1}) == ("first" if "first v61" in order else "v61")
    assert pick((9, 1, 9, 9), ["stock", "other"], {0x30000: 1}) == "other"           # the journal names it
    assert pick((9, 1, 3, 9), ["stock"], {0x30000: 1, 0x40000: 1}) == "other"        # its own block, and only it spares both
    assert pick((9, 1, 2, 9), ["stock"], {0x30000: 1, 0x40000: 1}) == "v61"
    assert pick((1, 1, 3, 3), ["stock"], {}) == "other"                              # held whole


def test_the_images_of_a_repair_in_their_order(car):
  """Whatever order the files come in: V6 last of its build, so that nothing but the driver's choice prefers it."""
  c = car("v6")
  own = c.d.store().restore_entry()
  for patches in (S.load_patches(S.PATCH_DIRS[:1]), S.load_patches(S.PATCH_DIRS[:1])[::-1]):
    ctx = c.ctx()
    ctx.patches = patches
    got = list(S.known_images(ctx, own, X.IMG["stock"]))
    assert got[:5] == [c.sha[n] for n in ("stock", "v6 first", "v6", "v6 other", "V5.3")] and len(got) == 12


def test_an_image_that_may_not_be_written_hides_no_other():
  """Known only, or test-only on hardware: a unit in its boot with a block that it shares is completed as the image that may be written."""
  E = S.KIT_BLOCKS
  imgs = {n: (dict(zip(E, c, strict=True)), 22) for n, c in {"stock": (0, 0, 0, 0), "v61": (2, 1, 2, 2), "only": (3, 1, 3, 3)}.items()}
  got = dict(zip(E, (9, 1, 9, 9), strict=True))
  for last in ({"v61"}, {"v61", "only"}):
    assert S.pick_image(got, imgs, ["stock"], {0x30000: 1}, no_write={"only"}, last=last).sha == "v61"
  whole = dict(zip(E, (3, 1, 3, 3), strict=True))
  assert S.pick_image(whole, imgs, ["stock"], {}, no_write={"only"}, last={"v61"})[:2] == ("only", [])        # released, nothing written


# ------------------------------------------------------------------ the records of our kit before the merge

def test_a_v6_without_a_clean_record_is_told_so(car):
  c = car("v6 first")
  st = c.d.store()
  st.set_journal({"direction": "check", "phase": "done", "source_sha256": c.sha["v6 first"], "target_sha256": c.sha["v6 first"],
                  "target_f188": S.V6_F188, "before_v6_sha256": c.sha["V5.2"]})
  c.boot_comma()                         # a later visit to the page
  (_, line), buttons = c.page()
  assert not {"update", "install_v6"} & set(buttons) and line.startswith("V6.0. No V6.1: no clean install on record")
  assert not c.start_v6() and whole(c) == "v6 first" and not c.eps.tried
  assert not c.run("install_v6") and whole(c) == "v6 first" and not c.eps.tried


@pytest.mark.parametrize("then,want", [("finish", "v6"), ("restore_stock", "stock")])
@pytest.mark.parametrize("target", ["v6"])
def test_a_flash_our_kit_left_cut_is_finished(car, target, then, want):
  """V6 -> V6.1, cut under the kit before the merge: the same journal, read by this one."""
  c = car("v6 first")
  c.eps.flash[0x50000:0x60000] = b"\xff" * 0x10000
  c.eps.flash[0x10000:0x20000] = X.IMG["v6"][0x10000:0x20000]
  c.eps.writ = True
  c.d.store().set_journal({**c.journal(), "phase": "erased", "source_sha256": c.sha["v6 first"], "target_sha256": c.sha[target],
                           "prior_sha256": c.sha["v6 first"], "open": ["0x40000", "0x50000"], "erased_blocks": ["0x10000", "0x40000", "0x50000"]})
  c.boot_comma()
  assert c.page()[1] == ["finish", "restore_stock"] and c.tap(then) and whole(c) == want and not c.locked, c.d.result


@pytest.mark.parametrize("a,b", [("v6", "v6 other"), ("v6 other", "v6")])
def test_finish_says_which(car, a, b):
  """A stopped V6 install is not called an update; a stopped update to V6.1 is."""
  c = car(a)
  c.cut_at("half", 0x40000)
  c.run("install_v6" if b == "v6 other" else "update")
  c.page()
  st = c.d.snapshot()
  texts = [view.question("finish", st), view.confirm("finish", st), view.button_text("finish", st)]
  assert all(("V6" in t and "pdate" not in t) if b == "v6 other" else "update" in t for t in texts), texts
