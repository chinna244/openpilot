"""
V6.1 (a test-only image, patches/angle_16_l1.json) is known here so that a unit holding it gets stock back. It is never written, and knowing it
changes nothing for a unit that holds V6: their block 0x30000 is the same, and that block still names V6.
"""
import json

import pytest

from openpilot.sunnypilot.system.eps_flash import patch as P, session as S
from openpilot.sunnypilot.system.eps_flash.tests import test_eps_flash_v6_real as X

pytestmark = X.pytestmark
images, car = X.images, X.car
SHIPPED = {p["result_sha256"]: p for _, p in S.load_patches(S.PATCH_DIRS[:1])}
KNOWN = "b9b3c562a6791d6f38dee2bb22c88eb2f5c9b2239d30858f304ad353c495a2e1"
EARLIER = S.V6_EARLIER_SHA256


def unit(car, monkeypatch, known):
  c = car("v6")
  monkeypatch.setattr(S, "V6_EARLIER_SHA256", EARLIER if known else ())
  c.eps.hardware = True                               # as the car's: a test-only image is never written
  c.give([p for sha, p in SHIPPED.items() if known or sha != KNOWN])
  c.known = P.apply(SHIPPED[KNOWN], X.IMG["stock"])
  c.eps.images.append(c.known)
  return c


def test_it_is_known_and_not_the_one_to_write():
  assert EARLIER == (KNOWN,) and S.v6_pin() != KNOWN and SHIPPED[KNOWN]["test_only"] and SHIPPED[KNOWN]["name"] == "V6.1"


@pytest.mark.parametrize("known", [False, True])
def test_v6_is_completed_from_the_block_they_share(car, monkeypatch, known):
  """In its boot with only 0x30000 of V6 left, that block refusing its erase, and a journal that does not name V6."""
  c = unit(car, monkeypatch, known)
  c.eps.flash[0x10000:0x20000] = X.IMG["stock"][0x10000:0x20000]
  c.eps.flash[0x40000:0x60000] = b"\xff" * 0x20000
  c.eps.writ, c.eps.erases = True, {0x30000: ["locked"] * 3}
  ee = "ee" * 32
  with open(c.d.store().journal_path, "w") as f:
    json.dump({"direction": "update", "phase": "aborted after erase", "source_sha256": ee, "target_sha256": "dd" * 32, "prior_sha256": ee,
               "lock_refusal": "later", "refused": {"0x30000": 1}, "open": ["0x40000", "0x50000"]}, f)
  S._UNSAVED.clear()
  c.eps.reset()
  c.d._run("identify")
  c.d._run("restore_stock")
  assert bytes(c.eps.flash) == X.IMG["v6"] and 0x30000 not in c.eps.tried, c.d.result


def test_a_unit_that_holds_it_gets_stock_back(car, monkeypatch):
  c = unit(car, monkeypatch, True)
  c.eps.flash[:] = c.known
  c.d.store().set_journal({"direction": "update", "phase": "done", "source_sha256": c.sha["v52"], "target_sha256": KNOWN, "target_f188": "KSD5+3210X+D+00"})
  c.eps.reset()
  c.d._run("identify")
  c.d._run("restore_stock")
  assert bytes(c.eps.flash) == X.IMG["stock"], c.d.result
