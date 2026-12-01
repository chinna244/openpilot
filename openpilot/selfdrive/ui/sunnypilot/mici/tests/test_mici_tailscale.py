# The mici Tailscale page: status from tailscaled's param, login QR only while logging in.

import os
from unittest import mock

os.environ["BIG"] = "0"
os.environ.setdefault("SCALE", "1")

import pytest

from openpilot.selfdrive.ui.sunnypilot.tests import helpers


@pytest.fixture(autouse=True)
def no_throttle(monkeypatch):
  from openpilot.selfdrive.ui.sunnypilot.mici.widgets import tailscale
  monkeypatch.setattr(tailscale, "REFRESH", 0.0)


def render(widget):
  helpers.render(widget, 536, 240)


def offroad(value=True):
  return mock.patch("openpilot.selfdrive.ui.ui_state.ui_state.is_offroad", return_value=value)


def test_button_sits_after_ssh_keys(gui, params):
  from openpilot.selfdrive.ui.sunnypilot.mici.layouts.developer import DeveloperLayoutMiciSP
  from openpilot.selfdrive.ui.sunnypilot.mici.widgets.tailscale import TailscaleButton
  layout = DeveloperLayoutMiciSP()
  items = layout._scroller.items
  at = next(i for i, item in enumerate(items) if isinstance(item, TailscaleButton))
  assert items[at - 1] is layout._ssh_keys_btn


def test_button_summary(gui, params):
  from openpilot.selfdrive.ui.sunnypilot.mici.widgets.tailscale import TailscaleButton
  btn = TailscaleButton()
  with offroad():
    render(btn)
    assert btn.get_value() == "off"
    params.put_bool("TailscaleEnabled", True, block=True)
    params.put("TailscaleState", {"status": "connected", "ip": "100.1.2.3"}, block=True)
    render(btn)
    assert btn.get_value() == "100.1.2.3"
  with offroad(False):
    render(btn)
    assert btn.get_value() == "paused while driving"


def test_page_login_then_connected(gui, params):
  from openpilot.selfdrive.ui.sunnypilot.mici.widgets.tailscale import TailscalePage
  params.put_bool("TailscaleEnabled", True, block=True)
  params.put("TailscaleState", {"status": "log in needed", "auth_url": "https://login.tailscale.com/a/x"}, block=True)
  page = TailscalePage()
  with offroad():
    render(page)
    assert page._qr is not None and page._qr._url.endswith("/a/x")
    items = page._scroller.items
    assert items.index(page._qr) == items.index(page._login) + 1
    assert page._login.is_visible and not page._logout.is_visible

    params.put("TailscaleState", {"status": "connected", "ip": "100.1.2.3", "name": "comma-x.ts.net",
                                  "expiry": "2027-05-30"}, block=True)
    render(page)
    assert page._qr is None and not page._login.is_visible
    assert page._ip.get_value() == "100.1.2.3" and page._logout.is_visible

    pushed = []
    with mock.patch("openpilot.selfdrive.ui.sunnypilot.mici.widgets.tailscale.gui_app.push_widget", pushed.append):
      page._confirm_logout()
    assert not params.get_bool("TailscaleLogout"), "nothing until the slider is confirmed"
    pushed[0]._confirm_callback()
    helpers.wait_until(lambda: params.get_bool("TailscaleLogout"))


def test_page_off_shows_nothing_stale(gui, params):
  from openpilot.selfdrive.ui.sunnypilot.mici.widgets.tailscale import TailscalePage
  params.put_bool("TailscaleEnabled", False, block=True)
  params.put("TailscaleState", {"status": "connected", "ip": "100.1.2.3", "auth_url": "https://x"}, block=True)
  page = TailscalePage()
  with offroad():
    render(page)
  assert page._status.get_value() == "off" and page._qr is None and not page._ip.is_visible
