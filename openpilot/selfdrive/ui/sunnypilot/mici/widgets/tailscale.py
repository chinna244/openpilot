"""
Tailscale page: on/off, status, 100.x address, name, login QR and log out.
State comes from the tailscaled process through the TailscaleState param.
"""
import time

import raylib_nb as rl

from openpilot.common.params import Params
from openpilot.selfdrive.ui.mici.widgets.button import BigButton, BigParamControl, GreyBigButton
from openpilot.selfdrive.ui.mici.widgets.dialog import BigConfirmationDialog
from openpilot.selfdrive.ui.mici.widgets.qr import QR
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets.scroller import NavScroller

REFRESH = 0.5  # s between params reads; tailscaled publishes every 2 s


def summary(params: Params) -> str:
  if not params.get_bool("TailscaleEnabled"):
    return "off"
  state = params.get("TailscaleState") or {}
  if not ui_state.is_offroad():
    return "paused while driving"
  return state.get("ip") or state.get("status") or "starting"


class TailscalePage(NavScroller):
  def __init__(self):
    super().__init__()
    self._params = Params()
    self._qr: QR | None = None
    self._last_refresh = float('-inf')
    self._icon = gui_app.texture("icons_mici/settings/device/green_settings.png", 64, 64)

    self._toggle = BigParamControl("enable tailscale", "TailscaleEnabled",
                                   description="Reach this device from anywhere on your tailnet while parked.")
    self._status = GreyBigButton("status", "")
    self._ip = GreyBigButton("address", "")
    self._name = GreyBigButton("name", "")
    self._expiry = GreyBigButton("login expires", "")
    self._login = GreyBigButton("log in", "Scan the QR with your phone and sign in to Tailscale.")
    self._logout = BigButton("log out", "remove from tailnet")
    self._logout.set_click_callback(self._confirm_logout)
    self._scroller.add_widgets([
      self._toggle, self._status, self._ip, self._name, self._expiry, self._login, self._logout,
      GreyBigButton("", "Runs only while parked. For SSH, also turn on enable SSH and add ssh keys, then: ssh comma@<address>."),
      GreyBigButton("", "Your tailnet can reach every port on this device. Routes, DNS and Wi-Fi are not changed."),
    ])

  def _confirm_logout(self):
    gui_app.push_widget(BigConfirmationDialog("log out of tailscale", self._icon,
                                              lambda: self._params.put_bool("TailscaleLogout", True)))

  def _set_qr(self, url: str):
    if self._qr is not None and self._qr._url == url:
      return
    if self._qr is not None:
      if self._qr._texture and self._qr._texture.id:
        rl.unload_texture(self._qr._texture)
      self._qr._texture = None
      self._scroller.items.remove(self._qr)
      self._qr = None
    if url:
      self._qr = QR(url)
      self._scroller.add_widget(self._qr)
      items = self._scroller.items
      items.insert(items.index(self._login) + 1, items.pop())

  def _update_state(self):
    super()._update_state()
    now = time.monotonic()
    if now - self._last_refresh < REFRESH:
      return
    self._last_refresh = now
    self._toggle.refresh()
    enabled = self._params.get_bool("TailscaleEnabled")
    state = (self._params.get("TailscaleState") or {}) if enabled and ui_state.is_offroad() else {}
    self._status.set_value(summary(self._params) if not state else state.get("status", ""))
    self._ip.set_value(state.get("ip", ""))
    self._name.set_value(state.get("name", ""))
    self._expiry.set_value(state.get("expiry", ""))
    self._set_qr(state.get("auth_url", ""))
    for item, shown in ((self._ip, state.get("ip")), (self._name, state.get("name")), (self._expiry, state.get("expiry")),
                        (self._login, state.get("auth_url")), (self._logout, state.get("ip"))):
      item.set_visible(bool(shown))


class TailscaleButton(BigButton):
  def __init__(self):
    super().__init__("tailscale", "", description="Remote access through your own Tailscale account.")
    self.set_click_callback(lambda: gui_app.push_widget(TailscalePage()))
    self._last_refresh = float('-inf')

  def _update_state(self):
    super()._update_state()
    now = time.monotonic()
    if now - self._last_refresh >= REFRESH:
      self._last_refresh = now
      self.set_value(summary(ui_state.params))
