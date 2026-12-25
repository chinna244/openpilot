"""
Copyright (c) 2026-, Zeph Leggett.

This file is part of zoompilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The alpha switch, on a Mazda how alpha long takes the car (radar teardown or radar race), and the
modes that run on openpilot longitudinal control, at the top of the tizi Cruise panel.
Developer drops its copy of the alpha switch (DeveloperLayoutSP) so it appears once.

A Mazda on a radar race platform has longitudinal without the alpha switch (opendbc long_mode.long_tier): in
its place, the switch back to the car's own cruise.
"""
from opendbc.sunnypilot.car.mazda.long_mode import RADAR_MODE_CAN_FILTER, RADAR_MODE_PARAM, RADAR_MODE_RACE, RADAR_MODE_TEARDOWN, \
  STOCK_CRUISE_PARAM, can_filter_offered
from openpilot.selfdrive.ui.sunnypilot.longitudinal_mode import longitudinal_reachable
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.lib.multilang import tr, tr_noop
from openpilot.system.ui.sunnypilot.widgets.list_view import ListItemSP, MultipleButtonActionSP, toggle_item_sp
from openpilot.system.ui.widgets import DialogResult
from openpilot.system.ui.widgets.confirm_dialog import ConfirmDialog

# upstream's warning (developer.py), with our name; its advice to turn on experimental mode is moot
# now the driving model drives the gas and brakes by default
ALPHA_LONGITUDINAL_DESCRIPTION = tr_noop(
  "<b>WARNING: zoompilot longitudinal control is in alpha for this car and may disable Automatic Emergency Braking (AEB).</b><br><br>" +
  "On this car, zoompilot defaults to the car's built-in ACC instead of zoompilot's longitudinal control. " +
  "Enable this to switch to zoompilot longitudinal control. " +
  "Changing this setting will restart zoompilot if the car is powered on."
)


class RadarModeAction(MultipleButtonActionSP):
  """fork: a stored method this car is not offered shows as the teardown, which the car runs in its place
  (long_mode.apply_long_mode / apply_can_filter). Display only: the stored value is left alone."""
  def set_selected_button(self, index: int):
    # the base's __init__ reads the param before enabled_buttons exists
    offered = getattr(self, "enabled_buttons", None)
    if offered is not None and index not in offered:
      index = RADAR_MODE_TEARDOWN
    super().set_selected_button(index)


class AlphaLongitudinalToggles:
  """Not a panel: CruiseLayout lists `items` in its own scroller and drives the two hooks."""
  def __init__(self):
    self._alpha_long_toggle = toggle_item_sp(
      title=lambda: tr("Alpha Longitudinal"),
      description=lambda: tr(ALPHA_LONGITUDINAL_DESCRIPTION),
      callback=self._on_alpha_long,
      enabled=lambda: not ui_state.engaged)

    # Mazda, where longitudinal is the default: back to the car's own radar cruise. Read at the car start, like the
    # alpha switch it stands in for.
    self._stock_cruise_toggle = toggle_item_sp(
      title=lambda: tr("Use Mazda Cruise (MRCC)"),
      description=self._stock_cruise_description,
      callback=ui_state.set_mazda_stock_cruise,
      enabled=lambda: not ui_state.engaged)

    # Mazda under alpha long, wherever the race is offered (long_mode.long_offer): radar teardown (the default) or the
    # race, read at the car start; onroad a change cycles onroad after any radar hand-back. Live only with alpha long on.
    self._radar_mode = ListItemSP(
      title=lambda: tr("Radar Method"),
      description=lambda: self._radar_active_note() + tr("Radar Disabled: the default, tested method. Vision only.<br>" +
                                                         "Radar Active: keeps the radar on for leads.") +
                          "<br>" + tr("CAN Filter: keeps the radar on behind the Smart CAN Filter board (CX-5 2022, " +
                                      "board fitted).") +
                          "<br>" + tr("Changes only while disengaged."),
      # fork: the third button is the Smart CAN Filter (RADAR_MODE_CAN_FILTER)
      action_item=RadarModeAction(
        [lambda: tr("Radar Disabled"), lambda: tr("Radar Active"), lambda: tr("CAN Filter")], 380,
        RADAR_MODE_TEARDOWN, param=RADAR_MODE_PARAM,
        # buttons in RADAR_MODE_* order: the index is the stored value
        callback=lambda i: ui_state.set_car_setup_param(RADAR_MODE_PARAM, i)),
      inline=False)
    self._radar_mode.action_item.set_enabled(lambda: not ui_state.engaged and ui_state.has_longitudinal_control)

    self._set_speed_toggle = toggle_item_sp(
      title=lambda: tr("Set Speed Assist"),
      description=lambda: tr("Drive toward your set speed and following distance whenever the driving model " +
                             "holds back. The model still makes every slowdown. The onroad button and a long press " +
                             "of the distance button switch it too."),
      param="ExperimentalModeSetSpeed")

    self._refresh_toggles = (
      ("AlphaLongitudinalEnabled", self._alpha_long_toggle),
      (STOCK_CRUISE_PARAM, self._stock_cruise_toggle),
      ("ExperimentalModeSetSpeed", self._set_speed_toggle),
    )
    self.items = [self._stock_cruise_toggle, self._alpha_long_toggle, self._radar_mode, self._set_speed_toggle]

    ui_state.add_offroad_transition_callback(self.refresh)
    ui_state.add_engaged_transition_callback(self.refresh)

  def update_state(self):
    offer, CP = ui_state.long_offer, ui_state.CP
    has_long = CP is not None and ui_state.has_longitudinal_control
    self._stock_cruise_toggle.set_visible(offer.stock_switch)
    self._alpha_long_toggle.set_visible(offer.alpha_switch)
    self._radar_mode.set_visible(offer.radar_method or (offer.alpha_switch and can_filter_offered(CP)))
    # fork: a method this car is not offered greys out (the teardown always is)
    if CP is not None:
      offered = {RADAR_MODE_TEARDOWN} | ({RADAR_MODE_RACE} if offer.radar_method else set()) | \
                ({RADAR_MODE_CAN_FILTER} if can_filter_offered(CP) else set())
      if offered != self._radar_mode.action_item.enabled_buttons:
        self._radar_mode.action_item.set_enabled_buttons(offered)
        self._radar_mode.action_item._read_param()  # show the method the car runs at once
    self._set_speed_toggle.set_visible(longitudinal_reachable(ui_state))
    # alpha off: locked, keeping its value
    self._set_speed_toggle.action_item.set_enabled(has_long)

  def refresh(self):
    for key, item in self._refresh_toggles:
      item.action_item.set_state(ui_state.params.get_bool(key))

  @staticmethod
  def _stock_cruise_description() -> str:
    """Says who has the gas and brakes now, then what the switch changes."""
    radar_stays = tr("The radar and the car's emergency braking stay on.")
    if not ui_state.long_offer.on:
      text = tr("Mazda's radar cruise controls the gas and brakes. zoompilot steers.<br>" +
                "Turn this off to let zoompilot control them.") + " " + radar_stays
    else:
      text = tr("zoompilot controls the gas and brakes.") + " " + radar_stays + "<br>" + \
             tr("Turn this on to use Mazda's own radar cruise. zoompilot still steers.")
    return text + "<br>" + tr("Changes only while disengaged.")

  @staticmethod
  def _radar_active_note() -> str:
    """What is known of the race on this car, ahead of the two methods."""
    if ui_state.long_offer.failed:
      return tr("Radar Active did not work on this car and was turned off.") + "<br>"
    if ui_state.long_offer.untested:
      return tr("Radar Active is not tested on this car.") + "<br>"
    return ""

  @staticmethod
  def _confirm(item, callback) -> None:
    content = f"<h1>{item.title}</h1><br><p>{item.description}</p>"
    gui_app.push_widget(ConfirmDialog(content, tr("Enable"), rich=True, callback=callback))

  def _on_alpha_long(self, state: bool):
    if not state:
      ui_state.set_alpha_longitudinal(False)
      return

    def on_result(result: DialogResult):
      if result == DialogResult.CONFIRM:
        ui_state.set_alpha_longitudinal(True)
      else:
        self._alpha_long_toggle.action_item.set_state(False)

    self._confirm(self._alpha_long_toggle, on_result)
