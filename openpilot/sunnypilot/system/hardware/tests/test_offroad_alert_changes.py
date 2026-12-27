from openpilot.system.hardware import hardwared


def test_an_alert_that_is_off_is_written_once_whatever_its_text(monkeypatch):
  writes = []
  monkeypatch.setattr(hardwared, "prev_offroad_states", {})
  monkeypatch.setattr(hardwared, "set_offroad_alert", lambda *a: writes.append(a))
  name = "Offroad_TemperatureTooHigh"
  for t in ("56.4C", "56.5C", "57.1C"):
    hardwared.set_offroad_alert_if_changed(name, False, extra_text=t)
  assert writes == [(name, False, None)]
  # on: every new text is shown, and off again removes it
  for t in ("95.0C", "95.0C", "96.0C"):
    hardwared.set_offroad_alert_if_changed(name, True, extra_text=t)
  for t in ("90.0C", "89.0C"):
    hardwared.set_offroad_alert_if_changed(name, False, extra_text=t)
  assert writes[1:] == [(name, True, "95.0C"), (name, True, "96.0C"), (name, False, None)]
