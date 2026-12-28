import subprocess
import sys

# events_zp decides on the device type at import, so the mici alerts are built in their own process
CODE = """
from openpilot.common.hardware import HARDWARE
type(HARDWARE).get_device_type = lambda self: 'mici'
from openpilot.cereal import custom
from openpilot.selfdrive.selfdrived.alertmanager import AlertManager
from openpilot.selfdrive.selfdrived.events import AudibleAlert, ET
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
E = custom.OnroadEventZP.EventName
am, ev, frame = AlertManager(), EventsSP(), 0

def run(event, frames):
  global frame
  chimes, texts, prev = 0, set(), None
  for _ in range(frames):
    frame += 1
    ev.clear()
    if event is not None:
      ev.zp.add(event)
    am.add_many(frame, ev.create_alerts([ET.PERMANENT]))
    am.process_alerts(frame, set())
    a = am.current_alert
    texts.add((a.alert_text_1, a.alert_text_2))
    chimes += a.audible_alert == AudibleAlert.prompt and prev != a.alert_type
    prev = a.alert_type
  return texts, chimes

OFF, ON = ("LKAS is off", "Turn on LKAS for MADS"), ("LKAS is on", "Waiting for steering")
# presses 0.3 s apart: every one shows the state it left, with its own chime, and off stands for as long as it lasts
for _ in range(4):
  assert run(E.stockLkasOff, 30) == ({OFF}, 1)
  assert run(E.stockLkasArming, 30) == ({ON}, 1)
assert run(E.stockLkasOff, 3000) == ({OFF}, 1)
# back on and steering at once: still readable, then gone
assert run(E.stockLkasArming, 1) == ({ON}, 1)
assert run(None, 250)[0] == {ON}
run(None, 100)
assert run(None, 1)[0] == {("", "")}
"""


def test_every_press_is_told():
  r = subprocess.run([sys.executable, "-c", CODE], capture_output=True, text=True)
  assert r.returncode == 0, r.stderr
