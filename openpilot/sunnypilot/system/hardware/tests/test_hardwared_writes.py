import inspect

from openpilot.system.hardware import hardwared


def test_the_loop_waits_for_none_of_its_own_writes():
  """A blocking write waits for the storage and the params lock, and deviceState with it: over 5 s of that ended cruise
  (route 0000007b). Only the power-off may wait."""
  blocking = [line.strip() for line in inspect.getsource(hardwared.hardware_thread).splitlines() if "block=True" in line]
  assert blocking == ['params.put_bool("DoShutdown", True, block=True)']
