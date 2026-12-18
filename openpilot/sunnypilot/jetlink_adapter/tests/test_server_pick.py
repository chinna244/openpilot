"""
A model picked on the server reaches the comma's own list when the catalog
lists its ONNX under a newer ref: route 00000046, Impala v1.2 picked in Jetlink,
the list's v1.3 the same file, and the C4 left on Impala (December 08).
"""
import json
import os
import time
from unittest import mock

from jetlink.openpilot.models import Models

from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot import jetlink_adapter
from openpilot.sunnypilot.jetlink_adapter import KEYS

OLD, V12, V13 = '1' * 40, '2' * 40, '3' * 40
OLD_SHA, SHA = 'a' * 64, 'b' * 64


def entry(ref, name, oid):
  return {'ref': ref, 'name': name, 'oid': oid, 'size': 766_000_000, 'folder': '2026 Deep RL Models'}


class TestServerPickByModelFile(OpenpilotTestCase):
  def setUp(self):
    super().setUp()
    p = mock.patch.object(jetlink_adapter, '_hooks', None)
    p.start()
    self.addCleanup(p.stop)
    self.params = Params()
    op = jetlink_adapter.adapter()
    put = op.put
    op.put = lambda key, value, block=False: put(key, value, block=True)  # land each write before the asserts
    self.models = Models(op)
    path = self.models.index_path()
    path.parent.mkdir(parents=True, exist_ok=True)
    # the index lists the ONNX once, under v1.3; v1.2's ref is gone from it and from the catalog
    path.write_text(json.dumps({'schema': 1, 'models': [entry(V13, 'Impala v1.3', SHA), entry(OLD, 'Impala', OLD_SHA)], 'refs': {}, 'onnx': {}}))
    self.params.put(KEYS.catalog, {'bundles': [{'ref': V13}, {'ref': OLD}]}, block=True)
    self.pick_here(OLD, 'Impala', ago=600)

  def pick_here(self, ref, name, ago):
    self.params.put(KEYS.big_model, {'ref': ref, 'displayName': name}, block=True)
    at = time.time() - ago  # noqa: TID251  a file mtime is wall-clock time
    os.utime(self.params.get_param_path(KEYS.big_model), (at, at))
    self.models._slot_cache = None

  def hear(self, ref, sha256, ago=60):
    self.models.heard({'pick': {'ref': ref, 'sha256': sha256, 'nbytes': 766_000_000, 'name': 'Impala v1.2', 'age_s': ago, 'by': 'here'}})

  def test_a_pick_listed_under_a_newer_ref_is_asked_for_by_that_ref(self):
    self.hear(V12, SHA)
    self.models.adopt()
    self.assertEqual(self.params.get(KEYS.select), V13)

  def test_a_pick_the_catalog_lists_is_left_to_jetlink(self):
    self.hear(V13, SHA)
    self.models.adopt()
    self.assertEqual(self.params.get(KEYS.select), V13)

  def test_a_model_file_the_index_does_not_list_is_not_asked_for(self):
    self.hear(V12, 'c' * 64)
    self.models.adopt()
    self.assertIsNone(self.params.get(KEYS.select))

  def test_an_older_pick_on_the_server_is_not_asked_for(self):
    self.pick_here(OLD, 'Impala', ago=10)
    self.hear(V12, SHA, ago=600)
    self.models.adopt()
    self.assertIsNone(self.params.get(KEYS.select))

  def test_a_download_the_user_queued_is_not_written_over(self):
    self.params.put(KEYS.select, 'small-model-ref', block=True)
    self.hear(V12, SHA)
    self.models.adopt()
    self.assertEqual(self.params.get(KEYS.select), 'small-model-ref')

  def test_once_the_slot_holds_it_nothing_more_is_asked(self):
    self.hear(V12, SHA)
    self.models.adopt()
    self.params.remove(KEYS.select)  # the model manager took it
    self.pick_here(V13, 'Impala v1.3', ago=1)
    self.models.adopt()
    self.assertIsNone(self.params.get(KEYS.select))
