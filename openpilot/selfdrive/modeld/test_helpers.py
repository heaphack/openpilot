import tempfile
import unittest
from pathlib import Path
from unittest.mock import patch

from openpilot.selfdrive.modeld import helpers


class TestChestnutCompiled(unittest.TestCase):
  def test_requires_downloaded_model_and_both_warps(self):
    with tempfile.TemporaryDirectory() as tmp, patch.object(helpers, 'MODELS_DIR', Path(tmp)):
      files = [Path(tmp) / name for name in ('big_driving_tinygrad.pkl', 'big_driving_warp_1344x760_tinygrad.pkl',
                                             'big_driving_warp_1928x1208_tinygrad.pkl')]
      for path in files:
        path.write_bytes(bytes(2048))
      self.assertTrue(helpers.chestnut_compiled())

      for path in files:
        with self.subTest(file=path.name):
          path.unlink()
          self.assertFalse(helpers.chestnut_compiled())
          path.write_text('version https://git-lfs.github.com/spec/v1\noid sha256:' + '0' * 64 + '\nsize 2048\n')
          self.assertFalse(helpers.chestnut_compiled())
          path.write_bytes(bytes(2048))
