"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

The driving warp Jetlink runs on the comma is modeld's own: selfdrive/modeld/SConscript builds
models/driving_warp_{cam_w}x{cam_h}_tinygrad.pkl with tinygrad's compile_warp.py (--layout yuv420 --frames 2), both
camera frames in one JIT. Built here the same way, read back through jetlink's own loader (the checks that stand
between a bad pickle and the car), run through jetlink's frame-loop Warp, and compared byte for byte with
compile_warp's own frame-prepare function on the same frames. On a comma this runs on the GPU (QCOM), as modeld does;
on a PC on the CPU.
"""
import os
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from openpilot.common.basedir import BASEDIR
from openpilot.common.test import OpenpilotTestCase

# tinygrad's flags as selfdrive/modeld/SConscript builds the warp with (and modeld runs it under), set before tinygrad
# is imported: a comma's GPU, Metal on a Mac (Apple's clang for the CPU helper runtime), LLVM on a PC
if os.path.isfile('/AGNOS'):
  TG_FLAGS = {'DEV': 'QCOM', 'IMAGE': '1', 'FLOAT16': '1', 'NOLOCALS': '1', 'JIT_BATCH_SIZE': '0', 'OPENPILOT_HACKS': '1'}
elif sys.platform == 'darwin':
  TG_FLAGS = {'DEV': 'METAL', 'HCQ_RUNTIME_DEV': 'CPU:CLANG', 'JIT': '2'}
else:
  TG_FLAGS = {'DEV': 'CPU:LLVM'}
for _k, _v in TG_FLAGS.items():
  os.environ.setdefault(_k, _v)

try:
  from jetlink.openpilot.warp import Warp, Warps
  HAVE_JETLINK = True
except ImportError:
  HAVE_JETLINK = False

TINYGRAD_REPO = Path(BASEDIR).parent / 'tinygrad_repo' if not (Path(BASEDIR) / 'tinygrad_repo').is_dir() else Path(BASEDIR) / 'tinygrad_repo'


def compile_driving_warp(cam_w: int, cam_h: int, model_w: int, model_h: int, path: Path) -> None:
  """As SConscript builds it."""
  from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
  stride, y_height, uv_height, _ = get_nv12_info(cam_w, cam_h)
  env = dict(os.environ, **TG_FLAGS, PYTHONPATH=os.pathsep.join([str(TINYGRAD_REPO), os.environ.get('PYTHONPATH', '')]))
  subprocess.check_call([sys.executable, str(TINYGRAD_REPO / 'examples' / 'openpilot' / 'compile_warp.py'),
                         '--frame', f'{cam_w},{cam_h},{stride},{y_height},{uv_height},{stride * (y_height + uv_height)}',
                         '--warp-to', f'{model_w}x{model_h}', '--layout', 'yuv420', '--frames', '2',
                         '--benchmark-runs', '0', '--output', str(path)], env=env, cwd=str(TINYGRAD_REPO))


@unittest.skipUnless(HAVE_JETLINK, "no jetlink checkout")
class TestDrivingWarp(OpenpilotTestCase):
  def test_modeld_s_warp_loads_and_matches_in_jetlink(self):
    from tinygrad.tensor import Tensor
    from openpilot.common.transformations.model import MEDMODEL_INPUT_SIZE
    from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
    from openpilot.sunnypilot import jetlink_adapter

    cam_w, cam_h, model_w, model_h = jetlink_adapter.adapter().camera()
    assert (model_w, model_h) == tuple(MEDMODEL_INPUT_SIZE)
    # jetlink looks for modeld's warp where modeld builds it
    assert jetlink_adapter.adapter().warp_path(cam_w, cam_h, model_w, model_h).name == f"driving_warp_{cam_w}x{cam_h}_tinygrad.pkl"
    with tempfile.TemporaryDirectory() as d:
      path = Path(d) / f"driving_warp_{cam_w}x{cam_h}_tinygrad.pkl"
      compile_driving_warp(cam_w, cam_h, model_w, model_h, path)

      op = SimpleNamespace(camera=lambda: (cam_w, cam_h, model_w, model_h), warp_path=lambda *args: path)
      warp = Warps(op).load(cam_w, cam_h, model_w, model_h)

      stride, y_height, uv_height, frame_size = get_nv12_info(cam_w, cam_h)
      runtime = Warp(warp, frame_size)
      rng = np.random.default_rng(7)
      frames = [rng.integers(0, 256, frame_size, dtype=np.uint8) for _ in range(2)]
      # a plausible camera->model transform: mostly a scale, a little perspective
      tfms = [np.array([[2.5, 0.01, 300.], [0.02, 2.5, 200.], [0., 0., 1.]], dtype=np.float32),
              np.array([[3.0, -0.02, 150.], [0.01, 3.0, 90.], [0., 0.00001, 1.]], dtype=np.float32)]
      runtime.start(frames[0].ctypes.data, frames[1].ctypes.data, tfms[0], tfms[1])
      runtime.wait()
      got = np.frombuffer(runtime.output, dtype=np.uint8).reshape(2, 6, model_h // 2, model_w // 2).copy()

      sys.path.insert(0, str(TINYGRAD_REPO))
      try:
        from examples.openpilot.compile_warp import NV12Frame, make_frame_prepare
      finally:
        sys.path.remove(str(TINYGRAD_REPO))
      copy_size = stride * (y_height + uv_height)
      prepare = make_frame_prepare(NV12Frame(cam_w, cam_h, stride, y_height, uv_height, copy_size), model_w, model_h)
      ref = np.stack([prepare(Tensor(f[:copy_size]).realize(), Tensor(t).realize()).numpy() for f, t in zip(frames, tfms, strict=True)])
      np.testing.assert_array_equal(got, ref)
      assert got.any(), "the warp made an empty frame"


if __name__ == "__main__":
  unittest.main()
