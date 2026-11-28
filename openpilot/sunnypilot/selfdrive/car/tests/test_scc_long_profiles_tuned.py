"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Every SCC-L profile, as shipped, keeps tools/scc_long/tune_profiles.py's hard rules on the held-out bends and roads
it was not tuned on (both models): no press on noisy or phantom-laden roads, the set speed never over the driver's or
under 20 km/h, no bend over the profile's target + 0.8 m/s^2 without a "Slow Down" first, a stop line under 40 km/h,
the model's own planned slowdown followed. And Standard is not tuned: it is the reference.
"""
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.lib.smart_cruise_control import long_controller as lc
from tools.scc_long import tune_profiles as tp


class TestSccLongProfilesTuned(OpenpilotTestCase):
  def test_every_profile_keeps_the_hard_rules_on_held_out_roads(self):
    for p in (tp.P.relaxed, tp.P.standard, tp.P.aggressive):
      result = tp.evaluate((p, tp.current(p), True))
      assert result["reject"] is None, (tp.NAMES[p], result["reject"])

  def test_standard_is_the_reference_and_never_searched(self):
    assert tp.P.standard not in tp.RANGES
    for p, ranges in tp.RANGES.items():
      for key, (lo, hi) in ranges.items():
        std = tp.current(tp.P.standard)[key]
        # each search stays on its own side of Standard
        assert (hi <= std + 1e-9) if p == tp.P.relaxed and key not in ("release_s", "restore_delay_s") else True
        assert (lo >= std - 1e-9) if p == tp.P.aggressive and key not in ("release_s", "restore_delay_s") else True
    assert lc.profile_for(tp.P.standard) is lc.STANDARD
