"""The highway rounding and the cap lookahead together, on the 2024-26 F-150's steering module and the compiled panda."""
import math
import unittest

from ...car.ford.values import CAR
from ..core.limits import CURVATURE_TO_CAN
from .harness import F150_2024, FIRMWARE
from .sim import Sim


class TestF1502024QuantAndLookahead(unittest.TestCase):
  def _sim(self):
    sim = Sim(CAR.FORD_F_150_MK14, F150_2024, FIRMWARE, path_angle=None)  # the row as shipped
    self.addCleanup(sim.close)
    self.assertTrue(sim.CI.CC.bp.row.path_angle)
    return sim, sim.CI.CC.bp

  def test_curve_at_the_limit_hands_over_to_curvature(self):
    for v in (20., 31.):
      for sign in (1, -1):
        with self.subTest(v=v, sign=sign):
          sim, bp = self._sim()
          want, stalls, prev = sign * 4.8 / v**2, 0, 0
          for i in range(600):
            if sim.run(v, 0., want):
              stalls += i >= 50 and bp.last_curvature == prev and sign * bp.last_path_angle > 1
              prev = bp.last_curvature
          self.assertEqual(sim.tx_blocked, 0)
          self.assertEqual(stalls, 0)
          self.assertLessEqual(abs(bp.last_path_angle), 1)  # one step of it is the rounding's

  def test_highway_ramp_is_closer_than_plain_rounding(self):
    sim, bp = self._sim()
    bp.preview_time = bp.row.preview.t_max
    v, got, plain = 31., 0., 0.
    for i in range(3000):
      want = -.0003 + .0006 * i / 2999
      if sim.run(v, want, want) and i >= 40:
        gain = bp.row.preview.path_angle_gain(v, bp.preview_time) * CURVATURE_TO_CAN / 2000.
        got += (bp.last_curvature + gain * bp.last_path_angle - want * CURVATURE_TO_CAN)**2
        plain += (round(want * CURVATURE_TO_CAN) - want * CURVATURE_TO_CAN)**2
    self.assertEqual(sim.tx_blocked, 0)
    # 0.80 measured: this module's gain is about 0.82 here, next to the 0.85 above which the rounding is left alone
    self.assertLess(math.sqrt(got), .85 * math.sqrt(plain))


if __name__ == "__main__":
  unittest.main()
