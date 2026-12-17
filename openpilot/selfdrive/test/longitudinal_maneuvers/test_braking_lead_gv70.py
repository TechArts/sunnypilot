"""GV70 following a car that brakes while the model predicts it at its current speed (route da 14:44, 2026-12-03: the lead slowed from 33 to
21 mph at about -2 m/s^2, the model's lead accel lagged the radar's, and openpilot asked -0.95 m/s^2 where the radar-only trajectory asks
-2.6). Closed loop with the real planner, LongControl and the GV70's measured actuator (0.88 delivery, 0.6 s lag), aggressive personality.
Upstream's rule (the radar trajectory only once the radar asks 2.5-3.5 m/s^2) gives -1.64 m/s^2 one second into the braking and an 18.2 m
closest gap; the fork's (for a radar lead, the more pessimistic trajectory blended in as its accel goes from -0.5 to -1.0 m/s^2) -2.02 and 19.4 m.
"""
import unittest

import numpy as np

from openpilot.selfdrive.test.longitudinal_maneuvers.gv70_maneuver import GV70Maneuver

V0, GAP0, A_LEAD, V_END, T_BRAKE = 13.8, 28.0, -2.0, 9.4, 3.0  # m/s, m, m/s^2, m/s, s: da 14:44 (31 mph behind a car 28 m ahead)
MAX_EARLY_REQ = -1.9  # m/s^2: the request 1-2 s after the lead starts braking must reach this
MIN_GAP = 19.0  # m


class TestBrakingLeadGV70(unittest.TestCase):
  def test_brakes_with_a_braking_lead_the_model_under_predicts(self):
    t1 = T_BRAKE + (V0 - V_END) / -A_LEAD
    m = GV70Maneuver('braking lead', 15.0, lead_relevancy=True, initial_speed=V0, initial_distance_lead=GAP0,
                     breakpoints=[0.0, T_BRAKE, t1, 15.0], speed_lead_values=[V0, V0, V_END, V_END], cruise_values=[20.0] * 4,
                     use_long_control=True, model_lead_now=True, actuator_delivery=0.88, actuator_lag=0.6, personality=2)
    m.evaluate()
    t, gaps, reqs = m.t[1:], m.x_lead[1:len(m.t)] - m.x_ego[1:], m.a_req[1:]
    i0, i1 = np.searchsorted(t, [T_BRAKE + 1.0, T_BRAKE + 2.0])
    self.assertLessEqual(reqs[i0:i1].min(), MAX_EARLY_REQ)
    self.assertGreaterEqual(gaps.min(), MIN_GAP)


if __name__ == "__main__":
  unittest.main()
