"""GV70 approach to a stopped lead, closed loop: the real planner, LongControl and a lossy actuator (GV70Maneuver).

The A/B study behind the soft-stop calibration (V_DESIRED_BOUND_SPEED and soft_stop.low_speed_decel_gain against the baseline) is archived
in the notes (tools/analysis/oneoff/study_soft_stop.py).
"""
import math
import unittest

import numpy as np

from openpilot.selfdrive.test.longitudinal_maneuvers.gv70_maneuver import GV70Maneuver

# (actuator delivery, lag s): ideal car, a good car, the GV70 as fitted from logged drives
REALISTIC_ROWS = [(1.0, 0.0), (0.97, 0.2), (0.88, 0.6)]
MIN_STOP_GAP = 4.5  # m, behind a stopped lead (the lead MPC aims for 6.0 m)
LEAD_DISTANCE = 6.0 + 10.0 * 15.0 + 20.0  # far enough for the planner to settle at 15 m/s


def run(speed, delivery, lag, duration=60.0):
  """Final and min gap, max (real - planner speed) over the last 8 m, min request and max |jerk| below 5 m/s, and the time from 1 m/s to
  standstill, up to the first standstill after 2 s."""
  m = GV70Maneuver("soft stop", duration, initial_speed=speed, lead_relevancy=True,
                   initial_distance_lead=LEAD_DISTANCE if speed >= 10 else 80.0, use_long_control=True, model_lead_now=True,
                   actuator_delivery=delivery, actuator_lag=lag)
  m.evaluate()
  stopped = np.where((m.v_ego == 0.0) & (m.t > 2.0))[0]
  end = stopped[0] + 1 if len(stopped) else len(m.t)
  gaps, vs, vps, reqs, ts = (m.x_lead[1:end] - m.x_ego[1:end]), m.v_ego[1:end], m.v_planner[1:end], m.a_req[1:end], m.t[1:end]
  last8 = gaps <= 8.0
  low = vs < 5.0
  jerk = np.abs(np.diff(reqs)) / (ts[1] - ts[0])
  below1 = np.where(vs < 1.0)[0]
  stop = np.where(vs == 0.0)[0]
  t_stop = ts[stop[0]] - ts[below1[0]] if len(stop) and len(below1) else float('nan')
  return {'final': gaps[-1], 'min': gaps.min(),
          'drift': float(np.max(vs[last8] - vps[last8])) if last8.any() else float('nan'),
          'minreq': float(reqs[low].min()) if low.any() else float('nan'),
          'jerk': float(jerk[low[1:]].max()) if low[1:].any() else float('nan'), 't1': t_stop}


class TestSoftStop(unittest.TestCase):
  def test_stopped_lead_gap(self):
    for delivery, lag in REALISTIC_ROWS:
      for v0 in (5., 10., 15.):
        with self.subTest(delivery=delivery, lag=lag, v0=v0):
          r = run(v0, delivery, lag)
          self.assertTrue(math.isfinite(r['t1']), "did not come to a standstill")
          self.assertGreaterEqual(r['min'], MIN_STOP_GAP)
          self.assertGreaterEqual(r['minreq'], -2.5 if v0 > 5. else -2.0)
          self.assertLessEqual(r['jerk'], 2.0)
          self.assertLessEqual(r['drift'], 0.1)


if __name__ == "__main__":
  unittest.main()
