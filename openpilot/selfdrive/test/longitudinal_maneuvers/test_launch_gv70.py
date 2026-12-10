"""GV70 launch from a stop, closed loop: behind a car that creeps forward and stops again (route 7d 20:48-20:57) and behind a car that
drives away, with the real planner, LongControl and a lossy actuator (GV70Maneuver, the model predicting the lead at its current speed).

Result 2026-11-26 (the old plant simulator): on the creep-and-stop leads the smallest gap was 4.14 m, drive-away launches lost at most 0.3 m,
and the logged launches the old build closed to 1.45-2.8 m kept 3.8-9.1 m (3.47 m on the 0.80/0.7 stress row, `4a` 5:51). A dedicated launch
guard was not needed. That study, with its logged-launch half, is archived in the notes (tools/analysis/oneoff/study_launch_gv70.py).
On Maneuver (2026-12-01: radard's filtered lead accel instead of the plant's raw difference) the creep stops are 0.1-0.3 m closer on the
0.80/0.7 stress row (3.88 m behind the 6.0 m / 4.0 m/s creep); drive-away gaps and times to 3 m/s are unchanged within 0.2 s.
"""
import unittest

import numpy as np

from openpilot.selfdrive.test.longitudinal_maneuvers.gv70_maneuver import GV70Maneuver

ROWS = [(1.0, 0.0), (0.88, 0.6), (0.80, 0.7)]  # (decel delivery, lag s): ideal, the GV70's measured worst, the soft-stop stress row
MIN_CREEP_GAP = 3.8  # m: behind a car that creeps forward and stops again (route 7d: the old build closed to 1.45 m)
AWAY_GAP_LOSS = 0.5  # m: a car driving away may not be followed closer than its start gap minus this
MAX_AWAY_T3 = 8.0  # s from standstill to 3 m/s behind a car driving away


def creep(gap, v_peak, a_up=1.2, hold=0.5, a_down=-1.5, t_start=2.0):
  """The car ahead starts at t_start, accelerates to v_peak, holds it, then brakes to a stop (7d: 4.25 m, 2.6 m/s, -1.5 m/s^2)."""
  t1 = t_start + v_peak / a_up
  t2 = t1 + hold
  t3 = t2 + v_peak / -a_down
  return gap, [0.0, t_start, t1, t2, t3, 60.0], [0.0, 0.0, v_peak, v_peak, 0.0, 0.0]


def drive_away(gap, a_up=1.5, v_end=12.0, t_start=2.0):
  t1 = t_start + v_end / a_up
  return gap, [0.0, t_start, t1, 60.0], [0.0, 0.0, v_end, v_end]


SCENARIOS = {
  'creep 4.3 m, 2.6 m/s, -1.5 (7d)': creep(4.25, 2.6),
  'creep 4.3 m, 4.0 m/s, -1.5': creep(4.25, 4.0),
  'creep 4.3 m, 2.6 m/s, -2.5': creep(4.25, 2.6, a_down=-2.5),
  'creep 3.5 m, 1.5 m/s, -1.5': creep(3.5, 1.5),
  'creep 6.0 m, 4.0 m/s, -2.5': creep(6.0, 4.0, a_down=-2.5),
  'away 4.3 m, 1.5 m/s2': drive_away(4.25),
  'away 6.0 m, 1.0 m/s2': drive_away(6.0, a_up=1.0),
  'away 8.0 m, 2.0 m/s2': drive_away(8.0, a_up=2.0),
}


def run(scenario, delivery, lag, duration=25.0, v_cruise=36.0):
  """The smallest gap, the gap at the end, the highest request and speed, and the time to 3 m/s."""
  gap0, bps, vls = SCENARIOS[scenario]
  m = GV70Maneuver(scenario, duration, lead_relevancy=True, initial_distance_lead=gap0, breakpoints=bps, speed_lead_values=vls,
                   cruise_values=[v_cruise] * len(bps), use_long_control=True, model_lead_now=True, actuator_delivery=delivery,
                   actuator_lag=lag)
  m.evaluate()
  gaps, vs, reqs, ts = m.x_lead[1:len(m.t)] - m.x_ego[1:], m.v_ego[1:], m.a_req[1:], m.t[1:]
  fast = np.where(vs >= 3.0)[0]
  return {'min': float(gaps.min()), 'end': float(gaps[-1]), 'maxreq': float(reqs.max()), 'v_max': float(vs.max()),
          't3': float(ts[fast[0]] - ts[0]) if len(fast) else float('nan')}


class TestLaunchGV70(unittest.TestCase):
  def test_synthetic_launch_gaps(self):
    for delivery, lag in ROWS:
      for name, (gap0, _, _) in SCENARIOS.items():
        with self.subTest(delivery=delivery, lag=lag, scenario=name):
          r = run(name, delivery, lag)
          if name.startswith('creep'):
            self.assertGreaterEqual(r['min'], min(gap0, MIN_CREEP_GAP))
            self.assertGreaterEqual(r['end'], MIN_CREEP_GAP)
          else:
            self.assertGreaterEqual(r['min'], gap0 - AWAY_GAP_LOSS)
            self.assertLessEqual(r['t3'], MAX_AWAY_T3)


if __name__ == "__main__":
  unittest.main()
