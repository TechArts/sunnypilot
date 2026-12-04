from types import SimpleNamespace

import numpy as np

from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.controls.lib import accel_boost as ab
from openpilot.selfdrive.modeld.constants import ModelConstants

P = log.LongitudinalPersonality
NO_LEAD = SimpleNamespace(present=False, dRel=0.0, vLead=0.0)


def model(v0: float, a: float = 0.1, v_end: float | None = None):
  v_end = v0 + 2.0 if v_end is None else v_end
  return SimpleNamespace(action=SimpleNamespace(desiredAcceleration=a),
                         velocity=SimpleNamespace(x=list(np.interp(ModelConstants.T_IDXS, [0.0, 10.0], [v0, v_end]))))


def sm(v: float, md, lead=NO_LEAD, personality=P.aggressive, lead2=NO_LEAD):
  return {'carState': SimpleNamespace(vEgo=v), 'modelV2': md, 'radarState': SimpleNamespace(leadOne=lead, leadTwo=lead2),
          'selfdriveState': SimpleNamespace(personality=personality)}


class TestCruiseGain(OpenpilotTestCase):
  def run_frames(self, boost, s, n, e2e=0.1, v_cruise=21.0, map_m=None):
    out = None
    for _ in range(n):
      out = boost.update(s, e2e, 0.0, v_cruise, map_m)
    return out

  def test_clear_road_gains_toward_the_set_speed(self):
    # set 47 mph (21 m/s) at 33 mph (14.7 m/s), the model crawling at +0.1: the gain is the 15 m/s cap
    out = self.run_frames(ab.AccelBoost(), sm(14.7, model(14.7)), 100)
    assert abs(out - np.interp(14.7, ab.GAIN_MAX_BP, ab.GAIN_MAX_V)) < 0.02

  def test_blends_in_over_a_second(self):
    b = ab.AccelBoost()
    first = self.run_frames(b, sm(14.7, model(14.7)), 1)
    assert 0.1 <= first < 0.2
    assert self.run_frames(b, sm(14.7, model(14.7)), 20) > 0.5

  def test_near_the_set_speed_it_eases_off(self):
    out = self.run_frames(ab.AccelBoost(), sm(20.5, model(20.5)), 100)
    assert abs(out - ab.GAIN_K * 0.5) < 0.02

  def test_a_model_lunge_is_held_to_the_gain(self):
    assert self.run_frames(ab.AccelBoost(), sm(11.0, model(11.0, a=1.05)), 100, e2e=1.05) < 0.95

  def test_personality_scales(self):
    out = self.run_frames(ab.AccelBoost(), sm(14.7, model(14.7), personality=P.relaxed), 100)
    assert abs(out - ab.GAIN_SCALE_RELAXED * np.interp(14.7, ab.GAIN_MAX_BP, ab.GAIN_MAX_V)) < 0.02

  def test_gates_leave_the_models_accel(self):
    cases = {
      'below 10 mph': sm(3.0, model(3.0)),
      'model braking': sm(14.7, model(14.7, a=-0.5)),
      'plan slows': sm(14.7, model(14.7, v_end=8.0)),
      'slower lead': sm(14.7, model(14.7), SimpleNamespace(present=True, dRel=70.0, vLead=9.0)),
      'lead at our speed': sm(14.7, model(14.7), SimpleNamespace(present=True, dRel=40.0, vLead=14.7)),
    }
    for why, s in cases.items():
      assert self.run_frames(ab.AccelBoost(), s, 50) == 0.1, why
    assert self.run_frames(ab.AccelBoost(), sm(14.7, model(14.7)), 50, map_m=120.0) == 0.1, 'mapped light 120 m ahead'

  def test_gains_behind_a_lead_pulling_away_and_far_leads(self):
    for lead in (SimpleNamespace(present=True, dRel=20.0, vLead=17.0), SimpleNamespace(present=True, dRel=120.0, vLead=10.0)):
      assert self.run_frames(ab.AccelBoost(), sm(14.7, model(14.7), lead), 100) > 0.7

  def test_a_shut_gate_drops_at_once(self):
    b = ab.AccelBoost()
    self.run_frames(b, sm(14.7, model(14.7)), 100)
    assert self.run_frames(b, sm(14.7, model(14.7, a=-0.5)), 1, e2e=-0.5) == -0.5
    assert self.run_frames(b, sm(14.7, model(14.7)), 1) < 0.2  # and comes back over ~1 s

  def test_fades_smoothly_as_the_model_starts_to_slow(self):
    # review: de 1:20.1 stepped +0.83 -> -0.11 in one frame when the plan's slowdown crossed the old yes/no margin
    b = ab.AccelBoost()
    prev = self.run_frames(b, sm(14.7, model(14.7)), 100)
    for k in range(1, 40):
      a = -0.3 * k / 40
      out = self.run_frames(b, sm(14.7, model(14.7, a=a, v_end=14.7 - 1.5 * k / 40)), 1, e2e=a)
      assert prev - out < 0.15, f"step {prev:+.2f} -> {out:+.2f}"
      prev = out
    assert out < -0.2  # faded out to the model's -0.29 (a yes/no gate would hold the gain here)

  def test_a_lead_at_our_speed_fades_it_with_the_gap(self):
    # review: de 5:21.75, a lead at our speed crossing the 6 s gap dropped the old hard gate by 0.63 m/s^2 in a frame
    b = ab.AccelBoost()
    v = 13.3
    prev = self.run_frames(b, sm(v, model(v), SimpleNamespace(present=True, dRel=90.0, vLead=13.8)), 100)
    assert prev > 0.7
    for d in np.arange(90.0, 50.0, -0.25):
      out = self.run_frames(b, sm(v, model(v), SimpleNamespace(present=True, dRel=float(d), vLead=13.8)), 1)
      assert prev - out < 0.15, f"{d:.1f} m: {prev:+.2f} -> {out:+.2f}"
      prev = out
    assert out == 0.1

  def test_never_lifts_the_model_at_the_set_speed_or_on_force_decel(self):
    for v_cruise in (14.7, 0.0):
      assert self.run_frames(ab.AccelBoost(), sm(14.7, model(14.7, a=-0.1)), 100, e2e=-0.1, v_cruise=v_cruise) == -0.1

  def test_lead_two_gates(self):
    s = sm(14.7, model(14.7), lead2=SimpleNamespace(present=True, dRel=50.0, vLead=10.0))
    assert self.run_frames(ab.AccelBoost(), s, 50) == 0.1

  def test_a_dropped_map_lookup_is_held_a_second(self):
    b = ab.AccelBoost()
    self.run_frames(b, sm(14.7, model(14.7)), 1, map_m=140.0)
    assert self.run_frames(b, sm(14.7, model(14.7)), int(ab.MAP_HOLD_S / b.dt) - 1) == 0.1  # None lookups: still gated
    assert self.run_frames(b, sm(14.7, model(14.7)), 40) > 0.3  # then it clears


class TestSignalAhead(OpenpilotTestCase):
  def test_signal_ahead_m(self):
    from openpilot.sunnypilot.selfdrive.controls.lib import wait_for_green as wfg
    from openpilot.sunnypilot.selfdrive.controls.lib.map_signals import CROSSING_LIGHT, LIGHT, STOP_SIGN
    w = wfg.WaitForGreen(signals=SimpleNamespace())
    for kind in (LIGHT, STOP_SIGN, CROSSING_LIGHT):
      w.map_valid, w.ahead_kind, w.ahead_distance = True, kind, 80.0
      assert w.signal_ahead_m() == 80.0
    w.ahead_kind = -1
    assert w.signal_ahead_m() is None
    w.map_valid, w.ahead_kind = False, LIGHT
    assert w.signal_ahead_m() is None

  def test_the_planner_passes_the_map_gate(self):
    from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlannerSP
    p = SimpleNamespace(wait_for_green=None)
    assert LongitudinalPlannerSP.map_signal_ahead_m(p) is None
    p.wait_for_green = SimpleNamespace(signal_ahead_m=lambda: 60.0)
    assert LongitudinalPlannerSP.map_signal_ahead_m(p) == 60.0
