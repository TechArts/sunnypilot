from types import SimpleNamespace

import numpy as np

from openpilot.cereal import log
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.lib import cruise_gain as cg
from openpilot.selfdrive.modeld.constants import ModelConstants

P = log.LongitudinalPersonality
NO_LEAD = SimpleNamespace(present=False, dRel=0.0, vLead=0.0)


def model(v0: float, a: float = 0.1, v_end: float | None = None):
  v_end = v0 + 2.0 if v_end is None else v_end
  v = np.interp(ModelConstants.T_IDXS, [0.0, 10.0], [v0, v_end])
  x = np.concatenate(([0.0], np.cumsum(np.diff(ModelConstants.T_IDXS) * (v[1:] + v[:-1]) / 2.0)))
  return SimpleNamespace(action=SimpleNamespace(desiredAcceleration=a), velocity=SimpleNamespace(x=list(v)), position=SimpleNamespace(x=list(x)))


def sm(v: float, md, lead=NO_LEAD, personality=P.aggressive, lead2=NO_LEAD):
  return {'carState': SimpleNamespace(vEgo=v), 'modelV2': md, 'radarState': SimpleNamespace(leadOne=lead, leadTwo=lead2),
          'selfdriveState': SimpleNamespace(personality=personality)}


class TestCruiseGain(OpenpilotTestCase):
  def run_frames(self, boost, s, n, e2e=0.1, v_cruise=21.0, map_m=None, map_light=False, map_green=False):
    out = None
    for _ in range(n):
      out = boost.update(s, e2e, 0.0, v_cruise, map_m, map_light, map_green)
    return out

  def test_clear_road_gains_toward_the_set_speed(self):
    # set 47 mph (21 m/s) at 33 mph (14.7 m/s), the model crawling at +0.1: the gain is the 15 m/s cap
    out = self.run_frames(cg.CruiseGain(), sm(14.7, model(14.7)), 100)
    assert abs(out - np.interp(14.7, cg.GAIN_MAX_BP, cg.GAIN_MAX_V)) < 0.02

  def test_blends_in_over_a_second(self):
    b = cg.CruiseGain()
    first = self.run_frames(b, sm(14.7, model(14.7)), 1)
    assert 0.1 <= first < 0.2
    assert self.run_frames(b, sm(14.7, model(14.7)), 20) > 0.5

  def test_near_the_set_speed_it_eases_off(self):
    out = self.run_frames(cg.CruiseGain(), sm(20.5, model(20.5)), 100)
    assert abs(out - cg.GAIN_K * 0.5) < 0.02

  def test_a_model_lunge_is_held_to_the_gain(self):
    assert self.run_frames(cg.CruiseGain(), sm(11.0, model(11.0, a=1.05)), 100, e2e=1.05) < 0.95

  def test_personality_scales(self):
    out = self.run_frames(cg.CruiseGain(), sm(14.7, model(14.7), personality=P.relaxed), 100)
    assert abs(out - cg.GAIN_SCALE_RELAXED * np.interp(14.7, cg.GAIN_MAX_BP, cg.GAIN_MAX_V)) < 0.02

  def test_gates_leave_the_models_accel(self):
    cases = {
      'below 10 mph': sm(3.0, model(3.0)),
      'model braking': sm(14.7, model(14.7, a=-0.5)),
      'plan slows': sm(14.7, model(14.7, v_end=8.0)),
      'slower lead within reach': sm(14.7, model(14.7), SimpleNamespace(present=True, dRel=40.0, vLead=9.0)),
      'lead at our speed inside 2 s': sm(14.7, model(14.7), SimpleNamespace(present=True, dRel=30.0, vLead=14.7)),
    }
    for why, s in cases.items():
      assert self.run_frames(cg.CruiseGain(), s, 50) == 0.1, why
    assert self.run_frames(cg.CruiseGain(), sm(14.7, model(14.7)), 50, map_m=120.0) == 0.1, 'mapped light 120 m ahead'

  def test_gains_behind_a_lead_pulling_away_and_far_leads(self):
    for lead in (SimpleNamespace(present=True, dRel=20.0, vLead=17.0), SimpleNamespace(present=True, dRel=120.0, vLead=10.0)):
      assert self.run_frames(cg.CruiseGain(), sm(14.7, model(14.7), lead), 100) > 0.7

  def test_a_shut_gate_drops_at_once(self):
    b = cg.CruiseGain()
    self.run_frames(b, sm(14.7, model(14.7)), 100)
    assert self.run_frames(b, sm(14.7, model(14.7, a=-0.5)), 1, e2e=-0.5) == -0.5
    assert self.run_frames(b, sm(14.7, model(14.7)), 1) < 0.2  # and comes back over ~1 s

  def test_fades_smoothly_as_the_model_starts_to_slow(self):
    # review: de 1:20.1 stepped +0.83 -> -0.11 in one frame when the plan's slowdown crossed the old yes/no margin
    b = cg.CruiseGain()
    prev = self.run_frames(b, sm(14.7, model(14.7)), 100)
    for k in range(1, 40):
      a = -0.3 * k / 40
      out = self.run_frames(b, sm(14.7, model(14.7, a=a, v_end=14.7 - 1.5 * k / 40)), 1, e2e=a)
      assert prev - out < 0.15, f"step {prev:+.2f} -> {out:+.2f}"
      prev = out
    assert out < -0.2  # faded out to the model's -0.29 (a yes/no gate would hold the gain here)

  def test_a_lead_at_our_speed_fades_it_with_the_gap(self):
    # review: de 5:21.75, a lead at our speed crossing the 6 s gap dropped the old hard gate by 0.63 m/s^2 in a frame
    b = cg.CruiseGain()
    v = 13.3
    prev = self.run_frames(b, sm(v, model(v), SimpleNamespace(present=True, dRel=60.0, vLead=13.8)), 100)
    assert prev > 0.7
    for d in np.arange(60.0, 20.0, -0.25):
      out = self.run_frames(b, sm(v, model(v), SimpleNamespace(present=True, dRel=float(d), vLead=13.8)), 1)
      assert prev - out < 0.15, f"{d:.1f} m: {prev:+.2f} -> {out:+.2f}"
      prev = out
    assert out == 0.1

  def test_closes_to_the_follow_gap_behind_a_lead_at_our_speed(self):
    # 2026-12-07 SpeedGainAnalyst: the 6 s gate held the car 3.1 s behind leads at its own speed (up to 175 m at 65 mph)
    v = 29.0
    lead = SimpleNamespace(present=True, dRel=2.6 * v + 6.0, vLead=v)
    assert self.run_frames(cg.CruiseGain(), sm(v, model(v), lead), 100, v_cruise=35.0) > 0.5

  def test_a_lead_pulling_away_keeps_it_until_under_the_lower_margin(self):
    b = cg.CruiseGain()
    v = 14.7

    def near(dv):
      return sm(v, model(v), SimpleNamespace(present=True, dRel=20.0, vLead=v + dv))

    assert self.run_frames(b, near(1.2), 100) > 0.7
    assert self.run_frames(b, near(0.6), 20) > 0.7  # radar dv noise under the +1.0 entry no longer shuts it
    assert self.run_frames(b, near(0.2), 20) == 0.1

  def test_a_closing_lead_fades_it_by_the_time_to_reach_the_follow_distance(self):
    v, v_lead = 29.0, 24.0
    d_follow = 1.25 * v + 6.0
    far = SimpleNamespace(present=True, dRel=d_follow + 12.0 * (v - v_lead), vLead=v_lead)
    near = SimpleNamespace(present=True, dRel=d_follow + 4.0 * (v - v_lead), vLead=v_lead)
    assert self.run_frames(cg.CruiseGain(), sm(v, model(v), far), 100, v_cruise=35.0) > 0.5
    assert self.run_frames(cg.CruiseGain(), sm(v, model(v), near), 100, v_cruise=35.0) == 0.1

  def test_a_cut_in_fades_the_gain_over_half_a_second(self):
    # 4c: a lead gate shutting dropped the plan by 0.36-0.45 m/s^2 in one frame, 1.0-1.6 times a minute (SpeedGainAnalyst)
    b = cg.CruiseGain()
    v = 14.7
    prev = self.run_frames(b, sm(v, model(v)), 100)
    cut_in = sm(v, model(v), SimpleNamespace(present=True, dRel=15.0, vLead=v))
    for _ in range(int(0.5 / b.dt)):
      out = self.run_frames(b, cut_in, 1)
      assert prev - out < 0.15, f"{prev:+.2f} -> {out:+.2f}"
      prev = out
    assert out == 0.1

  def test_never_lifts_the_model_at_the_set_speed_or_on_force_decel(self):
    for v_cruise in (14.7, 0.0):
      assert self.run_frames(cg.CruiseGain(), sm(14.7, model(14.7, a=-0.1)), 100, e2e=-0.1, v_cruise=v_cruise) == -0.1

  def test_lead_two_gates(self):
    s = sm(14.7, model(14.7), lead2=SimpleNamespace(present=True, dRel=50.0, vLead=10.0))
    assert self.run_frames(cg.CruiseGain(), s, 50) == 0.1

  def test_a_dropped_map_lookup_is_held_a_second(self):
    b = cg.CruiseGain()
    self.run_frames(b, sm(14.7, model(14.7)), 1, map_m=140.0)
    assert self.run_frames(b, sm(14.7, model(14.7)), int(cg.MAP_KEEP_S / b.dt) - 1) == 0.1  # None lookups: still gated
    assert self.run_frames(b, sm(14.7, model(14.7)), 40) > 0.3  # then it clears

  def test_map_hold(self):
    # 18 m/s (40 mph): a stop at 1.3 m/s^2 takes 125 m, so the hold starts 128 m short of the line (dd 2:25, where openpilot sped up)
    assert not cg.map_hold(18.0, 132.0) and cg.map_hold(18.0, 124.0)
    assert not cg.map_hold(18.0, None)
    assert not cg.map_hold(4.0, 5.0)  # below 10 mph: launches from the line it stands at
    assert not cg.map_hold(8.0, 60.0)  # 18 mph after a launch, the next light 60 m on: 0.56 m/s^2
    b = cg.CruiseGain()
    self.run_frames(b, sm(18.0, model(18.0)), 1, map_m=80.0)
    assert b.hold
    self.run_frames(b, sm(18.0, model(18.0)), 1, map_m=None)
    assert b.hold  # the distance is kept through a dropped lookup
    assert not cg.map_hold(18.0, -2.0)  # past the line (the kept distance runs negative for up to 1 s)

  def test_a_light_is_not_held_on_the_go_side(self):
    # 18 m/s: a stop takes 3.0 m/s^2 from 57 m. Closer, a yellow is driven through, so a light's hold ends there for good (a stop sign
    # keeps it to the line); a lookup that jitters back over 57 m doesn't bring it back, the next light does
    assert not cg.go_side(18.0, 60.0) and cg.go_side(18.0, 50.0)
    for light in (True, False):
      b = cg.CruiseGain()
      self.run_frames(b, sm(18.0, model(18.0)), 1, map_m=80.0, map_light=light)
      assert b.hold
      self.run_frames(b, sm(18.0, model(18.0)), 1, map_m=50.0, map_light=light)
      assert b.hold != light
      self.run_frames(b, sm(18.0, model(18.0)), 1, map_m=None)
      assert b.hold != light  # through a dropped lookup
      self.run_frames(b, sm(18.0, model(18.0)), 1, map_m=58.0, map_light=light)
      assert b.hold != light
      self.run_frames(b, sm(18.0, model(18.0)), 1, map_m=124.0, map_light=light)  # the next light
      assert b.hold

  def test_a_queue_pulling_away_on_green_is_not_held(self):
    # stopped 40 m back from the line; the light goes green and the car launches at 1.5 m/s^2: from 16 mph the line would trip the
    # physics (22 m left), but the car was below 10 mph for this light; also with the lookup out for 1.2 s from 6 m/s (past MAP_KEEP_S)
    for dropout in (False, True):
      b = cg.CruiseGain()
      v, d, out = 0.0, 40.0, 0.0
      self.run_frames(b, sm(v, model(v)), 5, map_m=d)
      while d > 6.0:
        v += 1.5 * b.dt
        d -= v * b.dt
        lost = dropout and v >= 6.0 and out < 1.2
        out += b.dt if lost else 0.0
        self.run_frames(b, sm(v, model(v, a=1.5)), 1, map_m=None if lost else d)
        assert not b.hold, f"dropout {dropout}: held at {v * 2.237:.0f} mph, {d:.0f} m"
      assert out >= 1.2 or not dropout
      self.run_frames(b, sm(v, model(v, a=1.5)), 30)  # the line passed: the lookup has no light
      self.run_frames(b, sm(18.0, model(18.0)), 1, map_m=124.0)  # the next light, approached at 40 mph
      assert b.hold

  def test_the_next_light_re_arms_without_a_gap(self):
    b = cg.CruiseGain()
    self.run_frames(b, sm(3.0, model(3.0)), 1, map_m=8.0)  # creeping at the first light
    self.run_frames(b, sm(18.0, model(18.0)), 1, map_m=124.0)  # its line passed, the next one comes straight in
    assert b.hold

  def test_a_green_read_at_the_light_lifts_the_gate_and_hold(self):
    # 40 mph, 90 m out: a stop would take 1.9 m/s^2, inside the hold (1.3-3.0); the driver: read green, drive as on a clear road
    v = 17.9
    b = cg.CruiseGain()
    out = self.run_frames(b, sm(v, model(v)), 100, map_m=90.0, map_light=True, map_green=True)
    assert not b.hold and b.green_lift
    assert out > 0.5  # the gain at 40 mph under a 47 mph set speed
    b = cg.CruiseGain()  # none, amber, red, a stale message or wait_for_green off: not green
    assert self.run_frames(b, sm(v, model(v)), 100, map_m=90.0, map_light=True) == 0.1
    assert b.hold and not b.green_lift

  def test_the_hold_comes_back_once_the_green_is_gone(self):
    v = 17.9
    b = cg.CruiseGain()
    self.run_frames(b, sm(v, model(v)), 50, map_m=100.0, map_light=True, map_green=True)
    assert not b.hold
    out = self.run_frames(b, sm(v, model(v)), 1, map_m=99.0, map_light=True)  # amber read at 99 m: a 1.7 m/s^2 stop
    assert b.hold and not b.green_lift and out == 0.1  # the model's accel at once, capped by the planner
    self.run_frames(b, sm(v, model(v)), 1, map_m=98.0, map_light=True, map_green=True)
    assert not b.hold

  def test_an_amber_read_on_the_go_side_after_a_green_is_driven_through(self):
    b = cg.CruiseGain()
    for d in (100.0, 80.0, 60.0, 50.0):  # 40 mph, 50 m: a stop would take 3.4 m/s^2, past GO_SIDE_DECEL
      self.run_frames(b, sm(17.9, model(17.9)), 1, map_m=d, map_light=True, map_green=True)
    # the amber read once slowed to 16 m/s at 49 m: 2.78 m/s^2 on its own would hold again; the go side passed during the green keeps it off
    assert not cg.go_side(16.0, 49.0) and cg.map_hold(16.0, 49.0)
    self.run_frames(b, sm(16.0, model(16.0)), 1, map_m=49.0, map_light=True)
    assert not b.hold

  def test_a_stop_sign_ignores_the_light(self):
    v = 17.9
    for green in (False, True):
      b = cg.CruiseGain()
      assert self.run_frames(b, sm(v, model(v)), 100, map_m=90.0, map_light=False, map_green=green) == 0.1
      assert b.hold and not b.green_lift


class TestEvenStop(OpenpilotTestCase):
  """The even-stop shadow: a steady stop to the mapped light's line once the model has been stopping for it."""
  V = 20.6  # m/s (46 mph)

  def drive(self, es, frames, map_m=120.0, a=-0.5, v_end=8.0, lead=NO_LEAD, light=True, v=V):
    md, rs = model(v, a=a, v_end=v_end), SimpleNamespace(leadOne=lead, leadTwo=NO_LEAD)
    for _ in range(frames):
      out = es.update(v, md, rs, map_m, light, 1.25)
    return out

  def test_a_stop_once_the_model_has_been_braking_for_a_while(self):
    es = cg.EvenStop()
    assert self.drive(es, int(cg.EVEN_SUSTAIN_S / es.dt) - 1) == 0.0
    out = self.drive(es, 1)
    assert abs(out + self.V ** 2 / (2.0 * (120.0 - 3.0))) < 1e-6  # v^2 / 2d to 3 m short of the line: -1.81

  def test_the_10s_speed_jumping_back_neither_resets_nor_ends_it(self):
    # 116 3:36: the model's 10 s speed read 0.46, 0.87, 0.43, 0.86, 0.94 of the car's on successive frames while its accel fell steadily
    es = cg.EvenStop()
    self.drive(es, 4)
    self.drive(es, 1, v_end=0.9 * self.V)
    assert self.drive(es, int(cg.EVEN_SUSTAIN_S / es.dt) - 5) < -1.0
    assert self.drive(es, 1, v_end=0.9 * self.V) < -1.0
    es = cg.EvenStop()  # one frame of the 10 s speed down is enough
    self.drive(es, 1)
    assert self.drive(es, int(cg.EVEN_SUSTAIN_S / es.dt) - 1, v_end=0.9 * self.V) < -1.0

  def test_no_stop_unless_the_model_is_stopping_at_a_mapped_light(self):
    cases = {
      'model coasting': {'a': -0.1},
      'plan keeps its speed': {'v_end': 18.0},
      'a stop sign': {'light': False},
      'light past the gate': {'map_m': 200.0},
      'slower car short of the line': {'lead': SimpleNamespace(present=True, dRel=60.0, vLead=5.0)},
      'below 10 mph': {'v': 4.0, 'v_end': 0.0},
    }
    for why, kw in cases.items():
      assert self.drive(cg.EvenStop(), 60, **kw) == 0.0, why

  def test_moving_traffic_past_the_line_does_not_stop_it(self):
    # 116 3:36: cars past the yellow at 13-16 m/s, the model slowing well short of following them
    assert self.drive(cg.EvenStop(), 60, lead=SimpleNamespace(present=True, dRel=150.0, vLead=14.0)) < -1.0

  def test_a_slow_queue_past_the_line_keeps_it_off_for_that_light(self):
    # 118 7:29: the model slowing for a queue past a green light; the radar then drops the queue for frames
    es = cg.EvenStop()
    assert self.drive(es, 60, lead=SimpleNamespace(present=True, dRel=125.0, vLead=3.0)) == 0.0
    assert self.drive(es, 60, map_m=110.0) == 0.0, 'radar dropout, same light'
    assert self.drive(es, 60, map_m=140.0) < -1.0, 'the next light re-arms it'

  def test_go_side_stays_off_for_that_light(self):
    # 46 mph, the model starts stopping 60 m out: 3.9 m/s^2, past GO_SIDE_DECEL
    es = cg.EvenStop()
    assert self.drive(es, 60, map_m=60.0) == 0.0
    assert self.drive(es, 60, map_m=40.0, v=12.0) == 0.0, 'closer and slower, still the same light'
    assert self.drive(es, 60, map_m=140.0) < -1.0, 'the next light re-arms it'

  def test_the_latch_survives_slow_frames_and_lookup_outages(self):
    es = cg.EvenStop()
    assert self.drive(es, 60, lead=SimpleNamespace(present=True, dRel=125.0, vLead=3.0)) == 0.0
    self.drive(es, 1, v=4.0)
    assert self.drive(es, 60, map_m=100.0) == 0.0, 'one frame under 10 mph'
    self.drive(es, 30, map_m=None)
    assert self.drive(es, 60, map_m=70.0, v=15.0) == 0.0, '1.5 s without the lookup'
    es = cg.EvenStop()
    self.drive(es, 60, map_m=100.0, lead=SimpleNamespace(present=True, dRel=90.0, vLead=3.0))
    self.drive(es, 120, map_m=None)
    assert self.drive(es, 60, map_m=80.0) < -1.0, 'the latched line passed during the outage: a new light'

  def test_ends_when_the_model_stops_braking_or_a_car_cuts_in(self):
    for why, kw in {'model accel > 0': {'a': 0.2}, 'cut-in': {'lead': SimpleNamespace(present=True, dRel=30.0, vLead=10.0)}}.items():
      es = cg.EvenStop()
      assert self.drive(es, 30) < -1.0
      assert self.drive(es, 1, **kw) == 0.0, why

  def test_ends_at_the_line_and_never_carries_to_the_next_light(self):
    es = cg.EvenStop()
    assert self.drive(es, 30) < -1.0
    assert self.drive(es, 1, map_m=40.0) < -1.0
    assert self.drive(es, 1, map_m=4.0) == 0.0, 'at the line'
    es = cg.EvenStop()
    self.drive(es, 30)
    assert self.drive(es, 1, map_m=240.0, a=-0.1) == 0.0, 'the lookup handed over to the next light'

  def test_the_plan_is_unchanged(self):
    # shadow: CruiseGain returns the same accel with the even stop on as with it stubbed out, near a mapped light, past the gate, without
    b, ref = cg.CruiseGain(), cg.CruiseGain()
    ref.even_stop.update = lambda *args: 0.0
    on = False
    for map_m in (120.0, 200.0, None):
      for a, v_end, e2e in ((-0.5, 8.0, -0.5), (0.1, 22.0, 0.1)):
        s = sm(self.V, model(self.V, a=a, v_end=v_end))
        for _ in range(30):
          assert b.update(s, e2e, 0.0, 25.0, map_m, True) == ref.update(s, e2e, 0.0, 25.0, map_m, True)
          on = on or b.even_stop.accel < 0.0
    assert on, 'the even stop was on while the outputs matched'
