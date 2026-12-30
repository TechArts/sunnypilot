"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from types import SimpleNamespace

from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.lib.red_light_alert import COAST_AFTER_GAS_S, RedLightAlertHelper, map_red_late, \
  model_stop_distance, red_ahead_not_slowing
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE

CFG = DEFAULT_PROFILE.red_light
IDX_N = 33
V_CRUISING = 20.0
FRAMES_HOLD = round(CFG.hold_s / DT_MDL)
FRAMES_REARM = round(CFG.rearm_clear_s / DT_MDL)


class RedLightTestCase(OpenpilotTestCase):
  """Every test runs in its own params prefix (OpenpilotTestCase) with the alert turned on."""
  def setup_method(self):
    Params().put_bool("RedLightAlert", True, block=True)


# a fixture: OpenpilotTestCase passes it to every test that takes a helper argument
def helper():
  return RedLightAlertHelper(openpilot_longitudinal=True)


def path(stop_dist=None, v_end=0.0):
  """Model path: cruising, or ending at v_end after stop_dist metres."""
  if stop_dist is None:
    return [V_CRUISING * i for i in range(IDX_N)], [V_CRUISING] * IDX_N
  return [stop_dist * i / (IDX_N - 1) for i in range(IDX_N)], [V_CRUISING * (1 - i / (IDX_N - 1)) + v_end for i in range(IDX_N)]


def run(helper, condition, frames, v_ego=V_CRUISING):
  return [helper.step(condition, v_ego) for _ in range(frames)]


class TestModelPlansStop(RedLightTestCase):
  def test_stop_ahead(self):
    x, v = path(stop_dist=60.0)
    assert model_stop_distance(x, v, V_CRUISING, False, 0.0) is not None

  def test_cruising_model(self):
    x, v = path()
    assert model_stop_distance(x, v, V_CRUISING, False, 0.0) is None

  def test_stop_too_far(self):
    x, v = path(stop_dist=150.0)
    assert model_stop_distance(x, v, V_CRUISING, False, 0.0) is None

  def test_model_not_stopping_fully(self):
    x, v = path(stop_dist=60.0, v_end=6.0)
    assert model_stop_distance(x, v, V_CRUISING, False, 0.0) is None

  def test_lead_explains_stop(self):
    x, v = path(stop_dist=60.0)
    assert model_stop_distance(x, v, V_CRUISING, True, 55.0) is None
    assert model_stop_distance(x, v, V_CRUISING, True, 120.0) is not None

  def test_empty_model(self):
    assert model_stop_distance([], [], V_CRUISING, False, 0.0) is None


STOP_FAR = 70.0   # m, the model's stop point
V_CITY = 12.0     # m/s (27 mph): v^2 / 2d = 1.03 m/s^2 needed at 70 m, below late_decel_mps2


class TestRedAheadNotSlowing(RedLightTestCase):
  def test_baseline(self):
    assert red_ahead_not_slowing(V_CITY, 0.0, False, STOP_FAR)

  def test_each_gate(self):
    assert not red_ahead_not_slowing(CFG.min_speed_mph * CV.MPH_TO_MS - 0.1, 0.0, False, STOP_FAR)  # too slow
    assert not red_ahead_not_slowing(V_CITY, -0.6, False, STOP_FAR)          # already decelerating
    assert not red_ahead_not_slowing(V_CITY, 0.0, True, STOP_FAR)            # braking
    assert not red_ahead_not_slowing(V_CITY, 0.0, False, None)               # no stop planned

  def test_fires_at_12_mph(self):
    # 10 mph threshold: a red light approached at 12 mph without slowing is cued (was silent under 15 mph)
    assert red_ahead_not_slowing(12 * CV.MPH_TO_MS, 0.0, False, STOP_FAR)

  def test_silent_while_easing_in(self):
    # driver 2026-11-25 (a3 9:32.8, a4 5:19.4): cued while already stopping by brake taps or a coast after lifting the gas
    assert not red_ahead_not_slowing(V_CITY, -0.3, False, STOP_FAR, since_brake=CFG.brake_recent_s - 0.5)
    assert not red_ahead_not_slowing(V_CITY, -0.15, False, STOP_FAR, since_gas=4.0)

  def test_coasting_cues_only_a_hard_stop(self):
    # driver 2026-12-16 (13b 4:55: coasting at 15 mph, cued 28 m out, a 1.1 m/s^2 stop, braked 1.6 s later): gas off and slowing, however
    # long ago the gas came off, cues only once a stop braking now needs more than hard_decel_mps2: 144 / 56 = 2.57 at 28 m, 2.40 at 30 m
    assert not red_ahead_not_slowing(V_CITY, -0.15, False, STOP_FAR, since_gas=7.0)
    assert not red_ahead_not_slowing(15 * CV.MPH_TO_MS, -0.05, False, 28.0)
    assert red_ahead_not_slowing(V_CITY, -0.15, False, 28.0, since_gas=7.0)
    assert not red_ahead_not_slowing(V_CITY, -0.15, False, 30.0, since_gas=7.0)

  def test_the_gas_just_lifted_is_not_a_coast(self):
    # the first COAST_AFTER_GAS_S off the gas is the foot moving to the brake: the cue as before (not easing in)
    assert red_ahead_not_slowing(V_CITY, -0.15, False, STOP_FAR, since_gas=COAST_AFTER_GAS_S - 0.2)
    assert not red_ahead_not_slowing(V_CITY, -0.15, False, STOP_FAR, since_gas=COAST_AFTER_GAS_S + 0.2)

  def test_gas_lift_with_car_not_slowing_still_cues(self):
    # gas just lifted but the car not decelerating (a6 1:21.4 pattern: on the gas toward the light): still cued
    assert red_ahead_not_slowing(V_CITY, 0.1, False, STOP_FAR, since_gas=0.5)

  def test_silent_while_openpilot_controls_speed(self):
    assert not red_ahead_not_slowing(V_CITY, -0.3, False, STOP_FAR, long_active=True)

  def test_late_stop_threshold_while_openpilot_drives(self):
    # slowing (no reaction margin): 12 m/s needs 144 / 70 = 2.06 m/s^2 at 35 m (cue), 1.95 at 37 m (silent)
    assert red_ahead_not_slowing(V_CITY, -0.1, False, 35.0, long_active=True)
    assert not red_ahead_not_slowing(V_CITY, -0.1, False, 37.0, long_active=True)

  def test_late_stop_counts_the_reaction_when_not_slowing(self):
    # not slowing: 1.3 s at 12 m/s (15.6 m) is gone before braking starts, so the cue comes at 51 m, not 35 m
    assert red_ahead_not_slowing(V_CITY, 0.0, False, 51.0, long_active=True)
    assert not red_ahead_not_slowing(V_CITY, 0.0, False, 53.0, long_active=True)

  def test_stop_at_zero_distance_cues(self):
    assert red_ahead_not_slowing(V_CITY, -0.1, False, 0.0, since_brake=1.0, long_active=True)

  def test_gas_still_held_cues(self):
    # R1 1: since_gas is 0 while the gas is pressed; a slight decel as the throttle builds is not a coast
    assert red_ahead_not_slowing(V_CITY, -0.1, False, STOP_FAR, since_gas=0.0)

  def test_gas_after_a_brake_tap_cues(self):
    # R1 1: a brake tap then back on the gas toward the light: the brake no longer counts
    assert red_ahead_not_slowing(V_CITY, 0.5, False, STOP_FAR, since_brake=1.0, since_gas=0.0)
    assert red_ahead_not_slowing(V_CITY, 0.5, False, STOP_FAR, since_brake=1.0, since_gas=0.2)


V_MAP = 17.0  # m/s (38 mph)


class TestMapRedLate(RedLightTestCase):
  def test_late_at_the_mapped_line(self):
    # slowing (no reaction margin): 17^2 / (2 * (d - 3 m short of the line)) is 2.03 m/s^2 at 74 m (cue), 1.98 at 76 m (silent)
    assert map_red_late(V_MAP, -0.3, False, 74.0)
    assert not map_red_late(V_MAP, -0.3, False, 76.0)

  def test_not_slowing_counts_the_reaction(self):
    # 1.3 s at 17 m/s (22 m) gone before braking: 79 m needs 2.68 m/s^2 when not slowing, 1.90 when already slowing
    assert map_red_late(V_MAP, 0.0, False, 79.0)
    assert not map_red_late(V_MAP, -0.3, False, 79.0)

  def test_coasting_cues_only_a_hard_stop(self):
    # the driver coasting: braking now, 17^2 / (2 * (d - 3)) is 2.54 m/s^2 at 60 m (cue), 2.45 at 62 m (silent); 74 m cues only off the coast
    assert map_red_late(V_MAP, -0.3, False, 60.0, coasting=True)
    assert not map_red_late(V_MAP, -0.3, False, 62.0, coasting=True)
    assert not map_red_late(V_MAP, -0.3, False, 74.0, coasting=True)

  def test_only_the_late_half(self):
    # 12 m/s, 60 m: 144 / (2 * 41.4) = 1.74 after the reaction, not late; the map source never cues a driver merely not slowing yet
    assert not map_red_late(12.0, 0.3, False, 60.0)

  def test_silent_without_a_red_braking_slowing_slow_or_far(self):
    assert not map_red_late(V_MAP, 0.0, False, None)
    assert not map_red_late(V_MAP, 0.0, True, 40.0)
    assert not map_red_late(V_MAP, -1.0, False, 40.0)
    assert not map_red_late(CFG.min_speed_mph * CV.MPH_TO_MS - 0.1, 0.0, False, 5.0)
    assert not map_red_late(30.0, 0.0, False, CFG.stop_dist_max_m + 5.0)



class TestRedLightDebounce(RedLightTestCase):
  def test_fires_after_hold_time_only(self, helper):
    assert not any(run(helper, True, FRAMES_HOLD - 1))
    assert helper.step(True, V_CRUISING)

  def test_flicker_resets_hold_timer(self, helper):
    for _ in range(5):
      assert not any(run(helper, True, FRAMES_HOLD - 1))
      assert not helper.step(False, V_CRUISING)

  def test_one_alert_per_stop_event(self, helper):
    assert sum(run(helper, True, FRAMES_HOLD * 20)) == 1
    assert helper.cue.fired

  def test_brief_clear_does_not_rearm(self, helper):
    run(helper, True, FRAMES_HOLD)
    run(helper, False, FRAMES_REARM - 1)
    assert helper.cue.fired
    assert not any(run(helper, True, FRAMES_HOLD * 2))

  def test_clear_resets_rearm_timer(self, helper):
    run(helper, True, FRAMES_HOLD)
    run(helper, False, FRAMES_REARM - 1)
    run(helper, True, 1)
    run(helper, False, FRAMES_REARM - 1)
    assert helper.cue.fired

  def test_rearms_after_condition_clears_for_5s(self, helper):
    run(helper, True, FRAMES_HOLD)
    run(helper, False, FRAMES_REARM)
    assert not helper.cue.fired
    assert sum(run(helper, True, FRAMES_HOLD)) == 1

  def test_rearms_when_car_stops(self, helper):
    run(helper, True, FRAMES_HOLD)
    helper.step(True, 0.0)
    assert not helper.cue.fired
    assert sum(run(helper, True, FRAMES_HOLD)) == 1

  def test_disabled_never_fires(self, helper):
    helper.enabled = False
    assert not any(run(helper, True, FRAMES_HOLD * 5))
    assert not helper.cue.fired


class TestUpdateReadsRealRadarSchema(RedLightTestCase):
  """RadarState.LeadData has 'present' (no 'status'): a stand-in that only has the real fields makes any other lead access fail."""

  @staticmethod
  def sm(lead, blinker=False, long_active=False, gas=False, brake=False, stop_dist=60.0):
    model = SimpleNamespace(position=SimpleNamespace(x=path(stop_dist)[0]), velocity=SimpleNamespace(x=path(stop_dist)[1]))
    car_state = SimpleNamespace(vEgo=V_CITY, aEgo=0.0, brakePressed=brake, gasPressed=gas, leftBlinker=blinker, rightBlinker=False)
    return {'carState': car_state, 'modelV2': model, 'radarState': SimpleNamespace(leadOne=lead),
            'carControl': SimpleNamespace(longActive=long_active)}

  def test_read_condition_with_no_lead(self, helper):
    assert helper.read_condition(self.sm(SimpleNamespace(present=False, dRel=0.0)))

  def test_coasting_reads_the_gas(self, helper):
    # 12 m/s toward the model's stop 60 m ahead, slowing a little: silent coasting, cued with the gas held (not easing in)
    none = SimpleNamespace(present=False, dRel=0.0)
    coast, gas = self.sm(none), self.sm(none, gas=True)
    coast['carState'].aEgo = gas['carState'].aEgo = -0.1
    assert not helper.read_condition(coast) and helper.coasting
    assert helper.read_condition(gas) and not helper.coasting

  def test_blinker_does_not_silence_it(self, helper):
    # a red light in a turn lane, blinker on, not slowing: still cued (driver's request 2026-11-25)
    assert helper.read_condition(self.sm(SimpleNamespace(present=False, dRel=0.0), blinker=True))

  def test_read_condition_with_lead_at_the_stop(self, helper):
    assert not helper.read_condition(self.sm(SimpleNamespace(present=True, dRel=55.0)))

  def test_openpilot_controlling_speed_silences_it(self, helper):
    assert not helper.read_condition(self.sm(SimpleNamespace(present=False, dRel=0.0), long_active=True))

  def test_a_brake_tap_silences_it_for_a_while(self, helper):
    none = SimpleNamespace(present=False, dRel=0.0)
    helper.read_condition(self.sm(none, brake=True))
    assert not helper.read_condition(self.sm(none))  # released, but tapped 0.05 s ago
    for _ in range(round(CFG.brake_recent_s / DT_MDL)):
      helper.read_condition(self.sm(none))
    assert helper.read_condition(self.sm(none))

  def test_update_fires_with_events(self, helper):
    events = SimpleNamespace(names=[], add=lambda name: events.names.append(name))
    sm = self.sm(SimpleNamespace(present=False, dRel=0.0))
    for _ in range(FRAMES_HOLD):
      helper.update(sm, events)
    assert helper.red_light_alert
    assert len(events.names) == 1

  def test_silent_when_the_stop_is_a_mapped_stop_sign(self, helper):
    # the model's stop (60 m) at a mapped stop sign's line: the stop sign cue's stop, no "red light ahead"
    events = SimpleNamespace(names=[], add=lambda name: events.names.append(name))
    sm = self.sm(SimpleNamespace(present=False, dRel=0.0))
    for _ in range(FRAMES_HOLD * 3):
      helper.update(sm, events, stop_sign_m=66.0)
    assert not helper.red_light_alert
    assert events.names == []

  def test_a_stop_short_of_a_far_mapped_stop_sign_still_cues(self, helper):
    # the model stops at 60 m, the mapped stop sign is 120 m on: something else (an unmapped light) stops the car first
    events = SimpleNamespace(names=[], add=lambda name: events.names.append(name))
    sm = self.sm(SimpleNamespace(present=False, dRel=0.0))
    for _ in range(FRAMES_HOLD):
      helper.update(sm, events, stop_sign_m=120.0)
    assert helper.red_light_alert
    assert len(events.names) == 1

  def test_same_light_cues_once_while_coasting(self, helper):
    # R1 2: cue, then gas released and coasting past the re-arm time with the same stop still ahead: one cue, not two
    events = SimpleNamespace(names=[], add=lambda name: events.names.append(name))
    none = SimpleNamespace(present=False, dRel=0.0)
    for _ in range(FRAMES_HOLD):
      helper.update(self.sm(none), events)
    helper.update(self.sm(none, gas=True), events)
    coast = self.sm(none)
    coast['carState'].aEgo = -0.15
    for _ in range(FRAMES_REARM + 20):
      helper.update(coast, events)
    assert len(events.names) == 1

  def test_a_mapped_red_cues_without_a_model_stop(self, helper):
    # no model stop (glare): the mapped light 30 m ahead reads red, 12 m/s not slowing needs 6.3 m/s^2 after the reaction; one cue
    events = SimpleNamespace(names=[], add=lambda name: events.names.append(name))
    sm = self.sm(SimpleNamespace(present=False, dRel=0.0), stop_dist=None)
    for _ in range(FRAMES_HOLD * 3):
      helper.update(sm, events)
    assert events.names == []
    for _ in range(FRAMES_HOLD * 3):
      helper.update(sm, events, red_light_m=30.0)
    assert len(events.names) == 1 and not helper.stop_ahead

  def test_the_mapped_red_keeps_one_cue_for_the_light(self, helper):
    # the model's stop fades for longer than the re-arm time while the light still reads red: its stop coming back is not a second cue
    events = SimpleNamespace(names=[], add=lambda name: events.names.append(name))
    none = SimpleNamespace(present=False, dRel=0.0)
    for _ in range(FRAMES_HOLD):
      helper.update(self.sm(none), events, red_light_m=90.0)
    for _ in range(FRAMES_REARM + 1):
      helper.update(self.sm(none, stop_dist=None), events, red_light_m=90.0)
    for _ in range(FRAMES_HOLD):
      helper.update(self.sm(none), events, red_light_m=90.0)
    assert len(events.names) == 1

  def test_a_model_stop_decides_over_the_map(self, helper):
    # openpilot drives toward the model's stop (60 m, not late: its planner brakes); a mapped red 30 m ahead that is late on paper does not cue
    events = SimpleNamespace(names=[], add=lambda name: events.names.append(name))
    sm = self.sm(SimpleNamespace(present=False, dRel=0.0), long_active=True)
    for _ in range(FRAMES_HOLD * 3):
      helper.update(sm, events, red_light_m=30.0)
    assert helper.stop_ahead and events.names == []

  def test_stock_scc_does_not_silence_it(self):
    # R1 3: longActive is also true while stock SCC drives (ICBM, no openpilot longitudinal); SCC does not stop for lights
    stock = RedLightAlertHelper(openpilot_longitudinal=False)
    assert stock.read_condition(self.sm(SimpleNamespace(present=False, dRel=0.0), long_active=True))
