"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
import dataclasses
from types import SimpleNamespace

from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.test import OpenpilotTestCase
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot.selfdrive.controls.lib.map_signals import stop_decel
from openpilot.sunnypilot.selfdrive.controls.lib.stop_cue import (MANUAL_CAMERA_SIGN_NEED, MANUAL_MIN_SPEED_MPS, MAP_SIGN_MIN_M,
                                                                  OWN_STOP_LIGHT_SLACK_M, OWN_STOP_MARGIN, StopCueHelper, brake_now_needed,
                                                                  map_sign_need, map_sign_too_fast, stop_sign_not_slowing)
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE

CFG = DEFAULT_PROFILE.stop_cue
BRAKE_NOW_MIN_SPEED_MS = CFG.brake_now_min_speed_mph * CV.MPH_TO_MS

V = 12.0


def make_helper(**stop_cue):
  """stop_cue: profile keys to replace."""
  profile = dataclasses.replace(DEFAULT_PROFILE, stop_cue=dataclasses.replace(DEFAULT_PROFILE.stop_cue, **stop_cue))
  return StopCueHelper(True, profile)


def frames(t):
  return round(t / DT_MDL)


class TestStopSignNotSlowing(OpenpilotTestCase):
  def test_baseline(self):
    self.assertTrue(stop_sign_not_slowing(True, True, V, 0.0, False))

  def test_each_gate(self):
    self.assertFalse(stop_sign_not_slowing(False, True, V, 0.0, False))  # openpilot longitudinal not active
    self.assertFalse(stop_sign_not_slowing(True, False, V, 0.0, False))  # no sign
    self.assertFalse(stop_sign_not_slowing(True, True, CFG.stop_sign_min_speed_mps - 0.1, 0.0, False))  # too slow
    self.assertFalse(stop_sign_not_slowing(True, True, V, -0.6, False))  # already slowing
    self.assertFalse(stop_sign_not_slowing(True, True, V, 0.0, True))  # braking

  def test_openpilot_off_needs_a_mapped_sign_that_needs_hard_braking(self):
    """f9 27:15 / 32:51, 107 28:28: manual, camera and map agree and the stop already needs > 1.2 m/s^2: cue. The camera alone (ramp-side
    and parking-lot signs) or a mapped sign that is easy to stop for: no cue."""
    rl = DEFAULT_PROFILE.red_light
    hard = next(d for d in range(80, 9, -1) if map_sign_need(V, d, rl) > MANUAL_CAMERA_SIGN_NEED)
    easy = next(d for d in range(int(MAP_SIGN_MIN_M), 81) if map_sign_need(V, d, rl) <= MANUAL_CAMERA_SIGN_NEED)
    self.assertTrue(stop_sign_not_slowing(False, True, V, 0.0, False, sign_m=float(hard)))
    self.assertFalse(stop_sign_not_slowing(False, True, V, 0.0, False, sign_m=float(easy)))
    self.assertFalse(stop_sign_not_slowing(False, True, V, 0.0, False))  # camera only
    self.assertFalse(stop_sign_not_slowing(False, True, V, 0.0, False, sign_m=MAP_SIGN_MIN_M - 1.0))  # at the line
    self.assertFalse(stop_sign_not_slowing(False, True, V, 0.0, False, sign_m=rl.stop_dist_max_m + 1.0))  # too far for the map
    self.assertFalse(stop_sign_not_slowing(False, False, V, 0.0, False, sign_m=float(hard)))  # map only: the map cue's job
    self.assertFalse(stop_sign_not_slowing(False, True, V, 0.0, True, sign_m=float(hard)))  # braking

  def test_coasting_cues_only_a_hard_stop(self):
    """Driver 2026-12-16 (13a 4:26-12:07: ten cues at 30-53 m while slowing, each braked for 0.3-2.8 s later): the driver coasting, the
    camera's mapped sign cues only once braking now needs more than hard_decel_mps2: 144 / (2 * (d - 3)) = 2.57 at 31 m, 2.40 at 33 m."""
    self.assertFalse(stop_sign_not_slowing(False, True, 17 * CV.MPH_TO_MS, -0.4, False, sign_m=34.0, coasting=True))  # 13a 11:09
    self.assertTrue(stop_sign_not_slowing(False, True, V, -0.3, False, sign_m=31.0, coasting=True))
    self.assertFalse(stop_sign_not_slowing(False, True, V, -0.3, False, sign_m=33.0, coasting=True))
    self.assertTrue(stop_sign_not_slowing(False, True, V, -0.3, False, sign_m=33.0))  # the gas held: as before

  def test_openpilot_driving_ignores_the_map(self):
    self.assertTrue(stop_sign_not_slowing(True, True, V, 0.0, False, sign_m=None))

  def test_driving_slowly_with_openpilot_off(self):
    """Driver 2027-01-01 (14a 3:11, 168 23:47, 12e 27:34): 10-13.4 mph on the gas 15-16 m out the need after the reaction passes 1.2 m/s^2
    (braking now needs ~1), no cue; 112 0:33 at 14.4 mph 24 m still cues. openpilot driving: the camera cue as before."""
    self.assertGreater(map_sign_need(13.4 * CV.MPH_TO_MS, 16.0), MANUAL_CAMERA_SIGN_NEED)
    self.assertFalse(stop_sign_not_slowing(False, True, 13.4 * CV.MPH_TO_MS, 0.6, False, sign_m=16.0))
    self.assertTrue(stop_sign_not_slowing(False, True, 14.4 * CV.MPH_TO_MS, 0.6, False, sign_m=24.0))
    self.assertTrue(stop_sign_not_slowing(True, True, MANUAL_MIN_SPEED_MPS - 0.5, 0.6, False, sign_m=16.0))


class TestBrakeNowNeeded(OpenpilotTestCase):
  def args(self, **kw):
    a = {'long_active': True, 'v_ego': BRAKE_NOW_MIN_SPEED_MS + 1.0, 'model_accel': CFG.brake_now_accel_mps2 - 0.5, 'a_ego': 0.0,
         'accel_cmd': 0.0, 'brake_pressed': False, 'gas_pressed': False, 'model_should_stop': True, 'stop_dist': None, 'light_m': None,
         'light_green': False}
    a.update(kw)
    return a

  def test_baseline(self):
    self.assertTrue(brake_now_needed(**self.args()))

  def test_stop_planned_is_enough(self):
    self.assertTrue(brake_now_needed(**self.args(model_should_stop=False, stop_dist=30.0)))

  def test_hard_braking_without_stop_source_is_lead_following(self):
    self.assertFalse(brake_now_needed(**self.args(model_should_stop=False, stop_dist=None)))

  def test_each_gate(self):
    self.assertFalse(brake_now_needed(**self.args(long_active=False)))
    self.assertFalse(brake_now_needed(**self.args(v_ego=BRAKE_NOW_MIN_SPEED_MS - 0.1)))
    self.assertFalse(brake_now_needed(**self.args(model_accel=CFG.brake_now_accel_mps2 + 0.1)))
    self.assertFalse(brake_now_needed(**self.args(brake_pressed=True)))

  def test_not_while_openpilot_brakes_enough_for_its_stop(self):
    # 17a 9:30.7: 25.9 mph, the model's stop 31.7 m out needs 2.33 m/s^2; the car at -3.25, openpilot commanding -2.76; it stopped alone
    own = self.args(v_ego=11.57, model_accel=-2.73, a_ego=-3.25, accel_cmd=-2.76, model_should_stop=False, stop_dist=31.7)
    self.assertFalse(brake_now_needed(**own))
    need = stop_decel(11.57, 31.7)
    self.assertTrue(brake_now_needed(**{**own, 'a_ego': -OWN_STOP_MARGIN * need + 0.05}))  # the car decelerates short of it
    self.assertTrue(brake_now_needed(**{**own, 'accel_cmd': -OWN_STOP_MARGIN * need + 0.05}))  # openpilot commands short of it
    self.assertTrue(brake_now_needed(**{**own, 'gas_pressed': True}))
    self.assertTrue(brake_now_needed(**{**own, 'model_should_stop': True, 'stop_dist': None}))  # no stop distance to judge by
    self.assertFalse(brake_now_needed(**{**own, 'light_m': 24.2}))  # that braking stops it at its mapped light (the crosswalk)

  def test_fires_when_openpilot_stops_past_the_mapped_light(self):
    # f5 3:51.3: braking 1.1-1.2 x the model stop's need, but that stop (24.0 m) ends ~9 m past the mapped red 14.5 m out
    f5 = self.args(v_ego=11.89, model_accel=-2.95, a_ego=-3.04, accel_cmd=-2.95, model_should_stop=False, stop_dist=30.3)
    self.assertFalse(brake_now_needed(**f5))
    self.assertTrue(brake_now_needed(**{**f5, 'light_m': 14.5}))
    self.assertFalse(brake_now_needed(**{**f5, 'light_m': 24.0 - OWN_STOP_LIGHT_SLACK_M + 0.1}))

  def test_a_green_mapped_light_is_no_stop_to_reach(self):
    # the same braking, the model's stop past a mapped light traffic_lightd reads green: openpilot stops for something beyond it
    f5 = self.args(v_ego=11.89, model_accel=-2.95, a_ego=-3.04, accel_cmd=-2.95, model_should_stop=False, stop_dist=30.3, light_m=14.5)
    self.assertFalse(brake_now_needed(**{**f5, 'light_green': True}))
    self.assertTrue(brake_now_needed(**{**f5, 'light_green': True, 'a_ego': -2.0}))  # still short of the need: fires

  def test_openpilot_short_of_the_need_still_fires(self):
    # ae 4:27.9: 26.9 mph, the model's stop 28.9 m out needs 2.78; the car at -2.48, commanded -2.66 (it crawled past the line)
    self.assertTrue(brake_now_needed(**self.args(v_ego=12.01, model_accel=-2.71, a_ego=-2.48, accel_cmd=-2.66, model_should_stop=False,
                                                 stop_dist=28.9)))



class TestUpdateReadsRealSchema(OpenpilotTestCase):
  @staticmethod
  def sm(sign=True, accel=0.0, long_enabled=True, desired=0.0, should_stop=False, v_ego=V, gas=False):
    return {'carState': SimpleNamespace(vEgo=v_ego, aEgo=accel, brakePressed=False, gasPressed=gas),
            'carControl': SimpleNamespace(enabled=long_enabled, actuators=SimpleNamespace(accel=accel)),
            'carStateSP': SimpleNamespace(cameraStopSign=sign),
            'modelV2': SimpleNamespace(action=SimpleNamespace(desiredAcceleration=desired, shouldStop=should_stop))}

  @staticmethod
  def events():
    ev = SimpleNamespace(names=[])
    ev.add = lambda name: ev.names.append(name)
    return ev

  def test_stop_sign_cue_fires_once(self):
    helper = make_helper()
    ev = self.events()
    sm = self.sm()
    for _ in range(frames(CFG.stop_sign_hold_s) * 10):
      helper.update(sm, ev, None, True)
    self.assertEqual(len(ev.names), 1)

  def test_no_cue_when_openpilot_longitudinal_off(self):
    helper = make_helper()
    ev = self.events()
    sm = self.sm(long_enabled=False)
    for _ in range(frames(2.0)):
      helper.update(sm, ev, None, True)
    self.assertEqual(ev.names, [])

  def test_brake_now_fires_for_model_stop(self):
    helper = make_helper()
    ev = self.events()
    sm = self.sm(sign=False, desired=-3.4, should_stop=True, v_ego=18.0)
    for _ in range(frames(CFG.brake_now_hold_s)):
      helper.update(sm, ev, None, True)
    self.assertTrue(helper.brake_now_alert)
    self.assertEqual(len(ev.names), 1)

  def test_brake_now_not_for_lead_braking(self):
    helper = make_helper()
    ev = self.events()
    sm = self.sm(sign=False, desired=-3.4, should_stop=False, v_ego=18.0)
    for _ in range(frames(2.0)):
      helper.update(sm, ev, None, True)
    self.assertEqual(ev.names, [])

  def test_brake_now_fires_for_the_red_light_helpers_stop(self):
    helper = make_helper()
    ev = self.events()
    sm = self.sm(sign=False, desired=-3.4, should_stop=False, v_ego=18.0)
    for _ in range(frames(CFG.brake_now_hold_s)):
      helper.update(sm, ev, 40.0, True)
    self.assertTrue(helper.brake_now_alert)

  def test_brake_now_quiet_while_openpilot_brakes_for_its_stop(self):
    helper = make_helper()
    ev = self.events()
    sm = self.sm(sign=False, accel=-3.0, desired=-3.0, should_stop=False, v_ego=12.0)  # 30 m stop needs 2.67 m/s^2, 1.1 x is 2.93
    for _ in range(frames(2.0)):
      helper.update(sm, ev, 30.0, True)
    self.assertEqual(ev.names, [])

  def test_red_light_alert_param_off_silences_both(self):
    helper = make_helper()
    ev = self.events()
    for _ in range(frames(2.0)):
      helper.update(self.sm(), ev, None, False)
      helper.update(self.sm(sign=False, desired=-3.4, should_stop=True, v_ego=18.0), ev, None, False)
    self.assertEqual(ev.names, [])

  def test_profile_timers_reach_the_cues(self):
    helper = make_helper(stop_sign_hold_s=1.0, stop_sign_rearm_clear_s=2.0)
    ev = self.events()
    fired = [helper.update(self.sm(), ev, None, True) or helper.stop_sign_alert for _ in range(frames(1.0))]
    self.assertEqual(fired.index(True), frames(1.0) - 1)
    for _ in range(frames(2.0)):  # the sign flag off for the profile's 2 s re-arms the cue
      helper.update(self.sm(sign=False), ev, None, True)
    self.assertTrue(any(helper.update(self.sm(), ev, None, True) or helper.stop_sign_alert for _ in range(frames(1.0))))

    helper = make_helper(brake_now_hold_s=0.8)
    sm = self.sm(sign=False, desired=-3.4, should_stop=True, v_ego=18.0)
    fired = [helper.update(sm, ev, None, True) or helper.brake_now_alert for _ in range(frames(0.8))]
    self.assertEqual(fired.index(True), frames(0.8) - 1)


class TestMapStopSign(OpenpilotTestCase):
  def test_too_fast(self):
    # 15 mph (6.7 m/s): 20 m out a stop after the 1.3 s reaction needs 2.7 m/s^2 (da 0:29 rolled through at 7 mph here, no brake)
    assert map_sign_too_fast(20.0, 6.7, 0.0, False)
    assert not map_sign_too_fast(40.0, 6.7, 0.0, False)  # 0.8 m/s^2: time to slow
    assert not map_sign_too_fast(20.0, 6.7, 0.0, True)  # the driver brakes
    assert not map_sign_too_fast(20.0, 6.7, -2.0, False)  # already slowing at 0.6 x the need
    assert map_sign_too_fast(20.0, 6.7, -1.0, False)  # lifting off is not enough
    assert not map_sign_too_fast(20.0, 6.7, -1.0, False, coasting=True)  # the driver coasting: braking now needs 1.3 m/s^2
    assert map_sign_too_fast(11.0, 6.7, -1.0, False, coasting=True)  # 11 m out: 2.8 m/s^2 braking now
    assert not map_sign_too_fast(20.0, 4.0, 0.0, False)  # under 10 mph: a rolling stop
    assert not map_sign_too_fast(14.0, MANUAL_MIN_SPEED_MPS, 0.0, False)  # openpilot off at 14 mph: no cue (6.7 m/s^2 after the reaction)
    assert map_sign_too_fast(14.0, MANUAL_MIN_SPEED_MPS, 0.0, False, long_active=True)  # openpilot driving: the cue
    assert not map_sign_too_fast(8.0, 6.7, 0.0, False)  # at the line, the lookup about to drop it
    assert not map_sign_too_fast(None, 6.7, 0.0, False)

  def drive(self, helper, ev, v, d_from, d_to, long_enabled=False, sign=False):
    d, out = d_from, []
    while d > d_to:
      helper.update(TestUpdateReadsRealSchema.sm(sign=sign, long_enabled=long_enabled, v_ego=v), ev, None, True, sign_m=d)
      out.append(helper.stop_sign_alert)
      d -= v * DT_MDL
    return out

  def test_fires_once_with_openpilot_off(self):
    helper, ev = make_helper(), TestUpdateReadsRealSchema.events()
    self.drive(helper, ev, 6.7, 60.0, 11.0)
    assert ev.names == [custom.OnroadEventSP.EventName.stopSignAlert]

  def test_one_cue_per_sign_across_sources(self):
    helper, ev = make_helper(), TestUpdateReadsRealSchema.events()
    self.drive(helper, ev, 6.7, 60.0, 40.0, long_enabled=True, sign=True)  # the camera cue first, far out
    self.drive(helper, ev, 6.7, 40.0, 11.0, long_enabled=True, sign=True)
    assert ev.names == [custom.OnroadEventSP.EventName.stopSignAlert]

  def test_coasting_waits_for_a_hard_stop(self):
    # the helper reads the coast from carState: gas off and slowing at 9 m/s (20 mph), braking now needs 2.5 m/s^2 at 19.2 m, so the cue
    # comes after that plus the hold time (on the gas the same approach cues ~40 m out)
    helper, ev = make_helper(), TestUpdateReadsRealSchema.events()
    d, at = 60.0, None
    while d > 10.5:
      helper.update(TestUpdateReadsRealSchema.sm(sign=False, long_enabled=False, v_ego=9.0, accel=-0.2), ev, None, True, sign_m=d)
      if helper.stop_sign_alert and at is None:
        at = d
      d -= 9.0 * DT_MDL
    assert ev.names == [custom.OnroadEventSP.EventName.stopSignAlert] and at is not None and 10.0 < at < 19.2

  def test_lifting_the_gas_is_not_a_coast_yet(self):
    # fe 21:30.7: on the gas to 36 mph (16 m/s) until 80 m from the sign, then off it (a -0.1): the first COAST_AFTER_GAS_S is the foot
    # moving to the brake, so the on-gas line (2.2 m/s^2 after the reaction at 80 m) still cues
    helper, ev = make_helper(), TestUpdateReadsRealSchema.events()
    d = 82.0
    helper.update(TestUpdateReadsRealSchema.sm(sign=False, long_enabled=False, v_ego=16.0, accel=0.5, gas=True), ev, None, True, sign_m=d)
    for _ in range(frames(0.9)):
      d -= 16.0 * DT_MDL
      helper.update(TestUpdateReadsRealSchema.sm(sign=False, long_enabled=False, v_ego=16.0, accel=-0.1), ev, None, True, sign_m=d)
    assert ev.names == [custom.OnroadEventSP.EventName.stopSignAlert]

  def test_quiet_without_the_red_light_param(self):
    helper, ev = make_helper(), TestUpdateReadsRealSchema.events()
    d = 30.0
    for _ in range(40):
      helper.update(TestUpdateReadsRealSchema.sm(sign=False, long_enabled=False), ev, None, False, sign_m=d)
      d -= 0.3
    assert ev.names == []

  def test_back_to_back_signs_each_get_a_cue(self):
    # rolling through the first sign at 3 m/s: the lookup jumps from it (6 m) to the next one 100 m on in the same frame (R1 2026-12-04)
    helper, ev = make_helper(), TestUpdateReadsRealSchema.events()
    self.drive(helper, ev, 6.7, 60.0, 11.0)
    for d in (9.0, 7.0, 6.0):
      helper.update(TestUpdateReadsRealSchema.sm(sign=False, long_enabled=False, v_ego=3.0), ev, None, True, sign_m=d)
    self.drive(helper, ev, 6.7, 95.0, 11.0)
    assert ev.names == [custom.OnroadEventSP.EventName.stopSignAlert] * 2

  def test_map_first_then_camera_is_one_cue(self):
    helper, ev = make_helper(), TestUpdateReadsRealSchema.events()
    self.drive(helper, ev, 6.7, 25.0, 15.0, long_enabled=True)  # the map cue (the camera flag not yet on)
    self.drive(helper, ev, 6.7, 15.0, 11.0, long_enabled=True, sign=True)
    assert ev.names == [custom.OnroadEventSP.EventName.stopSignAlert]

  def test_nothing_past_the_red_light_range(self):
    # 45 mph coasting 125 m out needs 2.1 m/s^2 after the reaction, but that is before the usual braking point
    assert not map_sign_too_fast(125.0, 20.1, -0.8, False)
    assert map_sign_too_fast(DEFAULT_PROFILE.red_light.stop_dist_max_m, 20.1, -0.8, False)

  def test_a_one_frame_jump_is_the_same_sign(self):
    # the near sign misses a lookup gate for one frame and the next block's sign shows up: no second cue for the near one
    helper, ev = make_helper(), TestUpdateReadsRealSchema.events()
    self.drive(helper, ev, 6.7, 30.0, 17.0)
    helper.update(TestUpdateReadsRealSchema.sm(sign=False, long_enabled=False, v_ego=6.7), ev, None, True, sign_m=120.0)
    self.drive(helper, ev, 6.7, 16.6, 11.0)
    assert ev.names == [custom.OnroadEventSP.EventName.stopSignAlert]
