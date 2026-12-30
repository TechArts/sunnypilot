"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Speed-limit follow driven like card drives it, with the real VCruiseHelper (its button steps, long-press rounding and gas clip) under it.
"""
import dataclasses
from types import SimpleNamespace
from unittest import mock

from opendbc.car import structs
from opendbc.sunnypilot.car.hyundai.values import HyundaiSafetyFlagsSP
from openpilot.cereal import custom
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.common.test import OpenpilotTestCase
from openpilot.selfdrive.car.cruise import CRUISE_LONG_PRESS
from openpilot.sunnypilot.selfdrive.car.main_button_engage import MainButtonVCruiseHelper
from openpilot.sunnypilot.selfdrive.car.speed_limit_follow import SpeedLimitFollow, SpeedLimitFollowAlert
from openpilot.sunnypilot.selfdrive.controls.lib import over_speed_alert
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE, OverSpeed

ButtonType = structs.CarState.ButtonEvent.Type


def osa_helper(margin: int) -> over_speed_alert.OverSpeedAlertHelper:
  """The planner's over-speed chime with SpeedLimitOverSpeedAlert = margin, imperial, freeway margin 20."""
  Params().put("SpeedLimitOverSpeedAlert", margin, block=True)
  return over_speed_alert.OverSpeedAlertHelper(OverSpeed(freeway_margin_mph=20))


class FollowAlerts:
  """The planner's follow alert (SpeedLimitFollowAlert) over n more card frames: did it fire?"""
  def __init__(self, car):
    self.car = car
    self.alert = SpeedLimitFollowAlert()

  def __call__(self, n=1):
    seen = False
    for _ in range(n):
      self.car.step()
      cs_sp = SimpleNamespace()
      self.car.f.publish(cs_sp)
      seen |= self.alert.update(cs_sp, self.car.enabled)
    return seen


class Car:
  """One card frame per step: SpeedLimitFollow.card_step. metric: a km/h display; limit_mph and set_mph() are then km/h. params: the test's
  isolated Params (OpenpilotTestCase), offsets street 5 / freeway 10 and SpeedLimitMode warning unless given."""
  def __init__(self, profile=DEFAULT_PROFILE, metric=False, safety_param=int(HyundaiSafetyFlagsSP.MAIN_BUTTON_ENGAGE), **params):
    CP = structs.CarParams(brand="hyundai", pcmCruise=False)
    CP_SP = structs.CarParamsSP(safetyParam=safety_param)
    self.params = Params()
    for k, v in {"SpeedLimitFollowOffsetStreet": 5, "SpeedLimitFollowOffsetFreeway": 10, "SpeedLimitMode": Mode.warning, **params}.items():
      self.params.put(k, int(v), block=True)  # Mode is an IntEnum: the param stores its int
    self.f = SpeedLimitFollow(CP, CP_SP, Params(), profile)
    self.metric = metric
    self.vch = MainButtonVCruiseHelper(structs.CarParams(pcmCruise=False), custom.CarParamsSP())
    self.limit_mph = 40
    self.available, self.enabled, self.v_mph, self.gas = False, False, 38, False
    self.long_bit = False  # the car's long-MAIN bit (carStateSP.mainCruiseLong)
    self.cs_prev = structs.CarState()
    self.enabled_prev = False

  def step(self, events=(), n=1):
    to_ms = CV.KPH_TO_MS if self.metric else CV.MPH_TO_MS
    for i in range(n):
      cs = structs.CarState(buttonEvents=[structs.CarState.ButtonEvent(type=t, pressed=p) for t, p in (events if i == 0 else ())],
                            vEgo=self.v_mph * to_ms, gasPressed=self.gas)
      cs.cruiseState.available = self.available
      r = SimpleNamespace(speedLimitLast=self.limit_mph * to_ms, speedLimitLastValid=self.limit_mph > 0)
      self.f.card_step(cs, SimpleNamespace(mainCruiseLong=self.long_bit), self.enabled, self.enabled_prev, self.cs_prev, 40, r, self.vch,
                       self.metric)
      self.cs_prev, self.enabled_prev = cs, self.enabled

  def set_mph(self):
    return round(self.vch.v_cruise_kph if self.metric else self.vch.v_cruise_kph * CV.KPH_TO_MPH)

  def saved(self, key):
    """key as stored. The follow writes with block=False, so its Params handle is swapped for a fresh one and destroyed first (the C++
    destructor waits for the queued writes)."""
    writer, self.f.params = self.f.params, Params()
    writer._finalizer()
    return self.params.get(key)

  def main_press(self, long=False, frames=None, engage=True):
    """MAIN from cruise off: the camera's main rises and openpilot engages 5 frames into the press (engage=False: openpilot refuses, e.g. no-entry).
    A short MAIN is a 12-frame pulse; for a long one the car sends its long-MAIN bit for the whole press instead (route 94: 1.47 s)."""
    frames = frames or (60 if long else 12)
    self.long_bit = long
    self.step([(ButtonType.mainCruise, True)])
    self.available = True
    self.step(n=4)
    self.enabled = engage
    self.step(n=max(0, frames - 5))
    self.long_bit = False
    self.step([(ButtonType.mainCruise, False)])

  def tap(self, button, n=1):
    for _ in range(n):
      self.step([(button, True)])
      self.step([(button, False)])

  def hold(self, button, frames):
    self.step([(button, True)])
    self.step(n=frames)
    self.step([(button, False)])


class TestSpeedLimitFollow(OpenpilotTestCase):
  def test_short_main_is_a_plain_cruise(self):
    c = Car()
    c.main_press()
    c.step(n=100)
    assert not c.f.follow and c.set_mph() == 38

  def test_long_main_follows_the_limit_plus_the_street_offset(self):
    c = Car()
    c.main_press(long=True)
    assert c.f.follow and c.set_mph() == 45

  def test_long_main_from_off_engages_at_the_limit_plus_offset_while_held(self):
    # driver, 2026-12-09: a long MAIN with cruise off turns on openpilot speed control at the limit + offset at once (f5 1:40.6: 34 mph on
    # a 40, set 50 0.14 s into the press), not only arms the follow
    c = Car()
    c.v_mph = 34
    c.long_bit = True
    c.step([(ButtonType.mainCruise, True)])
    c.available = True
    c.step(n=4)
    c.enabled = True
    c.step(n=2)
    assert c.f.follow and c.f.offset_in_use == 5 and c.set_mph() == 45  # still held
    c.step(n=50)
    c.long_bit = False
    c.step([(ButtonType.mainCruise, False)])
    c.step(n=10)
    assert c.f.follow and c.set_mph() == 45

  def test_only_the_cars_long_bit_makes_it_long(self):
    # the car decides: a MAIN held 1 s without its long-MAIN bit stays a plain cruise (route 94: the short bit is a 0.11 s pulse, so counting
    # frames of it never reached a long press)
    c = Car()
    c.main_press(frames=100)
    assert not c.f.follow and c.set_mph() == 38

  def test_refused_long_main_then_set_is_a_plain_cruise(self):
    # a long MAIN openpilot refused (brake held), released; a later SET- starts a plain cruise, not follow (review R1 2026-11-25)
    c = Car()
    c.main_press(long=True, engage=False)
    c.step(n=50)
    c.enabled = True
    c.tap(ButtonType.decelCruise)
    c.step(n=10)
    assert not c.f.follow and c.set_mph() == 38

  def test_freeway_offset_and_limit_changes(self):
    c = Car()
    c.main_press(long=True)
    c.limit_mph = 65
    c.step()
    assert c.set_mph() == 75
    c.limit_mph = 55
    c.step()
    assert c.set_mph() == 65

  def test_res_plus_tap_changes_and_keeps_the_offset(self):
    c = Car()
    c.main_press(long=True)
    c.tap(ButtonType.accelCruise, 3)  # stock 1 mph per tap
    assert c.set_mph() == 48 and c.saved("SpeedLimitFollowOffsetStreet") == 8
    c.limit_mph = 35
    c.step()
    assert c.set_mph() == 43

  def test_low_limit_caps_the_offset_in_force_not_the_saved_one(self):
    # b2 46:23: a 25 limit with the street offset saved at +11 set 36; capped it sets 30, the alert reads '+5', the over-speed chime
    # (floor: offset + 5; SpeedLimitOverSpeedAlert 5 here so the floor decides) is above 35. The next 40 gets the saved +11 again.
    c = Car(SpeedLimitFollowOffsetStreet=11)
    c.limit_mph = 25
    c.main_press(long=True)
    cs_sp = SimpleNamespace()
    c.f.publish(cs_sp)
    assert c.set_mph() == 30 and cs_sp.speedLimitFollowOffset == 5. and cs_sp.speedLimitFollowClass == "low"
    h = osa_helper(margin=5)
    assert 25 + h.margin_for(25 * CV.MPH_TO_MS, round(cs_sp.speedLimitFollowOffset)) == 35

    c.limit_mph = 30  # the threshold itself is a low limit
    c.step()
    assert c.set_mph() == 35
    c.limit_mph = 40
    c.step()
    c.f.publish(cs_sp)
    assert c.set_mph() == 51 and cs_sp.speedLimitFollowOffset == 11. and cs_sp.speedLimitFollowClass == "street"
    assert c.saved("SpeedLimitFollowOffsetStreet") == 11

  def test_higher_limit_dropping_to_a_low_one(self):
    c = Car(SpeedLimitFollowOffsetStreet=11)
    c.main_press(long=True)
    assert c.set_mph() == 51
    c.limit_mph = 25
    c.step()
    assert c.set_mph() == 30 and c.saved("SpeedLimitFollowOffsetStreet") == 11
    c.limit_mph = 0  # the limit lost on the 25: the set speed stays, the low-limit offset too
    c.step(n=10)
    c.limit_mph = 25
    c.step()
    assert c.set_mph() == 30

  def test_res_plus_at_the_cap_does_nothing_and_saves_nothing(self):
    # review R1: a tap on a low limit acts on the offset in force; RES+ at the cap is dropped (it used to raise the saved offset unseen)
    c = Car(SpeedLimitFollowOffsetStreet=11)
    c.limit_mph = 25
    c.main_press(long=True)
    c.tap(ButtonType.accelCruise)
    assert c.set_mph() == 30 and c.saved("SpeedLimitFollowOffsetStreet") == 11
    c.hold(ButtonType.accelCruise, 3 * 100)  # held 3 s: VCruiseHelper's long-press steps, each one dropped
    assert c.set_mph() == 30 and c.saved("SpeedLimitFollowOffsetStreet") == 11
    c.limit_mph = 40
    c.step()
    assert c.set_mph() == 51

  def test_tap_on_a_low_limit_changes_the_offset_in_force_until_a_higher_limit(self):
    c = Car(SpeedLimitFollowOffsetStreet=11)
    c.limit_mph = 25
    c.main_press(long=True)
    c.tap(ButtonType.decelCruise)  # the first SET- moves the set speed
    assert c.set_mph() == 29
    c.tap(ButtonType.decelCruise, 2)
    assert c.set_mph() == 27
    c.tap(ButtonType.accelCruise, 4)  # back up to the cap, not over it
    assert c.set_mph() == 30
    c.tap(ButtonType.decelCruise)
    c.limit_mph = 30  # still a low limit: the session's +4 stays
    c.step()
    assert c.set_mph() == 34 and c.saved("SpeedLimitFollowOffsetStreet") == 11
    c.limit_mph = 40  # a higher limit drops it: the saved +11
    c.step()
    assert c.set_mph() == 51
    c.limit_mph = 25  # a new low limit starts from min(saved, cap) again
    c.step()
    assert c.set_mph() == 30
    c.tap(ButtonType.decelCruise, 20)  # down to OFFSET_RANGE's low end
    assert c.set_mph() == 15

  def test_low_limit_profile_keys(self):
    p = dataclasses.replace(DEFAULT_PROFILE, speed_limit=dataclasses.replace(DEFAULT_PROFILE.speed_limit, low_limit_max_mph=35,
                                                                               low_limit_offset_cap_mph=0))
    c = Car(p, SpeedLimitFollowOffsetStreet=11)
    c.limit_mph = 35
    c.main_press(long=True)
    assert c.set_mph() == 35  # cap 0: the limit itself
    c = Car(p, SpeedLimitFollowOffsetStreet=-3)
    c.limit_mph = 35
    c.main_press(long=True)
    assert c.set_mph() == 32  # a negative offset is under any cap

  def test_slowing_early_for_a_low_limit_ahead_never_chimes(self):
    # review R1: the vote takes a 25 ahead early (speedLimitLast 25) while the 40 is still in force; the follow's offset is then the 25's +5.
    # The chime floor keeps the offset over the 40 (+12..+15) until the 25 is in force: openpilot slowing from 40 + saved at 0.5 m/s^2.
    for saved in (12, 13, 15):
      with self.subTest(saved=saved):
        c = Car(SpeedLimitFollowOffsetStreet=saved)
        c.main_press(long=True)
        h = osa_helper(margin=10)
        events = mock.Mock()
        v_ms, in_force = (40 + saved) * CV.MPH_TO_MS, 40 * CV.MPH_TO_MS
        lag = 0
        a_ego = 0.
        for frame in range(int(40 / DT_MDL)):
          if frame == 20:
            c.limit_mph = 25  # the early take
          if c.limit_mph == 25:
            lag += 1
            if lag > 0.5 / DT_MDL:
              a_ego = -0.5 if v_ms > 30 * CV.MPH_TO_MS else 0.
              v_ms = max(30 * CV.MPH_TO_MS, v_ms - 0.5 * DT_MDL)
            if v_ms <= 30 * CV.MPH_TO_MS:
              in_force = 25 * CV.MPH_TO_MS  # openpilot is at the 25's set speed by its start
          c.v_mph = v_ms * CV.MS_TO_MPH
          c.step()
          cs_sp = SimpleNamespace()
          c.f.publish(cs_sp)
          sm = {'carState': SimpleNamespace(vEgo=v_ms, aEgo=a_ego, vCruise=255., gasPressed=False), 'carStateSP': cs_sp,
                'carControl': SimpleNamespace(enabled=False, longActive=False)}
          h.update(sm, in_force, events, c.limit_mph * CV.MPH_TO_MS)
        assert in_force == 25 * CV.MPH_TO_MS and c.set_mph() == 30
        assert not events.add.called

  def test_follow_alert_on_taps_not_on_low_limit_crossings(self):
    # review R1: 'Following the speed limit +N' plays on engage and on the driver's taps, not when only the low-limit cap moves the offset
    c = Car(SpeedLimitFollowOffsetStreet=11)
    alerted = FollowAlerts(c)
    c.main_press(long=True)
    assert alerted()  # engage
    assert not alerted(10)
    c.limit_mph = 25
    assert not alerted(10) and c.set_mph() == 30  # street -> low, +11 -> +5: the cap only
    c.tap(ButtonType.decelCruise)
    assert alerted() and c.set_mph() == 29  # the driver's tap
    c.limit_mph = 40
    assert not alerted(10) and c.set_mph() == 51  # low -> street, +4 -> +11: the cap only
    c.tap(ButtonType.accelCruise)
    assert alerted() and c.set_mph() == 52
    c.limit_mph = 65
    assert alerted()  # street -> freeway

  def test_follow_alert_on_the_first_limit_and_freeway_changes(self):
    # engaged with no limit known, the first limit a 25 (0 -> +5) is no cap crossing; nor 25 -> 65
    c = Car(SpeedLimitFollowOffsetStreet=11)
    alerted = FollowAlerts(c)
    c.limit_mph = 0
    c.main_press(long=True)
    assert alerted() and not alerted(10)  # engage, no limit yet
    c.limit_mph = 25
    assert alerted() and c.set_mph() == 30  # none -> low
    c.limit_mph = 65
    assert alerted() and c.set_mph() == 75  # low -> freeway
    c.limit_mph = 25
    assert alerted()  # freeway -> low
    c.enabled = False  # the follow ends: its class is none again
    assert not alerted(5)
    cs_sp = SimpleNamespace()
    c.f.publish(cs_sp)
    assert cs_sp.speedLimitFollowClass == "none" and alerted.alert.limit_class == "none"

  def test_res_plus_dropped_at_the_cap_replays_the_alert(self):
    c = Car(SpeedLimitFollowOffsetStreet=11)
    alerted = FollowAlerts(c)
    c.limit_mph = 25
    c.main_press(long=True)
    assert alerted() and not alerted(10)
    c.tap(ButtonType.accelCruise)
    assert alerted() and c.set_mph() == 30  # '+5' again: the RES+ was heard
    assert not alerted(10)
    c.tap(ButtonType.decelCruise)
    assert alerted() and c.set_mph() == 29
    c.tap(ButtonType.accelCruise)
    assert alerted() and c.set_mph() == 30  # +4 -> +5: an offset change

  def test_tap_released_on_a_limit_change_counts_for_the_old_limit(self):
    # review R1: a SET- released on the frame a 25 arrives is the 40's (saved 11 -> 10); on the frame a 40 arrives, the 25's session offset
    c = Car(SpeedLimitFollowOffsetStreet=11)
    c.main_press(long=True)
    c.step([(ButtonType.decelCruise, True)])
    c.limit_mph = 25
    c.step([(ButtonType.decelCruise, False)])
    assert c.set_mph() == 30 and c.saved("SpeedLimitFollowOffsetStreet") == 10
    c.step([(ButtonType.decelCruise, True)])
    c.limit_mph = 40
    c.step([(ButtonType.decelCruise, False)])
    assert c.set_mph() == 50 and c.saved("SpeedLimitFollowOffsetStreet") == 10

  def test_low_limit_kph(self):
    # km/h display: a limit at or below 50 uses at most +8
    c = Car(metric=True, SpeedLimitFollowOffsetStreet=15)
    c.limit_mph = 50
    c.v_mph = 45
    c.main_press(long=True)
    assert c.set_mph() == 58
    c.limit_mph = 60
    c.step()
    assert c.set_mph() == 75

  def test_long_press_steps_whole_units_both_ways(self):
    # review: off the 1.6 km/h grid, a long SET- rounded down by a fraction of a mph and never lowered the speed
    c = Car()
    c.main_press(long=True)
    c.hold(ButtonType.decelCruise, CRUISE_LONG_PRESS + 1)
    assert c.set_mph() == 40 and c.saved("SpeedLimitFollowOffsetStreet") == 0
    c.hold(ButtonType.accelCruise, CRUISE_LONG_PRESS + 1)
    assert c.set_mph() == 45 and c.saved("SpeedLimitFollowOffsetStreet") == 5

  def test_set_minus_on_the_gas_does_not_raise_the_offset(self):
    # review: VCruiseHelper clips SET- on the gas up to vEgo; that is no offset change
    c = Car()
    c.main_press(long=True)
    c.limit_mph = 65
    c.step()
    c.gas, c.v_mph = True, 80
    c.tap(ButtonType.decelCruise)
    c.gas = False
    c.step()
    assert c.saved("SpeedLimitFollowOffsetFreeway") == 10 and c.set_mph() == 75

  def test_speed_limit_assist_mode_disables_it(self):
    # review: SLA writes the set speed too; follow would learn those writes as offset changes
    c = Car(SpeedLimitMode=Mode.assist)
    c.main_press(long=True)
    assert not c.f.follow

  def test_no_limit_keeps_the_set_speed(self):
    c = Car()
    c.limit_mph = 0
    c.main_press(long=True)
    c.step(n=10)
    assert c.f.follow and c.set_mph() == 38

  def test_resume_follows_again_set_minus_does_not(self):
    c = Car()
    c.main_press(long=True)
    c.enabled = False  # brake
    c.step(n=10)
    c.step([(ButtonType.accelCruise, True)])
    c.step([(ButtonType.accelCruise, False)])
    c.enabled = True
    c.step()
    assert c.f.follow and c.set_mph() == 45
    c.enabled = False
    c.step(n=10)
    c.step([(ButtonType.decelCruise, True)])
    c.step([(ButtonType.decelCruise, False)])
    c.enabled = True
    c.step()
    assert not c.f.follow and c.set_mph() == 38

  def pause_key_resume(self, c):
    """Brake, the limit changes while paused, then the pause key (resumeCruise after PauseResumeKey) resumes on its release."""
    c.enabled = False
    c.step(n=10)
    c.limit_mph = 65
    c.step(n=10)
    c.tap(ButtonType.resumeCruise)
    c.enabled = True
    c.step()

  def test_pause_key_resumes_follow_when_follow_was_last(self):
    # driver, 2026-12-09: the pause key resumes whatever was used last; follow was (f6 11:26.1: 44.7 on a 35 -> 79.5 on a 65)
    c = Car()
    c.main_press(long=True)
    assert c.f.follow and c.set_mph() == 45
    self.pause_key_resume(c)
    assert c.f.follow and c.set_mph() == 75

  def test_pause_key_resumes_the_fixed_set_speed_when_a_plain_cruise_was_last(self):
    # a follow, then a plain cruise from SET- the driver stepped to 40: the pause key brings back the 40, not the limit + offset
    # (101 33:58.3: 75 kept on a 40)
    c = Car()
    c.main_press(long=True)
    c.enabled = False
    c.step(n=10)
    c.tap(ButtonType.decelCruise)
    c.enabled = True
    c.step()
    c.tap(ButtonType.accelCruise, n=2)
    assert not c.f.follow and c.set_mph() == 40
    self.pause_key_resume(c)
    assert not c.f.follow and c.set_mph() == 40

  def test_pause_key_after_a_short_main_cruise_keeps_its_set_speed(self):
    # no follow this drive (f5 1:13.1: 19.9 kept on a 40)
    c = Car()
    c.main_press()
    self.pause_key_resume(c)
    assert not c.f.follow and c.set_mph() == 38

  def test_main_while_on_ends_it(self):
    c = Car()
    c.main_press(long=True)
    c.step([(ButtonType.mainCruise, True)])
    c.available, c.enabled = False, False
    c.step(n=60)
    c.step([(ButtonType.mainCruise, False)])
    assert not c.f.follow and not c.f.resume_follow

  def test_other_cars_never_follow(self):
    c = Car(safety_param=0)
    c.main_press(long=True)
    assert not c.f.follow and c.set_mph() == 38
