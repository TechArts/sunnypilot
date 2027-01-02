from types import SimpleNamespace

from openpilot.common.test import OpenpilotTestCase
from opendbc.car import structs
from openpilot.sunnypilot.selfdrive.controls.lib import wait_for_green as wfg
from openpilot.sunnypilot.selfdrive.selfdrived.button_state_tracker import ButtonStateTracker
from openpilot.sunnypilot.selfdrive.controls.lib.map_signals import CROSSING_LIGHT, LIGHT, STOP_SIGN, Lookup, SignalAhead

State = wfg.TrafficLightState
Drive, Park = structs.CarState.GearShifter.drive, structs.CarState.GearShifter.park
DT = 0.05


class FakeSignals:
  def __init__(self):
    self.result = Lookup(True)

  def lookup(self, fix, *args, **kwargs):
    self.fix = fix
    return self.result


def point(track, d, y):
  return SimpleNamespace(trackId=track, dRel=d, yRel=y)


class FakeSM:
  """The SubMaster fields WaitForGreen reads."""
  def __init__(self):
    self.t = 100.0
    self.cs = SimpleNamespace(vEgo=10.0, aEgo=0.5, brakePressed=False, gearShifter=Drive, steeringAngleDeg=0.0, gasPressed=False)
    self.buttons = ButtonStateTracker()  # selfdrived's, at the carState rate
    self.long_active = True
    self.lead = SimpleNamespace(present=False, dRel=0.0, radarTrackId=-1)
    self.light = SimpleNamespace(state=State.none, approachState=State.none, redHeads=0, approachDistance=-1.0, windowRed=0, windowAmber=0,
                                 windowGreen=0)
    self.light_valid = True
    self.gps_alive = True
    self.points: list = []
    self.data = {'trafficLightSP': None}

  def step(self):
    self.t += DT

  @property
  def logMonoTime(self):
    ns = int(self.t * 1e9)
    return {'modelV2': ns, 'radarTracks': ns, 'trafficLightSP': ns}

  @property
  def updated(self):
    return {'radarTracks': True, 'trafficLightSP': True}

  @property
  def alive(self):
    return {'trafficLightSP': True, 'gpsLocationSP': self.gps_alive}

  @property
  def valid(self):
    return {'trafficLightSP': self.light_valid}

  def __getitem__(self, k):
    gps = SimpleNamespace(latitude=34.23, longitude=-118.54, bearingDeg=0.0, horizontalAccuracy=1.0, bearingAccuracyDeg=1.0, fused=True,
                          hasFix=True)
    model = SimpleNamespace(position=SimpleNamespace(x=[0.0, 50.0], y=[0.0, 0.0]), orientation=SimpleNamespace(z=[0.0, 0.0]))
    return {'carState': self.cs, 'radarState': SimpleNamespace(leadOne=self.lead), 'trafficLightSP': self.light,
            'radarTracks': SimpleNamespace(points=self.points), 'gpsLocationSP': gps, 'modelV2': model,
            'carControl': SimpleNamespace(longActive=self.long_active), 'selfdriveStateSP': self.ss_sp()}[k]

  def ss_sp(self):
    ss = SimpleNamespace()
    self.buttons.publish(ss)
    return ss

  def tap(self, button):
    """A one-carState-frame (10 ms) press and release inside one 20 Hz planner frame, as selfdrived latches it."""
    self.buttons.update(SimpleNamespace(buttonEvents=[SimpleNamespace(pressed=True, type=SimpleNamespace(raw=int(button)))]))
    self.buttons.update(SimpleNamespace(buttonEvents=[SimpleNamespace(pressed=False, type=SimpleNamespace(raw=int(button)))]))


class TestCrossingDetector(OpenpilotTestCase):
  def track(self, v_lat, d=20.0, y0=-8.0, frames=12):
    det = wfg.CrossingDetector()
    out = []
    for n in range(frames):
      out = det.update(n * DT, [point(1, d, y0 + v_lat * n * DT)])
    return out

  def test_a_car_crossing(self):
    c = self.track(10.0)
    assert len(c) == 1 and c[0].v_lat > 9.0

  def test_static_slow_far_and_behind_are_not_crossing(self):
    assert self.track(0.0) == []
    assert self.track(3.0) == []  # a person or radar noise
    assert self.track(10.0, d=70.0) == []
    assert self.track(10.0, d=2.0) == []

  def test_a_track_stepping_sideways_is_a_parked_object(self):
    # a parked car's radar points: the sideways position holds for 4 frames, then jumps 1.5 m (an average of 7.5 m/s sideways)
    det = wfg.CrossingDetector()
    out = []
    for n in range(12):
      out = det.update(n * DT, [point(1, 20.0, -12.0 + 1.5 * (n // 4))])
    assert out == []

  def test_a_track_that_jumps_in_range_is_two_objects(self):
    det = wfg.CrossingDetector()
    out = []
    for n in range(12):
      out = det.update(n * DT, [point(1, 20.0 if n % 2 else 35.0, -8.0 + 10.0 * n * DT)])
    assert out == []

  def test_toward_path(self):
    assert wfg.toward_path(wfg.Crossing(20.0, -8.0, 10.0, 1))  # from the right, coming left: 0.8 s to the line
    assert not wfg.toward_path(wfg.Crossing(20.0, 8.0, 10.0, 1))  # left of the car and moving away
    assert wfg.toward_path(wfg.Crossing(20.0, 1.0, -10.0, 1))  # in the line
    assert not wfg.toward_path(wfg.Crossing(20.0, -19.0, 6.0, 1))  # 3 s away


class WaitForGreenCase(OpenpilotTestCase):
  def setUp(self, config=None):
    self.signals = FakeSignals()
    self.w = wfg.WaitForGreen(self.signals, config=config or wfg.WaitForGreenHold())
    self.sm = FakeSM()

  def frames(self, n, stop_dist=None):
    for _ in range(n):
      self.w.update(self.sm, stop_dist)
      self.sm.step()

  def stop_at_sign(self, sign_m=12.0, crawl_s=1.0):
    self.sm.cs.vEgo = 3.0
    self.signals.result = Lookup(True, ahead=SignalAhead(STOP_SIGN, sign_m))
    self.frames(10)
    self.signals.result = Lookup(True)  # close to the line the lookup loses the sign
    self.frames(int(crawl_s / DT))
    self.sm.cs.vEgo = 0.0
    self.frames(1)


class TestWaitForGreen(WaitForGreenCase):

  def approach_and_stop(self, near_stop=LIGHT):
    self.signals.result = Lookup(True, near_stop=near_stop)
    self.frames(20, stop_dist=30.0)
    self.sm.cs.vEgo = 0.0
    self.frames(1)

  def test_holds_on_red_and_releases_on_green(self):
    self.approach_and_stop()
    assert self.w.mapped_light
    self.sm.light.state = State.collecting
    self.frames(2)
    assert not self.w.guard_hold
    self.sm.light.state = State.red
    self.frames(2)
    assert self.w.guard_hold
    self.sm.light.state = State.green
    self.frames(2)
    assert not self.w.guard_hold

  def test_holds_after_a_crossing_car_until_the_light_reads(self):
    self.approach_and_stop()
    self.sm.light.state = State.collecting
    for n in range(12):
      self.sm.points = [point(1, 20.0, -8.0 + 10.0 * n * DT)]
      self.frames(1)
    assert self.w.guard_hold
    self.sm.points = []
    self.frames(int(wfg.CROSSING_HOLD_S / DT) + 2)
    assert self.w.guard_hold  # the crossing is over, the stop's light not read yet
    self.sm.light.state = State.noRed
    self.frames(1)
    assert not self.w.guard_hold

  def test_red_heads_only_behind_the_lead_are_not_the_guards_red(self):
    self.approach_and_stop()
    self.sm.lead = SimpleNamespace(present=True, dRel=5.0, radarTrackId=1)
    self.sm.light.state, self.sm.light.redHeads = State.noRed, 2  # the stop's red heads were all inside the lead's box
    self.frames(2)
    assert self.w.light_red_behind_lead and not self.w.guard_hold
    self.sm.light.redHeads = 0
    self.frames(1)
    assert not self.w.light_red_behind_lead

  def test_red_heads_behind_the_lead_count_until_it_has_moved_on(self):
    self.approach_and_stop()
    self.sm.light.state, self.sm.light.redHeads = State.noRed, 1
    self.sm.lead = SimpleNamespace(present=True, dRel=5.0, radarTrackId=1)
    self.frames(2)
    assert self.w.light_red_behind_lead
    self.sm.lead.dRel = 14.0  # beyond BOXED_LEAD_M
    self.frames(int(wfg.BOXED_LEAD_S / DT))
    assert self.w.light_red_behind_lead
    self.frames(2)
    assert not self.w.light_red_behind_lead
    self.sm.lead.dRel = 9.0  # a lead close again (the radar picks the van up again): held again
    self.frames(1)
    assert self.w.light_red_behind_lead

  def test_a_creep_on_red_keeps_the_light_for_the_re_stop(self):
    self.approach_and_stop()
    self.sm.light.state = State.red
    self.frames(int(wfg.APPROACH_S / DT) + 2)  # held on red longer than a light seen on the approach counts
    assert self.w.guard_hold
    self.signals.result = Lookup(True)  # past the line the lookup no longer has the light
    self.sm.cs.vEgo = 1.5
    self.frames(int(wfg.CREEP_M / 2 / 1.5 / DT))  # half of CREEP_M
    self.sm.cs.vEgo = 0.0
    self.frames(1)
    assert self.w.mapped_light
    self.frames(1)
    assert self.w.guard_hold

  def test_a_re_stop_farther_on_is_a_new_stop(self):
    self.approach_and_stop()
    self.signals.result = Lookup(True)
    self.sm.cs.vEgo = 1.5
    self.frames(int(2 * wfg.CREEP_M / 1.5 / DT) + 120)  # past CREEP_M and APPROACH_S since the light
    self.sm.cs.vEgo = 0.0
    self.frames(1)
    assert not self.w.mapped_light

  def test_no_hold_behind_a_car_without_a_mapped_light_or_with_a_stale_light(self):
    self.sm.lead.present, self.sm.lead.dRel = True, 8.0  # stopping behind a car in the queue
    self.approach_and_stop()
    self.sm.light.state = State.red
    self.frames(int(wfg.LEAD_STEADY_S / DT) - 25)
    assert self.w.guard_hold  # the lead not steady yet
    self.frames(10)
    assert not self.w.guard_hold  # a car stopped ahead: it is followed
    self.sm.lead.present = False
    self.sm.light_valid = False
    self.frames(2)
    assert not self.w.guard_hold

    self.setUp()
    self.approach_and_stop(near_stop=STOP_SIGN)
    self.sm.light.state = State.red
    self.frames(2)
    assert not self.w.mapped_light and not self.w.guard_hold

  def test_a_lead_that_comes_after_the_stop_does_not_release_it(self):
    # 151 7:50.7: stopped first at a red, a car crossing just ahead was the radar's lead 15-19 m out for 2 s, released the guard, and openpilot
    # launched on the red
    self.approach_and_stop()
    self.sm.light.state = State.red
    self.frames(2)
    self.sm.lead = SimpleNamespace(present=True, dRel=15.0, radarTrackId=3)
    self.frames(int(2 * wfg.LEAD_STEADY_S / DT))
    assert self.w.guard_hold and not self.w.released
    self.sm.lead.present = False
    self.frames(int(10.0 / DT))
    assert self.w.guard_hold  # still red: held until the green
    self.sm.light.state = State.green
    self.frames(2)
    assert not self.w.guard_hold

  def crawl_to_stop(self, lead_s: float, lead_d: float, cross: bool, cross_first: bool = False):
    """Crawls 2 m/s to a mapped light behind a lead lead_d out first seen lead_s before the stop, a car crossing 20 m out in the last 0.6 s
    (cross_first: the lead's first 0.6 s) if cross."""
    self.signals.result = Lookup(True, near_stop=LIGHT)
    self.sm.cs.vEgo = 2.0
    self.frames(5, stop_dist=10.0)
    self.sm.lead = SimpleNamespace(present=True, dRel=lead_d, radarTrackId=2)
    rest = max(int(lead_s / DT) - 12, 0)
    if not cross_first:
      self.frames(rest, stop_dist=10.0)
    for n in range(12):
      self.sm.points = [point(1, 20.0, -8.0 + 10.0 * n * DT)] if cross else []
      self.frames(1, stop_dist=10.0)
    self.sm.points = []
    if cross_first:
      self.frames(rest, stop_dist=10.0)
    self.sm.cs.vEgo = 0.0
    self.sm.light.state = State.red
    self.frames(int(2 * wfg.LEAD_STEADY_S / DT))

  def test_a_lead_taken_with_a_crossing_just_before_the_stop_does_not_release_it(self):
    self.crawl_to_stop(0.6, 20.0, cross=True)  # the crossing car is the lead from 0.6 s before the stop
    assert self.w.mapped_light and self.w.guard_hold and not self.w.released

  def test_a_crossing_car_steady_as_the_lead_before_the_stop_does_not_release_it(self):
    # below 4 m/s radard takes a crossing car near the path as the lead: steady before the stop, it still crossed at the lead's distance
    self.crawl_to_stop(wfg.LEAD_STEADY_S + 1.0, 20.0, cross=True, cross_first=True)
    assert self.w.mapped_light and self.w.guard_hold and not self.w.released

  def test_a_queue_lead_releases_it(self):
    self.crawl_to_stop(0.6, 6.0, cross=False)
    assert not self.w.guard_hold and self.w.released
    for lead_s, cross_first in ((0.6, False), (wfg.LEAD_STEADY_S + 1.0, True), (wfg.LEAD_STEADY_S + 1.0, False)):
      self.setUp()
      self.crawl_to_stop(lead_s, 6.0, cross=True, cross_first=cross_first)  # cross traffic beyond the lead does not matter
      assert not self.w.guard_hold and self.w.released, (lead_s, cross_first)

  def test_a_light_seen_ahead_on_the_approach_counts(self):
    self.signals.result = Lookup(True, ahead=SignalAhead(LIGHT, 25.0))
    self.frames(20)
    self.sm.cs.vEgo = 0.0
    self.frames(1)
    assert self.w.mapped_light

  def test_a_light_seen_long_before_the_stop_does_not_count(self):
    self.signals.result = Lookup(True, near_stop=LIGHT)
    self.frames(5, stop_dist=30.0)
    self.signals.result = Lookup(True)
    self.frames(int(wfg.APPROACH_S / DT) + 5)
    self.sm.cs.vEgo = 0.0
    self.frames(1)
    assert not self.w.mapped_light

  def test_alarm_when_creeping_with_a_car_crossing_toward_the_path(self):
    self.sm.cs.vEgo = 2.0
    for n in range(12):
      self.sm.points = [point(1, 20.0, -8.0 + 10.0 * n * DT)]
      self.frames(1)
    assert self.w.would_alarm
    self.sm.cs.steeringAngleDeg = 45.0  # turning: the radar picture sweeps
    self.frames(1)
    assert not self.w.would_alarm
    self.sm.cs.steeringAngleDeg, self.sm.cs.aEgo = 0.0, -1.0  # braking toward the stop
    self.frames(1)
    assert not self.w.would_alarm

  def test_no_alarm_from_a_sweep_left_by_a_turn(self):
    # moving off out of a turn: a parked car ahead sweeps across the radar while the wheel unwinds and on after it is straight
    self.sm.cs.vEgo = 2.0
    for n in range(12):
      self.sm.cs.steeringAngleDeg = max(300.0 - 60.0 * n, 0.0)  # straight from the sixth frame
      self.sm.points = [point(1, 40.0, 8.0 - 8.0 * n * DT)]
      self.frames(1)
      assert not self.w.would_alarm, n
    for n in range(12, 24):  # still crossing, now tracked with the wheel straight all along
      self.sm.points = [point(1, 40.0, 8.0 - 8.0 * n * DT)]
      self.frames(1)
    assert self.w.would_alarm

  def test_no_alarm_stopped_in_park_or_fast(self):
    for v, gear in ((0.0, Drive), (2.0, Park), (8.0, Drive)):
      self.setUp()
      self.sm.cs.vEgo, self.sm.cs.gearShifter = v, gear
      for n in range(12):
        self.sm.points = [point(1, 20.0, -8.0 + 10.0 * n * DT)]
        self.frames(1)
      assert not self.w.would_alarm, (v, gear)

  def test_fill_writes_every_field(self):
    from openpilot.cereal import custom
    self.approach_and_stop()
    self.sm.light.state = State.red
    self.frames(2)
    msg = custom.LongitudinalPlanSP.new_message()
    self.w.fill(msg.waitForGreen)
    assert msg.waitForGreen.guardHold and msg.waitForGreen.mappedLight and msg.waitForGreen.lightState == State.red
    assert msg.waitForGreen.active and not custom.LongitudinalPlanSP.new_message().waitForGreen.active  # off reads as off
    assert msg.waitForGreen.mapNearStopKind == LIGHT  # the last lookup, made on the approach, is kept while stopped

  def test_the_stop_latch_survives_a_creep(self):
    self.approach_and_stop()
    self.sm.light.state = State.red
    self.sm.cs.vEgo = 0.6  # creeping up to the line: neither stopped nor moving, the latch holds
    self.frames(10)
    assert self.w.guard_hold
    self.sm.cs.vEgo = 0.0
    self.frames(1)
    assert self.w.mapped_light and self.w.guard_hold

  def test_crossing_history_is_dropped_at_speed_and_for_a_vanished_track(self):
    self.sm.cs.vEgo = 2.0
    for n in range(4):
      self.sm.points = [point(1, 20.0, -8.0 + 10.0 * n * DT)]
      self.frames(1)
    assert 1 in self.w.crossing.hist
    self.sm.points = []
    self.frames(1)
    assert 1 not in self.w.crossing.hist
    self.sm.points = [point(2, 20.0, -8.0)]
    self.frames(1)
    self.sm.cs.vEgo = 8.0
    self.frames(1)
    assert not self.w.crossing.hist


class TestCrossTrafficAlert(WaitForGreenCase):
  def alerts(self, frames=12, track=1, d=20.0):
    n_alerts = 0
    for n in range(frames):
      self.sm.points = [point(track, d, -8.0 + 10.0 * n * DT)]
      self.frames(1)
      n_alerts += self.w.cross_alert
    return n_alerts

  def test_one_alert_per_move_off(self):
    self.sm.cs.vEgo = 0.0
    self.frames(1)
    self.sm.cs.vEgo = 1.0  # creeping off the stop while a car crosses toward the path
    assert self.alerts(40) == 1  # the car crosses the path and goes on: one alert
    self.sm.cs.vEgo = 0.0  # stops again, then moves off into the next car
    self.frames(1)
    self.sm.cs.vEgo = 1.0
    assert self.alerts(track=2) == 1

  def test_at_a_stop_sign_only_a_near_crossing_sounds(self):
    for d, want in ((35.0, 0), (20.0, 1)):  # a car on the street beyond the junction (or the radar on cars parked there), and one at it
      self.setUp()
      self.stop_at_sign()
      self.sm.cs.vEgo = 1.0
      assert self.alerts(d=d) == want, d
    self.setUp()  # away from a stop sign the alarm keeps CROSS_D: a wide intersection
    self.sm.cs.vEgo = 1.0
    assert self.alerts(d=35.0) == 1

  def test_behind_a_close_lead_only_a_crossing_just_past_it_sounds(self):
    # 5 m behind a car in a queue the far side of the intersection is past it; the lanes just ahead of it, or a lead farther out, are not
    for lead, d, want in ((5.0, 46.0, 0), (5.0, 20.0, 1), (7.0, 26.0, 1), (20.0, 46.0, 1)):
      self.setUp()
      self.sm.lead = SimpleNamespace(present=True, dRel=lead, radarTrackId=7)
      self.sm.cs.vEgo = 1.0
      assert self.alerts(d=d) == want, (lead, d)

  def follow(self, d=10.0, track=7):
    """Stopped behind a car ahead (a lead for LEAD_STEADY_S)."""
    self.sm.cs.vEgo = 0.0
    self.sm.lead = SimpleNamespace(present=True, dRel=d, radarTrackId=track)
    self.frames(int(wfg.LEAD_STEADY_S / DT) + 1)
    self.sm.cs.vEgo = 1.0

  def test_behind_a_car_ahead_only_a_near_crossing_not_beside_it_sounds(self):
    # 140 21:36: a car in the next lane beside the lead is no crossing; one in the cross lanes ahead of it, or between, is, and so is a car
    # crossing close ahead that the radar takes as the lead itself. 13c 17:38, 141 11:45: the radar on cars stopped at the side 24-31 m out
    for track, d, want in ((1, 11.0, 0), (1, 8.5, 0), (1, 15.0, 1), (1, 5.5, 1), (7, 11.0, 1), (1, 26.0, 0), (1, 21.0, 1)):
      self.setUp()
      self.follow()
      assert self.alerts(track=track, d=d) == want, (track, d)

  def test_at_a_stop_sign_behind_a_car_ahead_no_crossing_past_it_sounds(self):
    # 13c 16:56, 144 1:52: the lead takes the sign first and the car stops at the line itself; one crossing between the car and a lead
    # already through the junction does sound
    for lead, d, want in ((6.0, 17.0, 0), (25.0, 8.0, 1), (None, 17.0, 1)):
      self.setUp()
      self.stop_at_sign()
      if lead is not None:
        self.follow(d=lead)
      self.sm.cs.vEgo = 1.0
      assert self.alerts(d=d) == want, (lead, d)

  def test_no_alert_on_a_move_off_at_a_mapped_green(self):
    # 145 4:21: the alarm sounded at 1.0 m/s, where the stop at the mapped light ends; on its red it is a start on red
    # creeping on, the light reads red again before the car passes MOVING_SPEED: a start on red
    for light, creep_light, want in ((State.green, State.green, 0), (State.red, State.red, 1), (State.green, State.red, 1)):
      self.setUp()
      self.signals.result = Lookup(True, near_stop=LIGHT)
      self.frames(20, stop_dist=30.0)
      self.sm.cs.vEgo = 0.0
      self.sm.light.state = light
      self.frames(2)
      self.sm.cs.vEgo = 0.5
      self.sm.light.state = creep_light
      self.frames(1)
      self.sm.cs.vEgo = 1.5
      assert self.alerts() == want, (light, creep_light)

  def test_a_crawl_after_a_green_alerts_past_the_intersection(self):
    # slow traffic after a green launch never stops or reaches ALARM_MAX_SPEED: GREEN_GO_M on, a car crossing sounds again
    for crawl_m, want in ((wfg.GREEN_GO_M - 10.0, 0), (wfg.GREEN_GO_M + 5.0, 1)):
      self.setUp()
      self.signals.result = Lookup(True, near_stop=LIGHT)
      self.frames(20, stop_dist=30.0)
      self.sm.cs.vEgo = 0.0
      self.sm.light.state = State.green
      self.frames(2)
      self.sm.cs.vEgo = 1.5
      self.frames(int(crawl_m / (1.5 * DT)))
      assert self.alerts() == want, crawl_m

  def test_no_alert_once_under_way_or_while_braking(self):
    self.sm.cs.vEgo = 3.0  # moving off done: the alarm is still logged, it does not sound
    assert self.alerts() == 0 and self.w.would_alarm
    self.setUp()
    self.sm.cs.vEgo, self.sm.cs.aEgo = 1.0, -0.8  # braking toward the line past a crossing car
    assert self.alerts() == 0 and not self.w.would_alarm

  def test_with_openpilot_long_off_too(self):
    self.sm.long_active = False
    self.sm.cs.vEgo = 1.0
    assert self.alerts() == 1


class TestStopSignHold(WaitForGreenCase):
  def cross(self, y0=-8.0, v_lat=10.0, frames=12, d=20.0):
    for n in range(frames):
      self.sm.points = [point(1, d, y0 + v_lat * n * DT)]
      self.frames(1)
    self.sm.points = []

  def test_holds_while_a_car_crosses_then_lets_go(self):
    self.stop_at_sign()
    assert self.w.stop_sign and not self.w.sign_hold
    self.cross()
    assert self.w.sign_hold and self.w.hold and not self.w.guard_hold
    self.frames(int(wfg.CROSSING_HOLD_S / DT) + 2)
    assert not self.w.sign_hold and not self.w.hold

  def test_no_hold_with_long_off_away_from_the_sign_or_for_a_car_moving_away(self):
    self.sm.long_active = False
    self.stop_at_sign()
    self.cross()
    assert not self.w.sign_hold
    self.setUp()
    self.stop_at_sign(sign_m=60.0)  # stopped behind a car 50 m short of the sign
    self.cross()
    assert not self.w.stop_sign and not self.w.sign_hold
    self.setUp()
    self.stop_at_sign()
    self.cross(y0=8.0)  # left of the path and moving away from it
    assert not self.w.sign_hold

  def test_gas_releases_it(self):
    self.stop_at_sign()
    self.sm.cs.gasPressed = True
    self.cross()
    assert not self.w.sign_hold

  def test_res_and_a_car_ahead_release_it(self):
    self.stop_at_sign()
    self.sm.tap(structs.CarState.ButtonEvent.Type.resumeCruise)
    self.cross()
    assert not self.w.sign_hold
    self.setUp()
    self.sm.lead.present, self.sm.lead.dRel = True, 8.0  # stopped behind a car at the sign: it is followed
    self.stop_at_sign()
    self.frames(int(wfg.LEAD_STEADY_S / DT) + 1)
    self.cross()
    assert not self.w.sign_hold

  def test_only_a_near_crossing_holds(self):
    self.stop_at_sign()
    self.cross(d=35.0)  # the street beyond a T junction, where the radar reads parked cars as crossing
    assert not self.w.sign_hold
    self.cross(d=20.0)
    assert self.w.sign_hold

  def test_no_sign_hold_at_a_mapped_light(self):
    self.sm.cs.vEgo = 3.0
    self.signals.result = Lookup(True, near_stop=LIGHT, ahead=SignalAhead(STOP_SIGN, 12.0))
    self.frames(10)
    self.sm.cs.vEgo = 0.0
    self.frames(1)
    self.cross()
    assert self.w.mapped_light and not self.w.stop_sign and not self.w.sign_hold

  def test_a_re_stop_after_a_creep_past_the_line_is_not_at_the_sign(self):
    for creep_s, at_sign in ((2.0, True), (6.0, False)):  # 3 m on: still at the line; 9 m on: in the intersection
      self.setUp()
      self.stop_at_sign()
      self.sm.cs.vEgo = 1.5
      self.frames(int(creep_s / DT))
      self.sm.cs.vEgo = 0.0
      self.frames(1)
      self.cross()
      assert self.w.sign_hold == at_sign, creep_s

  def test_the_sign_is_kept_past_the_mapped_line_and_dropped_beyond_it(self):
    self.stop_at_sign(sign_m=4.0, crawl_s=2.0)  # 2 m past the mapped line: the painted line was past it
    self.cross()
    assert self.w.sign_hold
    self.setUp()
    self.stop_at_sign(sign_m=4.0, crawl_s=6.0)  # 14 m past it: through the intersection
    assert not self.w.stop_sign

  def test_a_farther_sign_waits_until_the_near_one_is_passed(self):
    self.sm.cs.vEgo = 3.0
    self.signals.result = Lookup(True, ahead=SignalAhead(STOP_SIGN, 15.0))
    self.frames(1)
    self.signals.result = Lookup(True, ahead=SignalAhead(STOP_SIGN, 90.0))  # the lookup moved on to the next sign
    self.frames(int(2.0 / DT))
    self.sm.cs.vEgo = 0.0
    self.frames(1)
    assert self.w.stop_sign

  def test_off_it_is_logged_but_does_not_act(self):
    self.setUp(wfg.WaitForGreenHold(hold=False))
    self.stop_at_sign()
    self.cross()
    assert self.w.sign_hold and not self.w.hold


class TestStartOnRedGuard(WaitForGreenCase):
  def setUp(self, hold=True):
    super().setUp(wfg.WaitForGreenHold(hold=hold, prompt_s=30.0))

  def stop_at_red(self, near_stop=LIGHT):
    self.signals.result = Lookup(True, near_stop=near_stop)
    self.frames(20, stop_dist=30.0)
    self.sm.cs.vEgo = 0.0
    self.sm.light.state = State.red
    self.frames(2)

  def test_holds_from_red_to_green_even_when_the_head_is_lost(self):
    self.stop_at_red()
    assert self.w.guard_hold and self.w.hold
    self.sm.light.state = State.none  # traffic_lightd loses the head: the latch keeps the hold
    self.frames(40)
    assert self.w.hold
    self.sm.light.state = State.green
    self.frames(1)
    assert not self.w.hold and not self.w.guard_hold
    self.sm.light.state = State.red  # still stopped when the light cycles back to red: it holds again
    self.frames(2)
    assert self.w.hold

  def test_gas_and_res_release_it_for_the_rest_of_the_stop(self):
    for release in ("gas", "res"):
      self.setUp()
      self.stop_at_red()
      assert self.w.hold
      if release == "gas":
        self.sm.cs.gasPressed = True
      else:
        self.sm.tap(structs.CarState.ButtonEvent.Type.resumeCruise)  # pressed and released between two planner frames
      self.frames(1)
      self.sm.cs.gasPressed = False
      self.frames(10)
      assert not self.w.hold, release

  def test_the_next_stop_arms_again_after_moving_off(self):
    self.stop_at_red()
    self.sm.cs.gasPressed = True
    self.frames(1)
    self.sm.cs.gasPressed = False
    self.sm.cs.vEgo = 10.0
    self.stop_at_red()
    assert self.w.hold

  def test_res_held_across_frames_and_accel_release_it(self):
    for button in (structs.CarState.ButtonEvent.Type.accelCruise, structs.CarState.ButtonEvent.Type.resumeCruise):
      self.setUp()
      self.stop_at_red()
      self.sm.buttons.update(SimpleNamespace(buttonEvents=[SimpleNamespace(pressed=True, type=SimpleNamespace(raw=int(button)))]))
      self.frames(1)
      assert not self.w.hold, button

  def test_engaging_with_set_at_the_red_arms_it(self):
    self.sm.long_active = False
    self.stop_at_red()
    assert not self.w.hold
    self.sm.long_active = True  # SET at the red: not a release
    self.frames(2)
    assert self.w.hold

  def test_never_with_long_off(self):
    self.sm.long_active = False
    self.stop_at_red()
    assert not self.w.guard_hold

  def test_a_crossing_car_holds_only_before_a_green(self):
    self.stop_at_red()
    self.sm.light.state = State.green
    for n in range(12):
      self.sm.points = [point(1, 20.0, -8.0 + 10.0 * n * DT)]
      self.frames(1)
    assert not self.w.guard_hold  # after the green a crossing car is the alarm's, not the guard's

  def test_off_it_is_logged_but_does_not_act(self):
    self.setUp(hold=False)
    self.stop_at_red()
    assert self.w.guard_hold and not self.w.hold

  def test_one_prompt_per_hold(self):
    self.stop_at_red()
    prompts = 0
    for _ in range(int(60.0 / DT)):
      self.frames(1)
      prompts += self.w.hold_prompt
    assert prompts == 1 and self.w.hold

  def test_the_profile_default_holds(self):
    assert wfg.WaitForGreenHold().hold


class TestPlannerGuard(OpenpilotTestCase):
  """LongitudinalPlannerSP.start_on_red_guard: a stop with no positive accel while the guard acts, its alert for the whole hold (the stop-sign
  hold's when the plan would go)."""
  def guard(self, hold, prompt=False, should_stop=False, a_target=0.6, guard_hold=None):
    from openpilot.sunnypilot.selfdrive.controls.lib.longitudinal_planner import EventNameSP, LongitudinalPlannerSP
    events = []
    w = None if hold is None else SimpleNamespace(hold=hold, hold_prompt=prompt, guard_hold=hold if guard_hold is None else guard_hold)
    planner = SimpleNamespace(wait_for_green=w, events_sp=SimpleNamespace(add=events.append))
    return LongitudinalPlannerSP.start_on_red_guard(planner, should_stop, a_target), events, EventNameSP

  def test_holding_turns_a_go_into_a_stop_with_the_alert(self):
    out, events, E = self.guard(True)
    assert out == (True, 0.0) and events == [E.waitForGreenHold]
    out, events, E = self.guard(True, prompt=True, should_stop=True, a_target=-0.3)
    assert out == (True, -0.3) and events == [E.waitForGreenHold, E.waitForGreenPrompt]

  def test_the_guard_banner_shows_through_the_red_wait(self):
    # 140 2:34: the plan stopped through the red, its go came 0.5 s before traffic_lightd's green; the banner showed only then
    out, events, E = self.guard(True, should_stop=True, a_target=0.0)
    assert out == (True, 0.0) and events == [E.waitForGreenHold]

  def test_the_stop_sign_hold_shows_its_own_banner(self):
    out, events, E = self.guard(True, guard_hold=False)
    assert out == (True, 0.0) and events == [E.crossTrafficHold]
    out, events, E = self.guard(True, guard_hold=False, should_stop=True, a_target=0.0)
    assert out == (True, 0.0) and events == []

  def test_not_holding_or_no_shadow_leaves_the_plan(self):
    for hold in (False, None):
      out, events, _ = self.guard(hold)
      assert out == (False, 0.6) and events == []


class TestOnARealSubMaster(OpenpilotTestCase):
  def test_nothing_received_yet(self):
    from openpilot.cereal import messaging, custom
    sm = messaging.SubMaster(['carState', 'carControl', 'radarState', 'radarTracks', 'modelV2', 'gpsLocationSP', 'trafficLightSP', 'selfdriveStateSP'])
    sm.logMonoTime['modelV2'] = 10**9
    w = wfg.WaitForGreen(FakeSignals())
    w.update(sm, None)  # every message the default (stopped, no fix, no tracks, no light)
    msg = custom.LongitudinalPlanSP.new_message()
    w.fill(msg.waitForGreen)
    assert not w.guard_hold and not w.would_alarm and w.light_state == State.none

  def test_an_unreadable_signals_file_turns_the_map_off(self):
    import os
    import tempfile
    with tempfile.TemporaryDirectory() as d:
      path = os.path.join(d, 'signals.npz')
      with open(path, 'wb') as f:
        f.write(b'PK\x03\x04 truncated')
      assert not wfg.load_signals(path).loaded


class TestYellow(WaitForGreenCase):
  def setUp(self):
    super().setUp()
    self.sm.cs.vEgo = 18.0  # 40 mph

  def at(self, d, state, kind=LIGHT):
    self.signals.result = Lookup(True, ahead=SignalAhead(kind, d))
    self.sm.light.approachState = state
    self.w.update(self.sm, None)
    self.sm.step()

  def test_a_yellow_it_can_stop_for_would_brake(self):
    self.at(80.0, State.amber)  # 18^2 / (2 * 77) = 2.1 m/s^2
    assert self.w.yellow_would_brake and abs(self.w.yellow_accel + 2.1) < 0.05

  def test_a_yellow_too_close_to_stop_for_goes_on(self):
    self.at(40.0, State.amber)  # 4.4 m/s^2: past the point of a stop, the dilemma zone
    assert self.w.yellow_state == State.amber and not self.w.yellow_would_brake and self.w.yellow_accel == 0.0

  def test_green_no_light_or_a_stop_sign_never_brakes(self):
    self.at(80.0, State.green)
    assert not self.w.yellow_would_brake
    self.at(80.0, State.amber, kind=STOP_SIGN)
    assert not self.w.yellow_would_brake and self.w.yellow_state == State.none
    self.sm.light_valid = False
    self.at(80.0, State.amber)
    assert not self.w.yellow_would_brake

  def test_green_ahead_only_for_a_fresh_green_at_a_mapped_light(self):
    self.at(90.0, State.green)
    assert self.w.green_ahead
    for state in (State.none, State.amber, State.red):
      self.at(90.0, state)
      assert not self.w.green_ahead, state
    self.at(90.0, State.green, kind=STOP_SIGN)
    assert not self.w.green_ahead
    self.sm.light_valid = False
    self.at(90.0, State.green)
    assert not self.w.green_ahead

  def test_a_green_counts_only_when_first_read_far_enough_out(self):
    # red_112_0125: a red read green from 12 m in; a green first read 90 m out carries to the line while it reads green
    self.at(wfg.GREEN_MIN_M - 5.0, State.green)
    assert not self.w.green_ahead
    self.at(wfg.GREEN_MIN_M - 10.0, State.green)
    assert not self.w.green_ahead, 'still the near read'
    self.setUp()  # a light approached from far out
    for d in (90.0, 40.0, 10.0):
      self.at(d, State.green)
      assert self.w.green_ahead, d
    self.at(8.0, State.none)
    self.at(6.0, State.green)
    assert not self.w.green_ahead, 'a green read again after a gap, 6 m out'

  def test_the_next_light_starts_without_the_last_ones_green(self):
    # the lookup hands over to the next light while the approach state still carries the last light's green (approach.HOLD_S)
    for d in (90.0, 40.0, 10.0):
      self.at(d, State.green)
    assert self.w.green_ahead
    self.at(140.0, State.green)
    assert not self.w.green_ahead
    for _ in range(round(wfg.NEW_LIGHT_GREEN_S / DT) - 1):
      self.at(140.0, State.green)
      assert not self.w.green_ahead
    self.at(139.0, State.green)
    self.at(138.0, State.green)
    assert self.w.green_ahead, 'the next light read green past the carry'


class TestRedAhead(WaitForGreenCase):
  """The red cue's map source (WaitForGreen.red_light_ahead_m): 18 m/s, so an amber counts as red from 90 m out (AMBER_RED_S)."""
  CONFIRM = round(wfg.RED_CONFIRM_S / DT)

  def setUp(self, config=None):
    super().setUp(config)
    self.sm.cs.vEgo = 18.0

  def hold(self, d, state, frames, kind=LIGHT):
    self.signals.result = Lookup(True, ahead=SignalAhead(kind, d))
    self.sm.light.approachState = state
    self.frames(frames)

  def test_a_red_counts_once_confirmed(self):
    self.hold(70.0, State.red, self.CONFIRM - 5)
    assert self.w.red_light_ahead_m() is None  # a glimpse carried through the approach hold is not enough
    self.hold(70.0, State.red, 10)
    assert self.w.red_light_ahead_m() == 70.0
    self.hold(65.0, State.green, 1)
    assert self.w.red_light_ahead_m() is None

  def test_a_far_amber_turns_red_before_the_car_gets_there(self):
    self.hold(100.0, State.amber, self.CONFIRM + 5)
    assert self.w.red_light_ahead_m() == 100.0

  def test_a_near_amber_is_a_yellow_not_a_red(self):
    self.hold(80.0, State.amber, 1)  # 4.4 s to the line at 18 m/s
    self.hold(60.0, State.amber, self.CONFIRM + 5)  # still the same amber: its first frame decides
    assert self.w.red_light_ahead_m() is None

  def test_an_amber_after_a_red_stays_red(self):
    self.hold(50.0, State.red, 2)
    self.hold(40.0, State.amber, self.CONFIRM + 5)
    assert self.w.red_light_ahead_m() == 40.0

  def test_no_red_from_a_crossing_lights_amber_or_without_a_light(self):
    self.hold(150.0, State.amber, self.CONFIRM + 5, kind=CROSSING_LIGHT)
    assert self.w.red_light_ahead_m() is None
    self.hold(150.0, State.red, self.CONFIRM + 5, kind=CROSSING_LIGHT)
    assert self.w.red_light_ahead_m() == 150.0
    self.hold(60.0, State.red, self.CONFIRM + 5, kind=STOP_SIGN)
    assert self.w.red_light_ahead_m() is None

  def test_a_flashing_amber_lapses_without_a_red(self):
    self.hold(100.0, State.amber, self.CONFIRM + 5)
    assert self.w.red_light_ahead_m() == 100.0
    self.hold(100.0, State.amber, round((wfg.AMBER_RED_S + wfg.RED_CONFIRM_S) / DT))  # it never turns red: a flashing yellow
    assert self.w.red_light_ahead_m() is None
    self.hold(100.0, State.amber, 100)
    assert self.w.red_light_ahead_m() is None

  def test_the_next_light_starts_unread(self):
    self.hold(8.0, State.red, self.CONFIRM + 5)
    assert self.w.red_light_ahead_m() == 8.0
    self.hold(120.0, State.red, 1)  # past the line, the lookup gives the next light; the state still carries the last one's red
    assert self.w.red_light_ahead_m() is None
    self.hold(120.0, State.red, self.CONFIRM + 5)
    assert self.w.red_light_ahead_m() == 120.0

  def test_a_flashing_red_is_a_stop_sign_not_a_red_light(self):
    # the approach state reads red throughout (approach.HOLD_S carries it over the dark phases): 0.5 s lit, 0.6 s dark, as on 17a 13:00
    d = 60.0
    for lit_frames, red in ((10, 3), (12, 1), (10, 3), (12, 1), (10, 3)):
      self.sm.light.windowRed = red
      self.sm.light.approachDistance = d
      self.hold(d, State.red, lit_frames)
      d -= 10.0
    assert self.w.flashing_red_ahead_m() == d + 10.0
    assert self.w.red_light_ahead_m() is None
    # a dropout (a lead hides a head: 2 lamps, then a steady 3): red_ahead has run all along, but the light stays the stop cue's
    for red in (2, 3):
      self.sm.light.windowRed = red
      self.hold(d, State.red, 40)
      assert self.w.flashing_red_ahead_m() == d
      assert self.w.red_light_ahead_m() is None
    self.sm.light.approachDistance = -1.0  # the approach ends: the next red is a red light again
    self.hold(d, State.red, 1)
    self.sm.light.approachDistance = d
    self.hold(d, State.red, self.CONFIRM + 5)
    assert self.w.flashing_red_ahead_m() is None
    assert self.w.red_light_ahead_m() == d

  def test_a_steady_red_is_no_flashing_red(self):
    self.sm.light.windowRed, self.sm.light.approachDistance = 3, 60.0
    self.hold(60.0, State.red, 60)
    assert self.w.flashing_red_ahead_m() is None and self.w.red_light_ahead_m() == 60.0


class TestStopSignAhead(WaitForGreenCase):

  def test_only_a_clear_stop_sign(self):
    self.signals.result = Lookup(True, ahead=SignalAhead(STOP_SIGN, 40.0))
    self.w.update(self.sm, None)
    assert self.w.map_ahead.stop_sign_ahead_m() == 40.0
    self.signals.result = Lookup(True, ahead=SignalAhead(STOP_SIGN, 40.0, clear=False))  # maybe the through road of a two-way stop
    self.w.update(self.sm, None)
    assert self.w.map_ahead.stop_sign_ahead_m() is None and self.w.map_ahead.signal_ahead_m() == 40.0  # the map hold still sees it
    self.signals.result = Lookup(True, ahead=SignalAhead(LIGHT, 40.0))
    self.w.update(self.sm, None)
    assert self.w.map_ahead.stop_sign_ahead_m() is None

  def test_a_dead_gps_feed_is_no_fix(self):
    self.w.update(self.sm, None)
    assert self.signals.fix.fused
    self.sm.gps_alive = False
    self.w.update(self.sm, None)
    assert not self.signals.fix.fused
