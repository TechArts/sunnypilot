"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from opendbc.car import structs
from opendbc.car.hyundai.carstate import MAIN_PAIR_FRAMES
from opendbc.sunnypilot.car.hyundai.values import HyundaiSafetyFlagsSP
from openpilot.cereal import custom
from openpilot.common.realtime import DT_CTRL
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.selfdrived.events import EVENTS_SP, ET, AudibleAlert, main_not_accepted_alert
from openpilot.selfdrive.selfdrived.events import Events
from openpilot.sunnypilot.selfdrive.car.car_specific import CarSpecificEventsSP
from openpilot.sunnypilot.selfdrive.selfdrived.main_not_accepted import MAIN_ACCEPT_FRAMES, MAIN_ALERT_MAX_FRAMES

ButtonType = structs.CarState.ButtonEvent.Type


def car_state(available=False, main=None, v_ego=0.0):
  cs = structs.CarState(vEgo=v_ego)
  cs.cruiseState.available = available
  if main is not None:
    cs.buttonEvents = [structs.CarState.ButtonEvent(type=ButtonType.mainCruise, pressed=main)]
  return cs


class Drive:
  """selfdrived steps of MainNotAccepted (in CarSpecificEventsSP) on the GV70 (main-button engage); fired: the step indexes it held the event on."""
  def __init__(self, main_button_engage=True):
    CP = structs.CarParams(brand="hyundai")
    CP_SP = structs.CarParamsSP(safetyParam=int(HyundaiSafetyFlagsSP.MAIN_BUTTON_ENGAGE) if main_button_engage else 0)
    self.car_events_sp = CarSpecificEventsSP(CP, CP_SP)
    self.frame = 0
    self.fired: list[int] = []

  def step(self, cs, n=1, fresh=True):
    for _ in range(n):
      if self.car_events_sp.update(cs, Events(), fresh).has(custom.OnroadEventSP.EventName.mainNotAccepted):
        self.fired.append(self.frame)
      self.frame += 1
      cs, fresh = car_state(cs.cruiseState.available, v_ego=cs.vEgo), True  # the press is on its first frame only


class TestMainNotAccepted(OpenpilotTestCase):
  def test_wait_outlasts_the_engage_pairing_window(self):
    # the camera's main may still rise inside carstate's main-press pairing window: no alert before it closes
    assert MAIN_ACCEPT_FRAMES > MAIN_PAIR_FRAMES

  def test_dropped_press_from_off_holds_the_alert_from_a_second_for_three(self):
    # f6 32:02.6: a short MAIN at a stop, the camera drops it, cruise main stays off
    d = Drive()
    d.step(car_state(main=True))
    d.step(car_state(), n=3 * MAIN_ACCEPT_FRAMES + MAIN_ALERT_MAX_FRAMES)
    assert d.fired == list(range(MAIN_ACCEPT_FRAMES, MAIN_ACCEPT_FRAMES + MAIN_ALERT_MAX_FRAMES))

  def test_accepted_press_never_alerts(self):
    # the camera's main rose 0.04-0.18 s into every accepted MAIN from off; a long MAIN's at ~0.15 s (f5 1:40.6)
    d = Drive()
    d.step(car_state(main=True))
    d.step(car_state(), n=15)
    d.step(car_state(available=True), n=2 * MAIN_ACCEPT_FRAMES)
    assert d.fired == []

  def test_an_accepted_press_ends_the_alert_at_once(self):
    # 107 11:32.1 dropped, 11:34.3 accepted (follow +7): the follow alert must not wait behind this one (R1 2026-12-09 F1)
    d = Drive()
    d.step(car_state(main=True))
    d.step(car_state(), n=int(1.5 / DT_CTRL) - 1)
    accept = d.frame
    d.step(car_state(main=True))
    d.step(car_state(), n=15)
    d.step(car_state(available=True), n=MAIN_ALERT_MAX_FRAMES)
    assert d.fired == list(range(MAIN_ACCEPT_FRAMES, accept))

  def test_main_turning_cruise_off_never_alerts(self):
    # a MAIN with main on turns it off on purpose (f6 31:44.9: a long MAIN from standby)
    d = Drive()
    d.step(car_state(available=True), n=10)
    d.step(car_state(available=True, main=True))
    d.step(car_state(), n=3 * MAIN_ACCEPT_FRAMES + MAIN_ALERT_MAX_FRAMES)
    assert d.fired == []

  def test_a_newer_press_restarts_the_wait(self):
    # f6 32:11.2 / 32:13.7 / 32:15.2: presses 1.5-2.5 s apart, an alert a second after each
    d = Drive()
    d.step(car_state(main=True))
    d.step(car_state(), n=MAIN_ACCEPT_FRAMES // 2 - 1)
    d.step(car_state(main=True))
    d.step(car_state(), n=2 * MAIN_ACCEPT_FRAMES + MAIN_ALERT_MAX_FRAMES)
    start = MAIN_ACCEPT_FRAMES // 2 + MAIN_ACCEPT_FRAMES
    assert d.fired == list(range(start, start + MAIN_ALERT_MAX_FRAMES))

  def test_a_repeated_carstate_does_not_restart_the_wait(self):
    # selfdrived repeats the last carState when none arrived: its press is the same one
    d = Drive()
    d.step(car_state(main=True))
    d.step(car_state(main=True), fresh=False)
    d.step(car_state(), n=2 * MAIN_ACCEPT_FRAMES)
    assert d.fired[0] == MAIN_ACCEPT_FRAMES

  def test_only_with_main_button_engage(self):
    d = Drive(main_button_engage=False)
    d.step(car_state(main=True))
    d.step(car_state(), n=2 * MAIN_ACCEPT_FRAMES)
    assert d.fired == []

  def test_alert_says_what_to_do(self):
    assert EVENTS_SP[custom.OnroadEventSP.EventName.mainNotAccepted][ET.PERMANENT] is main_not_accepted_alert
    stopped = main_not_accepted_alert(None, car_state(v_ego=0.0), None, False, 0, None)
    moving = main_not_accepted_alert(None, car_state(v_ego=15.0), None, False, 0, None)
    assert stopped.alert_text_1 == moving.alert_text_1 == "MAIN not accepted"
    assert stopped.alert_text_2 == "Cruise stayed off: press MAIN again once moving"
    assert moving.alert_text_2 == "Cruise stayed off: press MAIN again"
    # held per frame by MainNotAccepted: it goes 0.2 s after the condition does
    assert stopped.audible_alert == AudibleAlert.prompt and stopped.duration == int(.2 / DT_CTRL)
