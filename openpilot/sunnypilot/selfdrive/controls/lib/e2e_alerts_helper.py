"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from openpilot.cereal import messaging, custom
from opendbc.car import structs
from opendbc.car.car_helpers import interfaces

from openpilot.common.params import Params
from openpilot.common.realtime import DT_MDL
from openpilot.sunnypilot import PARAMS_UPDATE_PERIOD
from openpilot.sunnypilot.selfdrive.controls.lib.op_long import op_long_active
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE, GreenLight
from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP

GREEN_LIGHT_X_THRESHOLD = 30
LEAD_DEPART_DIST_THRESHOLD = 1.0
LEAD_DEPART_MIN_SPEED = 0.5  # m/s the lead's own speed (radar vLead) while its distance grows: a stopped lead's radar distance jumps ~1 m (b4)
# m/s the lead must be going at the end of the wait: a queue lead that creeps a car length and stops is slower (14e 7:05.9, 0.77; the
# chime waits on), a lead that drives off is past it (slowest true one, 92 8:47.1: 1.02)
LEAD_DEPART_GO_SPEED = 0.9
# s a lead-departure trigger waits before it chimes (the green one waits cfg.go_wait_s): the trigger itself already needs the lead 1 m off
# and moving for 0.3 s, and the creep check above holds a slow lead, so a full go_wait_s only made the chime late (188 20:04.3, 1.0 s after
# the lead was clearly going at 20:03.4; the driver goes on the brake release, which this still catches)
LEAD_DEPART_GO_WAIT_S = 0.3
# m the lead must also be this much farther than at our stop when it chimes: a creep or a lurch that stops within 2 m is not leaving (the
# driver's rule); a 0.3 s wait alone lets a lurch past LEAD_DEPART_GO_SPEED for ~0.7 s chime at ~1.7 m
LEAD_DEPART_GO_GAIN = 2.0
TRIGGER_TIMER_THRESHOLD = 0.3
OP_GO_ACCEL = 0.1  # m/s^2: openpilot driving the speed commands at least this: it is pulling away (the car moves ~0.5 s later, 113 28:03)

GearShifter = structs.CarState.GearShifter


class E2EStates:
  INACTIVE = 0
  ARMED = 1
  CONSUMED = 2


class E2EAlertsHelper:
  def __init__(self, CP: structs.CarParams, cfg: GreenLight = DEFAULT_PROFILE.green_light):
    self.cfg = cfg
    self._params = Params()
    # the gears that do not raise wrongGear (selfdrive/car/car_events.py)
    # an unknown fingerprint (a default CarParams in tests, a stale cached one) falls back to drive alone
    iface = interfaces.get(CP.carFingerprint)
    self.drivable_gears = (GearShifter.drive, *(iface.DRIVABLE_GEARS if iface is not None else ()))
    self.frame = -1
    self.green_light_state = E2EStates.INACTIVE
    self.prev_green_light_state = E2EStates.INACTIVE
    self.lead_depart_state = E2EStates.INACTIVE
    self.prev_lead_depart_state = E2EStates.INACTIVE

    self.green_light_alert = False
    self.green_light_alert_enabled = self._params.get_bool("GreenLightAlert")
    self.lead_depart_alert = False
    self.lead_depart_alert_enabled = self._params.get_bool("LeadDepartAlert")

    self.green_light_trigger_timer = 0
    self.lead_depart_trigger_timer = 0
    self.last_lead_distance = -1
    self.last_moving_frame = -1

    self.allowed = False
    self.last_allowed = False
    self.has_lead = False
    self.lead_v = 0.0

    self.lead_depart_arm_timer = 0
    self.lead_depart_confirmed_lead = False
    self.lead_depart_armed = False

    self.moving = False
    self.long_active = False
    self.op_going = False
    self.pending_frame: int | None = None  # frame of a trigger that waits its wait (go_wait_s, LEAD_DEPART_GO_WAIT_S) before it chimes
    self.lead_held = False  # the pending lead departure reached its deadline with the lead not yet going: held until it goes, then chimes
    self.lead_d = 0.0
    self.lead_stop_d = -1.0  # the lead's closest distance at this stop, kept from the lead-departure trigger
    self.pending_green = False
    self.stop_chimed = False  # one chime per stop (green and lead-depart share it), cleared when the car moves
    self.brake_pressed = False
    self.last_brake_release_frame: int | None = None

  def _read_params(self) -> None:
    if self.frame % int(PARAMS_UPDATE_PERIOD / DT_MDL) == 0:
      self.green_light_alert_enabled = self._params.get_bool("GreenLightAlert")
      self.lead_depart_alert_enabled = self._params.get_bool("LeadDepartAlert")

  def update_alert_trigger(self, sm: messaging.SubMaster):
    CS = sm['carState']
    # openpilot drives the speed: it follows the lead off by itself (or rightly stays put when the lead only creeps), so a lead-departure
    # cue is noise (route f5 15:03.7). The green cue stays for a stop openpilot keeps holding, but not once openpilot asks to pull away: the
    # car starts moving ~0.5 s after the command, past the wait (113 28:03.4 chimed while openpilot launched on green).
    self.long_active = op_long_active(sm['carControl'])
    self.op_going = self.long_active and sm['carControl'].actuators.accel > OP_GO_ACCEL

    model_x = sm['modelV2'].position.x
    max_idx = len(model_x) - 1
    self.has_lead = sm['radarState'].leadOne.present
    lead_dRel = self.lead_d = sm['radarState'].leadOne.dRel
    lead_vLead = self.lead_v = sm['radarState'].leadOne.vLead

    standstill = CS.standstill
    moving = not standstill and CS.vEgo > 0.1

    if self.brake_pressed and not CS.brakePressed:
      self.last_brake_release_frame = self.frame
    self.brake_pressed = CS.brakePressed

    if moving:
      self.last_moving_frame = self.frame
    recent_moving = self.last_moving_frame == -1 or (self.frame - self.last_moving_frame) * DT_MDL < 2.0

    # only while stopped in a forward gear: in park or reverse (parking, backing away from a car) a 'lead departing' or a long model path
    # is not a cue to drive off
    in_drive = CS.gearShifter in self.drivable_gears
    # universal: openpilot cruise on or off (the chime waits for the car to start moving by itself, see update())
    self.allowed = in_drive and not moving and not CS.gasPressed and not recent_moving
    self.moving = moving

    # Green Light Alert
    green_light_trigger = False
    if self.green_light_state == E2EStates.ARMED:
      if model_x[max_idx] > GREEN_LIGHT_X_THRESHOLD:
        self.green_light_trigger_timer += 1
      else:
        self.green_light_trigger_timer = 0

      if self.green_light_trigger_timer * DT_MDL > TRIGGER_TIMER_THRESHOLD:
        green_light_trigger = True
    elif self.green_light_state != E2EStates.ARMED:
      self.green_light_trigger_timer = 0

    # Lead Departure Alert
    close_lead_valid = self.has_lead and lead_dRel < 8.0
    if self.allowed and not self.last_allowed and close_lead_valid:
      self.lead_depart_confirmed_lead = True
    elif not self.allowed:
      self.lead_depart_confirmed_lead = False

    if self.allowed and self.lead_depart_confirmed_lead and close_lead_valid:
      self.lead_depart_arm_timer += 1

      if self.lead_depart_arm_timer * DT_MDL >= 1.0:
        self.lead_depart_armed = True
    else:
      self.lead_depart_arm_timer = 0
      self.lead_depart_armed = False

    lead_depart_trigger = False
    if self.lead_depart_state == E2EStates.ARMED:
      if self.last_lead_distance == -1 or lead_dRel < self.last_lead_distance:
        self.last_lead_distance = lead_dRel

      if (self.last_lead_distance != -1 and lead_dRel - self.last_lead_distance > LEAD_DEPART_DIST_THRESHOLD
          and lead_vLead > LEAD_DEPART_MIN_SPEED):
        self.lead_depart_trigger_timer += 1
      else:
        self.lead_depart_trigger_timer = 0

      if self.lead_depart_trigger_timer * DT_MDL > TRIGGER_TIMER_THRESHOLD:
        lead_depart_trigger = True
        self.lead_stop_d = self.last_lead_distance
    elif self.lead_depart_state != E2EStates.ARMED:
      self.last_lead_distance = -1
      self.lead_depart_trigger_timer = 0

    self.last_allowed = self.allowed

    return green_light_trigger, lead_depart_trigger

  def _driver_released_brake(self, since_frame: int) -> bool:
    """The driver let go of the brake at most brake_release_lookback_s before since_frame and has not pressed it again: already going.
    A release edge, not 'brake up': with the car holding the stop (Auto Hold, openpilot cruise) the foot is already off the brake."""
    return (not self.brake_pressed and self.last_brake_release_frame is not None and
            self.last_brake_release_frame >= since_frame - round(self.cfg.brake_release_lookback_s / DT_MDL))

  @staticmethod
  def update_state_machine(state: int, enabled: bool, allowed: bool, triggered: bool) -> tuple[int, bool]:
    if state != E2EStates.INACTIVE:
      if not allowed or not enabled:
        state = E2EStates.INACTIVE

      else:
        if state == E2EStates.ARMED:
          if triggered:
            state = E2EStates.CONSUMED

        elif state == E2EStates.CONSUMED:
          pass

    elif state == E2EStates.INACTIVE:
      if allowed and enabled:
        state = E2EStates.ARMED

    return state, triggered

  def update(self, sm: messaging.SubMaster, events_sp: EventsSP, light_red: bool = False, mapped_light: bool = False) -> None:
    """light_red: traffic_lightd reads red at this stop; mapped_light: the stop is at a mapped traffic light (both False without them)."""
    self._read_params()

    green_light_trigger, lead_depart_trigger = self.update_alert_trigger(sm)

    self.prev_green_light_state = self.green_light_state
    self.prev_lead_depart_state = self.lead_depart_state

    self.green_light_state, self.green_light_alert = self.update_state_machine(
      self.green_light_state,
      self.green_light_alert_enabled,
      self.allowed and not self.has_lead,
      green_light_trigger
    )

    self.lead_depart_state, self.lead_depart_alert = self.update_state_machine(
      self.lead_depart_state,
      self.lead_depart_alert_enabled,
      self.allowed and self.lead_depart_armed and not self.long_active,
      lead_depart_trigger
    )

    # The chime sounds only if the car is still stopped go_wait_s (a green) or LEAD_DEPART_GO_WAIT_S (a lead departure) after the trigger
    # with no gas and no brake release: a car that starts moving by itself
    # (openpilot or the car's cruise, the driver), openpilot asking to pull away, or a driver who already let go of the brake needs no cue. Once per
    # stop. The published flags mark the chime frame (bookmark, cluster cue).
    triggered = self.green_light_alert or self.lead_depart_alert
    if self.moving:
      self.stop_chimed = False
    if not self.allowed:
      self.pending_frame = None
    elif triggered and self.pending_frame is None and not self.stop_chimed:
      self.pending_frame, self.pending_green, self.lead_held = self.frame, self.green_light_alert, False
    if self.op_going and self.pending_frame is not None:
      self.pending_frame = self.frame  # openpilot is pulling away by itself: restart the wait (a stop it keeps holding still chimes)
    # a red ahead: the wait restarts until it goes. The model's go with no car ahead is not a green while a red is read (a parked car's brake
    # lights count too); a lead that pulls away at a mapped light may be turning on red. Without a mapped light the red read past a lead is
    # mostly the lead's own brake lights, so a lead-departure there still chimes.
    red_hold = self.pending_frame is not None and light_red and (self.pending_green or mapped_light)
    if red_hold:
      self.pending_frame = self.frame
    alert_on = self.green_light_alert_enabled if self.pending_green else (self.lead_depart_alert_enabled and not self.long_active)
    if self.pending_frame is not None and not alert_on:
      self.pending_frame = None  # its alert was turned off during the wait, or openpilot took over the speed
    wait_s = self.cfg.go_wait_s if self.pending_green else LEAD_DEPART_GO_WAIT_S
    # a held lead departure already waited: it chimes the frame its lead goes
    due = (self.pending_frame is not None and not red_hold and
           (self.lead_held or (self.frame - self.pending_frame) * DT_MDL >= wait_s))
    # a lead departure chimes only once that lead is going: past the creep speed and 2 m off our stop; one that crept or lurched and stopped
    # stays held until it really drives off
    lead_going = self.lead_v > LEAD_DEPART_GO_SPEED and self.lead_d - self.lead_stop_d >= LEAD_DEPART_GO_GAIN
    if due and not self.pending_green and self.has_lead and not lead_going:
      self.pending_frame, self.lead_held, due = self.frame, True, False
    if due and self._driver_released_brake(self.pending_frame):
      self.pending_frame = None  # decided at the deadline: the driver let go of the brake and has not pressed it again, already going
    chime = due and self.pending_frame is not None
    self.green_light_alert = chime and self.pending_green
    self.lead_depart_alert = chime and not self.pending_green
    if chime:
      events_sp.add(custom.OnroadEventSP.EventName.e2eChime)
      self.stop_chimed, self.pending_frame = True, None

    self.frame += 1
