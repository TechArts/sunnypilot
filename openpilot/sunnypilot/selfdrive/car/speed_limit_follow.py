"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Speed-limit follow (Genesis GV70, main-button engage): a long MAIN from cruise off (the car's long-MAIN bit, carStateSP.mainCruiseLong)
engages openpilot cruise as a short MAIN does, then sets the speed to the speed limit + the driver's offset and keeps following every accepted
limit change. The car controller turns the long press into the camera's main (opendbc ccnc.py LongMain).
- RES+/SET- while following change the offset by the step they make on the set speed, kept per class (street / freeway) in params. Only a
  set-speed change in the button's own direction while it is held (or on its release) counts, and none while the gas is pressed. A tap counts
  for the limit the last set speed was applied for (one released on the frame a new limit arrives is the old limit's).
- On a low limit (at or below DriverProfile.speed_limit.low_limit_max_mph, 30; km/h display: 50) the offset in force starts at
  min(saved, low_limit_offset_cap_mph) (5; km/h: 8). RES+/SET- there change that low-limit offset (at most the cap, at least OFFSET_RANGE's
  low end) and never the saved one; the next limit above the low ones drops it and the saved offset applies again. Saved +11 on a 25 limit
  sets 30; RES+ there does nothing (the follow alert '+5' plays again as feedback), the first SET- sets 29; the next 40 sets 51.
- No limit known: the set speed stays.
- Leaving: as any cruise (brake, pause key, CANCEL, MAIN). RES+ or the pause key resume following; SET- or a short MAIN start a plain cruise.
- Off while Speed Limit Assist (SpeedLimitMode assist) is on: both would write the set speed.
"""
from opendbc.car import structs
from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.common.params import Params
from openpilot.selfdrive.car.cruise import IMPERIAL_INCREMENT, V_CRUISE_MAX
from openpilot.sunnypilot.selfdrive.car.main_button_engage import main_button_engage
from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import Mode, freeway_min
from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE, DriverProfile

ButtonType = car.CarState.ButtonEvent.Type

LOW_LIMIT_KPH = (50, 8)  # km/h display: a limit at or below 50 uses at most +8 (the profile's _mph keys apply with an imperial display)
OFFSET_RANGE = (-10, 25)  # displayed units
OFFSET_PARAMS = {False: "SpeedLimitFollowOffsetStreet", True: "SpeedLimitFollowOffsetFreeway"}
RESUME_BUTTONS = (ButtonType.accelCruise, ButtonType.resumeCruise)
PLAIN_BUTTONS = (ButtonType.decelCruise, ButtonType.setCruise, ButtonType.mainCruise)
SPEED_BUTTONS = {ButtonType.accelCruise: 1, ButtonType.resumeCruise: 1, ButtonType.decelCruise: -1, ButtonType.setCruise: -1}


class SpeedLimitFollow:
  def __init__(self, CP: structs.CarParams, CP_SP: structs.CarParamsSP, params: Params | None = None, profile: DriverProfile = DEFAULT_PROFILE):
    self.params = params or Params()
    self.available = (profile.main_button.long_press == "speed_limit_follow" and main_button_engage(CP, CP_SP) and not CP.pcmCruise and
                      self.params.get("SpeedLimitMode", return_default=True) != Mode.assist)
    self.speed_limit_cfg = profile.speed_limit
    self.low_limit = {False: (profile.speed_limit.low_limit_max_mph, profile.speed_limit.low_limit_offset_cap_mph), True: LOW_LIMIT_KPH}
    self.offsets = {fw: int(self.params.get(OFFSET_PARAMS[fw], return_default=True)) for fw in (False, True)}
    self.follow = False  # following now (cruise engaged in this mode)
    self.resume_follow = False  # the last session followed: RES+ / pause key resume it
    self.main_long = False  # this MAIN press is a long one (the car's long-MAIN bit was seen since it went down)
    self.main_from_off = False
    self.main_long_used = False
    self.last_engage_button = None
    self.speed_button_dir = 0  # +1 / -1 while RES+ / SET- is held, and on the frame it is released (its short-press step lands there)
    self._speed_released = False
    self.enabled_prev = False
    self.applied_kph: float | None = None
    self.offset_in_use = 0
    self.low_offset: int | None = None  # this session's offset on the low limits (see the docstring), None off them
    # the class of the limit the last set speed was applied for (custom.capnp CarStateSP.SpeedLimitFollowClass names), None: no limit known
    self.applied_class: str | None = None
    self.limit_class = "none"  # the class of the last known limit this session (carStateSP.speedLimitFollowClass)
    self.feedback = 0  # carStateSP.speedLimitFollowFeedback: +1 for each tap the low-limit offset's range dropped

  def _buttons(self, CS: car.CarState, CS_SP: structs.CarStateSP) -> None:
    held_dir = self.speed_button_dir if self.speed_button_dir and not self._speed_released else 0
    self._speed_released = False
    for b in CS.buttonEvents:
      b_type = getattr(b.type, "raw", b.type)
      if b_type == ButtonType.mainCruise:
        if b.pressed:
          self.main_long, self.main_long_used = False, False
          self.main_from_off = not CS.cruiseState.available
          self.last_engage_button = ButtonType.mainCruise  # MAIN engages on the press (the camera's main rises before the release)
          if CS.cruiseState.available:  # MAIN turns cruise off
            self.follow = self.resume_follow = False
        else:  # a long MAIN engages while it is held (the camera's main rises ~0.1 s into it): a later SET-/RES+ engage is a plain cruise
          self.main_long = self.main_from_off = False
      elif b_type in SPEED_BUTTONS:  # capnp enums vs ints
        held_dir = SPEED_BUTTONS[b_type]
        if not b.pressed:
          self.last_engage_button = b_type
          self._speed_released = True  # its short-press step lands on this frame
    self.speed_button_dir = held_dir
    if CS_SP.mainCruiseLong:
      self.main_long = True

  def _set_offset(self, freeway: bool, value: int) -> None:
    value = max(OFFSET_RANGE[0], min(OFFSET_RANGE[1], value))
    if value != self.offsets[freeway]:
      self.offsets[freeway] = value
      self.params.put(OFFSET_PARAMS[freeway], value)  # block=False: queued, card's loop does not wait for the disk

  def update(self, CS: car.CarState, CS_SP: structs.CarStateSP, enabled: bool, resolver, v_cruise_helper, is_metric: bool) -> None:
    """After VCruiseHelper.update_v_cruise / initialize_v_cruise: overrides its set speed while following. CS_SP: the car interface's carStateSP
    (mainCruiseLong). resolver: longitudinalPlanSP.speedLimit.resolver."""
    if not self.available:
      return
    self._buttons(CS, CS_SP)

    if not CS.cruiseState.available:
      self.follow = self.resume_follow = False
    if enabled and not self.enabled_prev:
      if self.resume_follow and self.last_engage_button in RESUME_BUTTONS:
        self.follow = True
      elif self.last_engage_button in PLAIN_BUTTONS:
        self.resume_follow = False
      self.applied_kph = None
    if enabled and not self.follow and not self.main_long_used and self.main_from_off and self.main_long:
      self.follow = self.resume_follow = self.main_long_used = True
      self.applied_kph = None
    if not enabled:
      if self.follow:
        self.resume_follow = True
      self.follow = False
    self.enabled_prev = enabled
    if not self.follow:
      self.low_offset = self.applied_class = None
      self.limit_class = "none"
      return

    # set speeds on VCruiseHelper's own grid (whole km/h, or IMPERIAL_INCREMENT steps per mph), so its long-press rounding moves whole units
    unit_kph = 1. if is_metric else IMPERIAL_INCREMENT
    low_max, cap = self.low_limit[is_metric]

    # the driver's RES+ / SET- since our last set speed: an offset change for the limit it was applied for
    if self.applied_kph is not None and self.speed_button_dir and not CS.gasPressed:
      delta_u = round((v_cruise_helper.v_cruise_kph - self.applied_kph) / unit_kph)
      if delta_u * self.speed_button_dir > 0:
        if self.applied_class == "low" and self.low_offset is not None:
          low_offset = max(OFFSET_RANGE[0], min(cap, self.low_offset + delta_u))
          if low_offset == self.low_offset:
            self.feedback = (self.feedback + 1) % 256
          self.low_offset = low_offset
        elif self.applied_class in ("street", "freeway"):
          freeway_applied = self.applied_class == "freeway"
          self._set_offset(freeway_applied, self.offsets[freeway_applied] + delta_u)

    limit_u = round(resolver.speedLimitLast * (CV.MS_TO_KPH if is_metric else CV.MS_TO_MPH)) if resolver.speedLimitLastValid else 0
    if limit_u <= 0:
      self.applied_kph = v_cruise_helper.v_cruise_kph  # no limit known: the set speed stays (the driver's buttons work as usual)
      self.applied_class = None
      return
    freeway = limit_u >= freeway_min(self.speed_limit_cfg, is_metric)
    on_low = limit_u <= low_max
    if not on_low:
      self.low_offset = None
    elif self.low_offset is None:
      self.low_offset = min(self.offsets[freeway], cap)

    limit_class = "low" if on_low else "freeway" if freeway else "street"
    target_u = limit_u + (self.low_offset if self.low_offset is not None else self.offsets[freeway])
    self.offset_in_use = target_u - limit_u
    self.applied_class = self.limit_class = limit_class

    target_kph = max(v_cruise_helper.v_cruise_min, min(V_CRUISE_MAX, round(target_u * unit_kph, 1)))
    v_cruise_helper.v_cruise_kph = v_cruise_helper.v_cruise_cluster_kph = target_kph
    self.applied_kph = target_kph

  def card_step(self, CS: car.CarState, CS_SP: structs.CarStateSP, enabled: bool, enabled_prev: bool, CS_prev, initial_cruise_speed: float,
                resolver, v_cruise_helper, is_metric: bool) -> None:
    """card's set-speed step: VCruiseHelper.update_v_cruise (+ initialize_v_cruise on the enable edge), then update()."""
    v_cruise_helper.update_v_cruise(CS, enabled, is_metric)
    if enabled and not enabled_prev:
      # Use CarState w/ buttons from the step selfdrived enables on
      v_cruise_helper.initialize_v_cruise(CS_prev, initial_cruise_speed, is_metric)
    self.update(CS, CS_SP, enabled, resolver, v_cruise_helper, is_metric)

  def publish(self, cs_sp) -> None:
    """Fill the card-owned carStateSP fields (custom.capnp CarStateSP)."""
    cs_sp.speedLimitFollow = self.follow
    cs_sp.speedLimitFollowOffset = float(self.offset_in_use)
    cs_sp.speedLimitFollowClass = self.limit_class
    cs_sp.speedLimitFollowFeedback = self.feedback


class SpeedLimitFollowAlert:
  """The planner's follow alert: when the follow starts, when its first limit arrives, when its offset changes, and again when the card drops
  a tap at the low-limit offset's range (feedback). None when the offset changes only because the limit went street <-> low (the low-limit
  cap), as on every residential street. The initial state is the card's, so a follow already running raises no alert."""
  def __init__(self, follow: bool = False, offset: int = 0, limit_class: str = "none", feedback: int = 0):
    self.follow, self.offset, self.limit_class, self.feedback = follow, offset, limit_class, feedback

  def update(self, cs_sp, enabled: bool) -> bool:
    """cs_sp: carStateSP as card published it; enabled: carControl.enabled. True: raise speedLimitFollowActive."""
    follow = cs_sp.speedLimitFollow and enabled
    offset = round(cs_sp.speedLimitFollowOffset)
    limit_class = str(cs_sp.speedLimitFollowClass) if follow else "none"
    feedback = cs_sp.speedLimitFollowFeedback
    offset_changed = offset != self.offset and {self.limit_class, limit_class} != {"street", "low"}
    first_limit = self.limit_class == "none" and limit_class != "none"
    alert = follow and (not self.follow or first_limit or offset_changed or feedback != self.feedback)
    self.follow, self.offset, self.limit_class, self.feedback = follow, offset, limit_class, feedback
    return alert
