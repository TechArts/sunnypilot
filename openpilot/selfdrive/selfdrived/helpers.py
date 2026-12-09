import math
from enum import StrEnum, auto

from openpilot.cereal import log, messaging
from opendbc.car.structs import car
from openpilot.common.realtime import DT_CTRL
from openpilot.selfdrive.locationd.helpers import Pose
from opendbc.car import ACCELERATION_DUE_TO_GRAVITY
from opendbc.car.lateral import ISO_LATERAL_ACCEL
from opendbc.car.interfaces import ACCEL_MIN, ACCEL_MAX

MIN_EXCESSIVE_ACTUATION_COUNT = int(0.25 / DT_CTRL)
MIN_ENGAGE_BUFFER = int(1 / DT_CTRL)


def ignition_off(panda_states) -> bool:
  return len(panda_states) > 0 and not any(ps.ignitionLine or ps.ignitionCan for ps in panda_states)


class ShutdownFaultFilter:
  """GV70 fork: at ignition off in Park the car's ECUs go to sleep (TCS.ACCEnable goes non-zero, messages stop), which reads as
  accFaulted / canError / canBusMissing. They come up to 0.1 s before the pandaStates that report the ignition off, so in Park these
  faults are held back for PARK_HOLD_FRAMES and dropped once every panda reports ignition off. Nothing is engaged in Park; a real fault
  shows after the hold and blocks engaging as before."""
  FAULTS = (log.OnroadEvent.EventName.accFaulted, log.OnroadEvent.EventName.canError, log.OnroadEvent.EventName.canBusMissing)
  PARK_HOLD_FRAMES = int(0.3 / DT_CTRL)

  def __init__(self):
    self.frames = 0  # consecutive frames in Park with one of FAULTS

  def update(self, events, gear_shifter, panda_states) -> None:
    present = [e for e in self.FAULTS if e in events.names]
    if gear_shifter != car.CarState.GearShifter.park or not present:
      self.frames = 0
      return
    self.frames += 1
    if self.frames <= self.PARK_HOLD_FRAMES or ignition_off(panda_states):
      for e in present:
        while e in events.names:  # add_from_msg can carry an event twice (car events and selfdrived's own canError)
          events.remove(e)


class ExcessiveActuationType(StrEnum):
  LONGITUDINAL = auto()
  LATERAL = auto()


class ExcessiveActuationCheck:
  def __init__(self):
    self._excessive_counter = 0
    self._long_engaged_counter = 0
    self._lat_engaged_counter = 0

  def update(self, sm: messaging.SubMaster, CS: car.CarState, calibrated_pose: Pose) -> ExcessiveActuationType | None:
    # CS.aEgo can be noisy to bumps in the road, transitioning from standstill, losing traction, etc.
    # longitudinal
    accel_calibrated = calibrated_pose.acceleration.x
    self._long_engaged_counter = self._long_engaged_counter + 1 if sm['carControl'].longActive else 0
    excessive_long_actuation = self._long_engaged_counter > MIN_ENGAGE_BUFFER and (accel_calibrated > ACCEL_MAX * 2 or accel_calibrated < ACCEL_MIN * 2)

    # lateral
    yaw_rate = calibrated_pose.angular_velocity.yaw
    roll = sm['vehicleParameters'].roll
    roll_compensated_lateral_accel = (CS.vEgo * yaw_rate) - (math.sin(roll) * ACCELERATION_DUE_TO_GRAVITY)

    # A loose mount can give a false yaw rate, so the steering angle must agree. Both need a valid paramsd roll and angle offset
    steering_lateral_accel = (CS.vEgo ** 2 * sm['controlsState'].curvature) - (math.sin(roll) * ACCELERATION_DUE_TO_GRAVITY)
    steering_agrees = roll_compensated_lateral_accel * steering_lateral_accel > 0 and abs(steering_lateral_accel) > ISO_LATERAL_ACCEL

    # Prevent false positives after overriding
    excessive_lat_actuation = False
    self._lat_engaged_counter = self._lat_engaged_counter + 1 if sm['carControl'].latActive and not CS.steeringPressed and sm['vehicleParameters'].valid else 0
    if self._lat_engaged_counter > MIN_ENGAGE_BUFFER:
      if abs(roll_compensated_lateral_accel) > ISO_LATERAL_ACCEL * 2 and steering_agrees:
        excessive_lat_actuation = True

    # deviceMotion acceleration can be noisy due to bad mounting or aliased deviceMotion measurements
    device_motion_valid = abs(CS.aEgo - accel_calibrated) < 2
    self._excessive_counter = self._excessive_counter + 1 if device_motion_valid and (excessive_long_actuation or excessive_lat_actuation) else 0

    excessive_type = None
    if self._excessive_counter > MIN_EXCESSIVE_ACTUATION_COUNT:
      if excessive_long_actuation:
        excessive_type = ExcessiveActuationType.LONGITUDINAL
      else:
        excessive_type = ExcessiveActuationType.LATERAL

    return excessive_type
