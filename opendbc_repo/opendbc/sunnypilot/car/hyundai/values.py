"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

from enum import IntFlag


class HyundaiSafetyFlagsSP:
  DEFAULT = 0
  ESCC = 1
  LONG_MAIN_CRUISE_TOGGLEABLE = 2
  HAS_LDA_BUTTON = 4
  NON_SCC = 8
  CCNC = 16
  MAIN_BUTTON_ENGAGE = 32  # the camera's main state engages openpilot longitudinal (CCNC LFA_ALT camera-SCC long only)
  CANFD_LFA_ALT_STEER = 64
  CANFD_ANGLE_STEERING = 128
  CAMERA_HANDBACK = 256  # GV70 LFA_ALT: the camera's lane-keeping nudge passes while openpilot is not steering (a reserved bit)
  ADAS_DRV_ECU_INTERCEPTOR = 512  # upstream uses 32; moved off the GV70 bits


# Angle steering vehicle model IDs — encoded in safety_param_sp bits [11:14]. Bit 15 stays unused: CarParamsSP.safetyParam is Int16.
# Must stay in sync with the C enum in hyundai_canfd_angle_models.h.
ANGLE_MODEL_SHIFT = 11
ANGLE_MODEL_MASK = 0xF


class HyundaiAngleSteeringModel:
  BASELINE = 0                    # fallback: uses KIA_SPORTAGE_HEV_2026 (most conservative)
  KIA_SPORTAGE_HEV_2026 = 1      # baseline vehicle
  HYUNDAI_IONIQ_5_PE = 2
  KIA_EV6_2025 = 3
  KIA_EV9 = 4
  GENESIS_GV80_2025 = 5
  HYUNDAI_SANTA_FE_HEV_5TH = 6
  HYUNDAI_IONIQ_9 = 7
  KIA_SORENTO_HEV_4TH_LFA2 = 8
  GENESIS_GV70_E_2ND_GEN = 9
  HYUNDAI_AZERA_HEV_7TH = 10
  GENESIS_GV70_2ND_GEN = 11


# Mapping from CAR platform name → angle steering model ID.
# Platforms not in this map will use BASELINE (0) on the panda.
ANGLE_STEERING_MODEL_BY_CAR: dict[str, int] = {
  "KIA_SPORTAGE_2026":                  HyundaiAngleSteeringModel.KIA_SPORTAGE_HEV_2026,
  "KIA_SPORTAGE_HEV_2026":              HyundaiAngleSteeringModel.KIA_SPORTAGE_HEV_2026,
  "HYUNDAI_IONIQ_5_PE":                 HyundaiAngleSteeringModel.HYUNDAI_IONIQ_5_PE,
  "KIA_EV6_2025":                       HyundaiAngleSteeringModel.KIA_EV6_2025,
  "KIA_EV9":                            HyundaiAngleSteeringModel.KIA_EV9,
  "GENESIS_GV80_2025":                  HyundaiAngleSteeringModel.GENESIS_GV80_2025,
  "HYUNDAI_SANTA_FE_HEV_5TH_GEN":      HyundaiAngleSteeringModel.HYUNDAI_SANTA_FE_HEV_5TH,
  "HYUNDAI_IONIQ_9":                    HyundaiAngleSteeringModel.HYUNDAI_IONIQ_9,
  "KIA_SORENTO_HEV_4TH_GEN_LFA2":      HyundaiAngleSteeringModel.KIA_SORENTO_HEV_4TH_LFA2,
  "GENESIS_GV70_ELECTRIFIED_2ND_GEN":   HyundaiAngleSteeringModel.GENESIS_GV70_E_2ND_GEN,
  "HYUNDAI_AZERA_HEV_7TH_GEN":         HyundaiAngleSteeringModel.HYUNDAI_AZERA_HEV_7TH,
  "GENESIS_GV70_2ND_GEN":               HyundaiAngleSteeringModel.GENESIS_GV70_2ND_GEN,
}


def encode_angle_model_id(model_id: int) -> int:
  """Encode an angle steering model ID into the safety_param_sp bit field."""
  return (model_id & ANGLE_MODEL_MASK) << ANGLE_MODEL_SHIFT


class HyundaiFlagsSP(IntFlag):
  """
    Flags for Hyundai specific quirks within sunnypilot.
  """
  ENHANCED_SCC = 1
  HAS_LFA_BUTTON = 2  # Deprecated in favor of HyundaiFlags.HAS_LDA_BUTTON
  LONGITUDINAL_MAIN_CRUISE_TOGGLEABLE = 2 ** 2
  ENABLE_RADAR_TRACKS_DEPRECATED = 2 ** 3
  LONG_TUNING_DYNAMIC = 2 ** 4
  LONG_TUNING_PREDICTIVE = 2 ** 5
  NON_SCC = 2 ** 6
  NON_SCC_RADAR_FCA = 2 ** 7  # most with FCA come from the camera
  NON_SCC_NO_FCA = 2 ** 8  # not all have FCA
  SPEED_LIMIT_AVAILABLE = 2 ** 9  # platforms with speed limit data available
  HAS_LKAS12 = 2 ** 10
  CCNC = 2 ** 11
  CANFD_LFA_ALT_STEER = 2 ** 13  # angle steering straight to the MDPS on LFA_ALT, no ADAS ECU in between
  CANFD_ANGLE_STEERING = 2 ** 14
  STEER_FEEL_HALFWAY = 2 ** 15  # GV70 LFA_ALT: steering gain halfway between the generic curve and the stock camera's
  STEER_FEEL_STOCK = 2 ** 16  # GV70 LFA_ALT: steering gain follows the stock camera's curve
  STEER_FEEL_ALL_SPEEDS = 2 ** 17  # GV70 LFA_ALT: apply the steer feel curve at every speed, not only above 6 m/s
  CURVE_HOLD = 2 ** 18  # GV70 LFA_ALT: curve-aware takeover (along-turn torque is not a grab) and a gain floor in curves
  # GV70 with openpilot long: the planner may enter stopping while still rolling, so the controller keeps braking until standstill
  SOFT_STOP = 2 ** 19
  ADAS_ECU_INTERCEPTOR = 2 ** 20  # upstream uses 2 ** 15; moved off the GV70 bits
  ALT_ROUTING = 2 ** 21  # upstream uses 2 ** 16
