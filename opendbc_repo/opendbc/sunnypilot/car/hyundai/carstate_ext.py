"""
Copyright (c) 2021-, Haibin Wen, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""

import copy
from enum import StrEnum

from opendbc.car import Bus, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.can.parser import CANParser
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.values import HyundaiFlags, CAR, DBC
from opendbc.sunnypilot.car.hyundai.adas_drv_interceptor import AdasDrvInterceptorCarState, OffsetCANParser
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP, HyundaiSafetyFlagsSP


CAMERA_STALE_FRAMES = 30  # 0.3 s of CarState updates: strictly inside the panda's 0.5 s (HYUNDAI_CANFD_HB_LKA_STALE_US / _HOLD_US)
NAV_SPEED_UNIT_MPH = 2  # HU_Navi_ISLW_PE Navi_ISLW_SpdUnit: only 2 = mph (US car) is observed; every other unit is invalid until seen
NAV_STALE_FRAMES = 300  # 3 s of CarState updates: the head unit's send rate is not measured, so be lenient (the limit only drives a map-source fallback)
NAV_SPEED_NONE = (0, 255)  # Navi_ISLW_SpdLimit sentinels: no limit
CAMERA_SIGN_STOP = 8  # CCNC_0x162 SIGNS: the camera sees a stop sign ahead (on 41-73 m before the stop, ~4-9 s)
SWRC_STALE_FRAMES = 50  # 0.5 s of CarState updates: SWRC_01 arrives at ~5 Hz and on every change, so 0.5 s is > 2 periods
CUSTOM_BUTTON_PRESSED = 1  # SWRC_01 Audio_CustomSw3Sta while the programmable wheel button is held (only 0 and 1 seen)
ISLA_SIGN_SCHOOL_CROSSING = 1  # FR_CMR_02_100ms ISLA_AddtnlSign "School Crossing" (1.5 % of moving time; ISLA_SchoolZone never set)
ISLA_SIGN_CURVES = (26, 27, 28)  # ISLA_AddtnlSign "Right Curve", "Left Curve", "Winding Road": a curve warning sign, whose plaque is an advisory


def ccnc_lfa_steering(CP, CP_SP) -> bool:
  """A CCNC car whose camera steers through LFA (no ADAS ECU taking LKAS): the GV70 path of the CCNC messages."""
  return bool(CP_SP.flags & HyundaiFlagsSP.CCNC and not CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG)


def ccnc_hud_enabled(CP, CP_SP) -> bool:
  """The CCNC dash messages are openpilot's: the GV70 path (ccnc_lfa_steering), or an LKA-steer CCNC car behind the ADAS ECU interceptor.
  Upstream keeps this in ccnc.py; it lives here because ccnc.py imports this module."""
  if ccnc_lfa_steering(CP, CP_SP):
    return True
  return bool(CP_SP.flags & HyundaiFlagsSP.CCNC and CP_SP.flags & HyundaiFlagsSP.ADAS_ECU_INTERCEPTOR)


class CarStateExt(AdasDrvInterceptorCarState):
  cruise_btns_msg_canfd: str

  def __init__(self, CP, CP_SP):
    AdasDrvInterceptorCarState.__init__(self, CP_SP)
    self.CP = CP
    self.CP_SP = CP_SP

    self.aBasis = 0.0
    self.msg_161 = {}
    self.msg_162 = {}
    self.msg_1b5 = {}  # the camera's lane positions (FR_CMR_03_50ms): the dash's lane lines move with them during a lane change
    self.mdps = {}
    self.cruise_buttons_msg = {}
    self.lfa_alt = {}
    self.cam_lfa_icon = None  # the camera's own LFA_ICON (0x161) and LKA_SysIndReq (0x12A), None unless fresh (CAMERA_HANDBACK lane-keeping window)
    self.cam_lka_ind = None
    self.speed_limiter_request = False  # the engine's speed limiter (EMS_01_10ms ENG_SldSwSta / ENG_SldFuncSta not 0), False while stale
    self.speed_limiter_on = False
    self._camera_seen: dict[str, tuple[int, int]] = {}  # message -> (receive time, updates since it last changed)

  @property
  def ccnc_lfa_steering(self) -> bool:
    return ccnc_lfa_steering(self.CP, self.CP_SP)

  def _fresh(self, name: str, ts_nanos: int, new_only: bool = False, stale_frames: int = CAMERA_STALE_FRAMES) -> bool:
    """True while a message keeps arriving: its receive time moved within the last stale_frames updates (never received: False). For the
    camera's 0x161 / 0x12A the panda lets the lane-keeping window expire after 0.5 s, so ours must be over strictly before. new_only: True only
    in the update where the message arrived (an event, for a signal whose hold LkaWindow counts itself: a cached value must not restart that hold)."""
    last_ts, age = self._camera_seen.get(name, (0, stale_frames + 1))
    age = 0 if ts_nanos != last_ts else min(age + 1, stale_frames + 1)
    self._camera_seen[name] = (ts_nanos, age)
    return ts_nanos != 0 and (age == 0 if new_only else age <= stale_frames)

  def _fresh_msg(self, bus, name: str, ts_sig: str, new_only: bool = False, stale_frames: int = CAMERA_STALE_FRAMES) -> dict | None:
    """bus.vl[name] while the message keeps arriving (_fresh), else None."""
    msg = bus.vl[name]  # first: ts_nanos has no entry until vl registers the message
    return msg if self._fresh(name, bus.ts_nanos[name][ts_sig], new_only, stale_frames) else None

  def update_nav_speed_limit(self, cp) -> float:
    """The head unit's navigation speed limit in m/s while HU_Navi_ISLW_PE keeps arriving (0 = none, stale, a unit other than mph, or 0/255)."""
    if not self.ccnc_lfa_steering:
      return 0.0
    msg = self._fresh_msg(cp, "HU_Navi_ISLW_PE", "Navi_ISLW_SpdLimit", stale_frames=NAV_STALE_FRAMES)
    if msg is None or msg["Navi_ISLW_SpdLimit"] in NAV_SPEED_NONE or msg["Navi_ISLW_SpdUnit"] != NAV_SPEED_UNIT_MPH:
      return 0.0
    return msg["Navi_ISLW_SpdLimit"] * CV.MPH_TO_MS

  def update_speed_limiter(self, cp) -> tuple[bool, bool]:
    """The engine's speed limiter (Manual Speed Limit Assist), which a long MAIN starts on the car side (ccnc.py LongMain): (request, on) from
    EMS_01_10ms ENG_SldSwSta / ENG_SldFuncSta not 0; both False while the message is stale or never received."""
    ems = self._fresh_msg(cp, "EMS_01_10ms", "COUNTER")
    return (False, False) if ems is None else (ems["ENG_SldSwSta"] != 0, ems["ENG_SldFuncSta"] != 0)

  def update_custom_button(self, cp) -> bool:
    """The programmable steering-wheel button (SWRC_01 Audio_CustomSw3Sta) is held, while SWRC_01 keeps arriving (stale: released, so a lost
    message can never look like a long press)."""
    if not self.ccnc_lfa_steering:
      return False
    swrc = self._fresh_msg(cp, "SWRC_01_200ms", "Audio_CustomSw3Sta", stale_frames=SWRC_STALE_FRAMES)
    return swrc is not None and swrc["Audio_CustomSw3Sta"] == CUSTOM_BUTTON_PRESSED

  def update_addtnl_sign(self, cp, cp_cam) -> int:
    """The camera's additional traffic sign (FR_CMR_02_100ms ISLA_AddtnlSign) while the message keeps arriving, else 0: a "School Crossing"
    and a curve warning sign are inputs of the speed-limit vote (openpilot speed_limit/vote.py)."""
    if not (self.CP_SP.flags & HyundaiFlagsSP.SPEED_LIMIT_AVAILABLE and self.CP_SP.flags & HyundaiFlagsSP.CCNC):
      return 0
    sign = self._fresh_msg(cp if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG else cp_cam, "FR_CMR_02_100ms", "ISLA_AddtnlSign")
    return 0 if sign is None else int(sign["ISLA_AddtnlSign"])

  def update_speed_limit(self, cp, cp_cam) -> float:
    speed_limit = 0

    if self.CP.flags & HyundaiFlags.CANFD:
      if self.CP_SP.flags & HyundaiFlagsSP.SPEED_LIMIT_AVAILABLE:
        bus = cp if self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG else cp_cam
        speed_limit = bus.vl["FR_CMR_02_100ms"]["ISLW_SpdCluMainDis"]
    else:
      nav, cam = 0, 0
      if self.CP_SP.flags & HyundaiFlagsSP.SPEED_LIMIT_AVAILABLE:
        nav = cp.vl["Navi_HU"]["SpeedLim_Nav_Clu"]
      if self.CP_SP.flags & HyundaiFlagsSP.HAS_LKAS12:
        cam = cp_cam.vl["LKAS12"]["CF_Lkas_TsrSpeed_Display_Clu"]

      speed_limit = cam if cam not in (0, 255) else nav

    if speed_limit in (0, 255):
      speed_limit = 0

    return speed_limit

  def update_ext(self, ret: structs.CarState, ret_sp: structs.CarStateSP, can_parsers: dict[StrEnum, CANParser], speed_conv: float) -> None:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    self.aBasis = cp.vl["TCS13"]["aBasis"]

    if self.CP_SP.flags & HyundaiFlagsSP.NON_SCC:
      cruise_msg = "LABEL11" if self.CP.flags & HyundaiFlags.EV else \
                   "E_CRUISE_CONTROL" if self.CP.flags & HyundaiFlags.HYBRID else \
                   "EMS16"
      cruise_available_sig = "CC_React" if self.CP.flags & HyundaiFlags.EV else "CRUISE_LAMP_M"
      cruise_enabled_sig = "CC_ACT" if self.CP.flags & HyundaiFlags.EV else "CRUISE_LAMP_S"
      cruise_speed_msg = "E_EMS11" if self.CP.flags & HyundaiFlags.EV else \
                         "ELECT_GEAR" if self.CP.flags & HyundaiFlags.HYBRID else \
                         "EMS_H12" if self.CP.carFingerprint == CAR.HYUNDAI_VENUE_2021_NON_SCC else \
                         "LVR12"
      cruise_speed_sig = "Cruise_Limit_Target" if self.CP.flags & HyundaiFlags.EV else \
                         "SLC_SET_SPEED" if self.CP.flags & HyundaiFlags.HYBRID else \
                         "SLD_VS" if self.CP.carFingerprint == CAR.HYUNDAI_VENUE_2021_NON_SCC else \
                         "CF_Lvr_CruiseSet"
      ret.cruiseState.available = cp.vl[cruise_msg][cruise_available_sig] != 0
      ret.cruiseState.enabled = cp.vl[cruise_msg][cruise_enabled_sig] != 0
      ret.cruiseState.speed = cp.vl[cruise_speed_msg][cruise_speed_sig] * speed_conv
      ret.cruiseState.standstill = False
      ret.cruiseState.nonAdaptive = False

      if not self.CP_SP.flags & HyundaiFlagsSP.NON_SCC_NO_FCA:
        cp_cruise = cp if self.CP_SP.flags & HyundaiFlagsSP.NON_SCC_RADAR_FCA else cp_cam

        aeb_src = "FCA11"
        aeb_warning = cp_cruise.vl[aeb_src]["CF_VSM_Warn"] != 0
        aeb_braking = cp_cruise.vl[aeb_src]["CF_VSM_DecCmdAct"] != 0 or cp_cruise.vl[aeb_src]["FCA_CmdAct"] != 0
        ret.stockFcw = aeb_warning and not aeb_braking
        ret.stockAeb = aeb_warning and aeb_braking

    ret_sp.speedLimit = self.update_speed_limit(cp, cp_cam) * speed_conv

  def update_canfd_ext(self, ret: structs.CarState, ret_sp: structs.CarStateSP, can_parsers: dict[StrEnum, CANParser],
                       speed_factor: float) -> None:
    cp = can_parsers[Bus.pt]
    cp_cam = can_parsers[Bus.cam]

    self.aBasis = cp.vl["TCS"]["aBasis"]

    if self.ccnc_lfa_steering:
      self.msg_161 = copy.copy(cp_cam.vl["CCNC_0x161"])
      self.msg_162 = copy.copy(cp_cam.vl["CCNC_0x162"])
      msg_1b5 = self._fresh_msg(cp_cam, "FR_CMR_03_50ms", "FR_CMR_AlvCnt3Val")
      self.msg_1b5 = copy.copy(msg_1b5) if msg_1b5 is not None else {}  # stale or never sent: the dash keeps the camera's positions
      # never copy before the real MDPS has arrived: the copy is re-sent to the camera, which must not get default values
      if cp.ts_nanos["MDPS"]["COUNTER"]:
        self.mdps = copy.copy(cp.vl["MDPS"])
      self.cruise_info = copy.copy(cp_cam.vl["SCC_CONTROL"])
      # reading a message adds it to the parser, and one the car doesn't send is never valid
      if not self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS:
        self.cruise_buttons_msg = copy.copy(cp.vl["CRUISE_BUTTONS"])
      self.speed_limiter_request, self.speed_limiter_on = self.update_speed_limiter(cp)
      if self.CP_SP.flags & HyundaiFlagsSP.CANFD_LFA_ALT_STEER:
        self.lfa_alt = copy.copy(cp_cam.vl["LFA_ALT"])
        if self.CP_SP.safetyParam & HyundaiSafetyFlagsSP.CAMERA_HANDBACK:
          # the camera's lane-keeping signals, also while the panda blocks its 0xCB: LFA_ICON (0x161) and LKA_SysIndReq (0x12A, 3 = lane departure).
          # The parser keeps the last value of a message that stopped: a signal is only passed on while its message is fresh (see _fresh)
          lka = self._fresh_msg(cp_cam, "LFA", "COUNTER", new_only=True)
          self.cam_lka_ind = lka["LKA_SysIndReq"] if lka is not None else None
          self.cam_lfa_icon = self.msg_161["LFA_ICON"] if self._fresh("CCNC_0x161", cp_cam.ts_nanos["CCNC_0x161"]["COUNTER"]) else None
    elif ccnc_hud_enabled(self.CP, self.CP_SP):
      # LKA-steer CCNC car behind the ADAS ECU interceptor: the dash frames come from the ADAS ECU's bus
      cp_hud = can_parsers[Bus.adas]
      self.msg_161 = copy.copy(cp_hud.vl["CCNC_0x161"])
      self.msg_162 = copy.copy(cp_hud.vl["CCNC_0x162"])

    if self.adas_drv_interceptor:
      self.update_adas_drv_interceptor(self.CP, self.CP_SP, can_parsers)

    if self.CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS and self.CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG:
      self.cruise_buttons_msg = copy.copy(cp.vl[self.cruise_btns_msg_canfd])

    ret_sp.speedLimit = self.update_speed_limit(cp, cp_cam) * speed_factor

    # the camera's traffic-sign flag, only while 0x162 keeps arriving (the parser keeps the last value of a stopped message)
    ret_sp.cameraStopSign = bool(self.ccnc_lfa_steering and
                                 self._fresh("CCNC_0x162", cp_cam.ts_nanos["CCNC_0x162"]["COUNTER"]) and
                                 self.msg_162["SIGNS"] == CAMERA_SIGN_STOP)
    ret_sp.navSpeedLimit = self.update_nav_speed_limit(cp)
    ret_sp.customButton = self.update_custom_button(cp)
    addtnl_sign = self.update_addtnl_sign(cp, cp_cam)
    ret_sp.speedLimitSchoolSign = addtnl_sign == ISLA_SIGN_SCHOOL_CROSSING
    ret_sp.speedLimitCurveSign = addtnl_sign in ISLA_SIGN_CURVES
    # GV70 CCNC: a long MAIN is its own bit, held until the release; a short MAIN is a ~0.11 s ADAPTIVE_CRUISE_MAIN_BTN pulse
    ret_sp.mainCruiseLong = bool(self.cruise_buttons_msg.get("NORMAL_CRUISE_MAIN_BTN", 0))

  @staticmethod
  def get_parser(CP: structs.CarParams, CP_SP: structs.CarParamsSP) -> dict[StrEnum, CANParser]:
    messages = {}

    if CP_SP.flags & HyundaiFlagsSP.ADAS_ECU_INTERCEPTOR:
      ccnc = CP_SP.flags & HyundaiFlagsSP.CCNC
      hud_msgs = ["CCNC_0x161", "CCNC_0x162"] if ccnc else ["LFAHDA_CLUSTER", "ADRV_0x1ea"]
      if not ccnc and CP.openpilotLongitudinalControl:
        hud_msgs.append("SCC_CONTROL")
      adas_msgs = [(msg, float('nan')) for msg in ["LFA", *hud_msgs]]
      alt_msgs = [(msg, float('nan')) for msg in ["LFA", *([] if ccnc else ["ADRV_0x1ea"])]]
      if CP_SP.flags & HyundaiFlagsSP.ALT_ROUTING:
        messages[Bus.adas] = OffsetCANParser(DBC[CP.carFingerprint][Bus.pt], adas_msgs, CanBus(CP).ECAN)
      else:
        messages[Bus.adas] = CANParser(DBC[CP.carFingerprint][Bus.pt], adas_msgs, CanBus(CP).ACAN)
      messages[Bus.alt] = CANParser(DBC[CP.carFingerprint][Bus.pt], alt_msgs, CanBus(CP).ECAN)

    return messages
