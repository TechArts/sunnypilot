"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.
"""
from collections.abc import Callable

import numpy as np
from opendbc.can import CANPacker
from opendbc.car import DT_CTRL, structs
from opendbc.car.common.conversions import Conversions as CV
from opendbc.car.common.filter_simple import FirstOrderFilter
from opendbc.car.crc import CRC8J1850, mk_crc8_fun
from opendbc.car.hyundai.carstate import MAIN_PAIR_FRAMES
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.takeover import TakeoverFilter
from opendbc.car.hyundai.values import HyundaiFlags, Buttons
from opendbc.sunnypilot.car.hyundai.carstate_ext import ccnc_hud_enabled, ccnc_lfa_steering
from opendbc.sunnypilot.car.hyundai.lead_data_ext import LeadData, lead_state
from opendbc.sunnypilot.car.hyundai.lfa_alt import mdps_aci_lv2_for_camera
from opendbc.sunnypilot.car.hyundai.mads import MadsDataSP
from opendbc.sunnypilot.car.hyundai.values import HyundaiFlagsSP, HyundaiSafetyFlagsSP

cruise_buttons_checksum = mk_crc8_fun(CRC8J1850, init_crc=0x97, xor_out=0x97)  # mk_crc8_fun xors init with xor_out: register starts at 0

CANCEL_BUTTON_DELAY_FRAMES = 10  # 100 ms
MAIN_PRESS_FRAMES = 12  # 120 ms: the short MAIN pulse (not carstate's MAIN_PAIR_FRAMES engage window)
LONG_MAIN_LIMITER_WAIT_FRAMES = 15  # 150 ms: the engine's limiter shows 50 ms after a long MAIN; none by then: no limiter comes
LONG_MAIN_TIMEOUT_FRAMES = MAIN_PAIR_FRAMES - 15  # 350 ms: the camera's main must still rise inside the main-press engage window (carstate, panda)
LONG_MAIN_SHOW_FRAMES = 20  # after the camera's short MAIN starts, the car is shown main on until the camera's own main rises, at most this long
LONG_MAIN_LIMITER_OFF_FRAMES = 2  # 20 ms: a short MAIN 6 ms after the limiter's first off frame was dropped, 10-19 ms after worked
LONG_MAIN_RETRY_FRAMES = 18  # camera's main still off this long after the short MAIN (it answered in 14-43 ms over 35 presses): one more
LONG_MAIN_RETRY_LAST_FRAME = MAIN_PAIR_FRAMES - 10  # no retry starting later: the camera's main must still rise inside the main-press engage window
OVERRIDE_BLINK_FRAMES = 100
OVERRIDE_BLINK_ON_FRAMES = 60
ALERTS_2_TAKE_A_BREAK = 5  # "Consider taking a break"
BREAK_CHIME_TAIL_FRAMES = 4000  # 40 s: its chime outlasts the text by about 30 s, with ALERTS_2 already 0
STOP_DISTANCE_BP = [0.0, 5.0]  # m/s
STOP_DISTANCE_V = [3.5, 6.0]  # m
T_FOLLOW = {1: 1.25, 2: 1.45, 3: 1.75}  # s
TARGET_DISTANCE_MAX = 204.6  # m
LEAD_FILTER_RC = 0.5  # s
LANE_CHANGE_SPEED_MIN = 8.9408  # m/s (20 mph): below it openpilot does not change lanes, so the lane-change icons stay hidden

# CCNC_0x161 value tables (hyundai_canfd.dbc VAL_ 353)
LANELINE_GRAY, LANELINE_HIDDEN, LANELINE_WHITE, LANELINE_ORANGE, LANELINE_GREEN = 0, 1, 2, 4, 6
LCA_HIDDEN, LCA_GRAY, LCA_GREEN, LCA_WHITE = 0, 1, 2, 4
LCA_ARROW_SHOWN = 2  # the value the pre-port build sent (verified lane-change arrow on the car); the table lists 1 = VISIBLE
LANE_POSITION_CENTRE = 15  # LANELINE_*_POSITION: 0..30 across the lane picture, 15 + 15 = centred
# steering angle / 4.5 (-15..15, + = left) -> LANELINE_CURVATURE. The dash reads the 5 raw bits as sign-magnitude: 0 straight, 1..15 left,
# 16..30 right, larger = sharper. The DBC declares the field two's complement with offset 15 (5@1- (1,15)), so the physical values here are
# whatever packs to those bits: 16..30 for left, then 31, 0..13 for right. Read through the DBC the right side looks reversed and out of range.
LANELINE_CURVATURE = {i: (31 if i == -1 else 13 - abs(i + 15)) if i < 0 else 15 + i for i in range(-15, 16)}
# ALERTS_3 7..10: the "Distance 1".."Distance 4" pop-up. The camera shows its own 4-level gap (4 -> 3 -> 2 -> 1 -> 4 on each distance press, on
# engage); with openpilot long the pop-up is openpilot's personality (leadDistanceBars 1..3), the same level as the DISTANCE icon.
ALERTS_3_DISTANCE_1, ALERTS_3_DISTANCE_4 = 7, 10
ADAS_DRV_ALERTS_2_KEEP = (7, 8, 9, 10, 14, 21)


def drop_adas_drv_cruise_alerts(values: dict) -> None:
  if values["ALERTS_2"] not in ADAS_DRV_ALERTS_2_KEEP and values["ALERTS_2"]:
    values["ALERTS_2"] = 0
    values["SOUNDS_2"] = 0
  if values["ALERTS_3"] or values["ALERTS_4"] or values["ALERTS_5"]:
    values.update({"ALERTS_3": 0, "ALERTS_4": 0, "ALERTS_5": 0, "SOUNDS_3": 0, "SOUNDS_4": 0})


def lane_line_positions(msg_1b5) -> tuple[int, int]:
  """The dash lane-line positions (left, right, summing to 30) from the camera's lane distances (FR_CMR_03_50ms): the lines slide across the
  picture while the car crosses a lane. Taken over from the pre-port build (royjr ccnc-port)."""
  left_raw, right_raw = msg_1b5["Info_LftLnPosVal"], msg_1b5["Info_RtLnPosVal"]
  scale_per_m = LANE_POSITION_CENTRE / 1.7
  left = abs(int(round(LANE_POSITION_CENTRE + (left_raw - 1.7) * scale_per_m)))
  right = abs(int(round(LANE_POSITION_CENTRE + (right_raw - 1.7) * scale_per_m)))
  if msg_1b5["Info_LftLnQualSta"] not in (2, 3):
    left = 0
  if msg_1b5["Info_RtLnQualSta"] not in (2, 3):
    right = 0
  if left_raw == -2.0248375:
    left = 30 - right
  if right_raw == 2.0248375:
    right = 30 - left
  if left_raw == right_raw == 0:
    left = right = LANE_POSITION_CENTRE
  elif left_raw == 0:
    left = 30 - right
  elif right_raw == 0:
    right = 30 - left
  left, right = (min(max(v, 0), 30) for v in (left, right))  # a lane over ~3.4 m away, or a "30 - other" branch, must stay inside the picture
  total = left + right
  if total == 0:
    return LANE_POSITION_CENTRE, LANE_POSITION_CENTRE
  left = round(left / total * 30)
  return left, 30 - left


def lateral_dash(lat_active, hud_control, out, msg_1b5, cc) -> dict:
  """The 0x161 lateral fields while openpilot steers (lat_active) or pauses (grey wheel). Steering: one green wheel and the green centre line;
  lane lines white as on the stock car, orange on a lane departure. A lane change (openpilot's, cc.left/rightBlinker): both lines green and
  sliding across the picture with the camera's lane positions, that side's lane-change icon green with its arrow. Lane-change icons otherwise
  white at >= 20 mph, hidden below; grey when the blind-spot sensor sees a car on that side. LKA icon hidden (the wheel says it all)."""
  # controlsd sets cc.left/rightBlinker only while openpilot's laneChangeState is not off, so a driver's blinker with Auto Lane Change off,
  # below 20 mph or without lateral control shows no lane change
  change_left, change_right = lat_active and cc.leftBlinker, lat_active and cc.rightBlinker
  lane_change = change_left or change_right
  icons_shown = lat_active and (out.vEgo >= LANE_CHANGE_SPEED_MIN or lane_change)

  def line(visible, depart):
    if not visible:
      return LANELINE_HIDDEN
    return LANELINE_ORANGE if depart else LANELINE_GREEN if lane_change else LANELINE_WHITE

  def lca(side_change, side_blindspot):
    if not icons_shown:
      return LCA_HIDDEN
    return LCA_GRAY if side_blindspot else LCA_GREEN if side_change else LCA_WHITE

  values = {
    "LFA_ICON": 2 if lat_active else 1,
    "LKA_ICON": 0,
    "CENTERLINE": 1 if lat_active else 0,
    "LANELINE_LEFT": line(hud_control.leftLaneVisible, hud_control.leftLaneDepart),
    "LANELINE_RIGHT": line(hud_control.rightLaneVisible, hud_control.rightLaneDepart),
    "LANELINE_CURVATURE": (LANELINE_CURVATURE[max(-15, min(int(out.steeringAngleDeg / 4.5), 15))]
                           if lat_active and not lane_change else LANE_POSITION_CENTRE),
    "LCA_LEFT_ICON": lca(change_left, out.leftBlindspot),
    "LCA_RIGHT_ICON": lca(change_right, out.rightBlindspot),
    "LCA_LEFT_ARROW": LCA_ARROW_SHOWN if change_left else 0,
    "LCA_RIGHT_ARROW": LCA_ARROW_SHOWN if change_right else 0,
  }
  if lane_change and msg_1b5:
    values["LANELINE_LEFT_POSITION"], values["LANELINE_RIGHT_POSITION"] = lane_line_positions(msg_1b5)
  return values

# ALERTS_2 values that are collision / emergency alerts in the CCNC_0x161 value table
CCNC_COLLISION_ALERTS_2 = (7, 8, 9, 14, 21)
ALERTS_5_LEAD_DEPARTING = 11  # "Leading vehicle is driving away": the camera's Leading Vehicle Departure Alert (and our cluster cue)
SOUNDS_2_SINGLE_CHIME = 2
# cluster text/chime pairs for the red/green-light cues: (alert field, text, sound field, chime)
CCNC_CLUSTER_ALERTS = {
  "red": ("ALERTS_3", 18, "SOUNDS_3", 5),     # "Check surroundings" + single chime
  "green": ("ALERTS_5", ALERTS_5_LEAD_DEPARTING, "SOUNDS_2", SOUNDS_2_SINGLE_CHIME),   # "Leading vehicle is driving away" + single chime
}


def camera_frame(msg_161, enabled, long_enabled):
  """The camera's frame msg_161 less its lead-departure alert, which does not know openpilot drives the speed (it comes ~3 s into openpilot's
  own launch): what our 0x161 starts from and our cue yields to (cluster_cue), so any other stock warning wins. A convenience alert, not a
  fault: hidden only while openpilot long is engaged. It sets no sound at onset; a single chime with it (SOUNDS_2 2) is muted too, unless a
  collision / emergency alert (ALERTS_1, ALERTS_2) owns it. Any other SOUNDS_2 is not its own: kept."""
  if not (long_enabled and enabled and msg_161["ALERTS_5"] == ALERTS_5_LEAD_DEPARTING):
    return msg_161
  muted = (msg_161["SOUNDS_2"] == SOUNDS_2_SINGLE_CHIME and msg_161["ALERTS_1"] == 0 and
           msg_161["ALERTS_2"] in (0, ALERTS_2_TAKE_A_BREAK))
  return dict(msg_161, ALERTS_5=0, SOUNDS_2=0 if muted else msg_161["SOUNDS_2"])


def cluster_cue(stock_161, cluster_alert):
  """The red/green-light cue this frame's 0x161 shows and its 0x162 vibrates for, or None. Decided once, on camera_frame: skipped if its
  ALERTS_1 is set, a collision ALERTS_2 is showing, or the target text/chime field is in use."""
  if cluster_alert not in CCNC_CLUSTER_ALERTS or stock_161["ALERTS_1"] != 0 or stock_161["ALERTS_2"] in CCNC_COLLISION_ALERTS_2:
    return None
  alert_field, _, sound_field, _ = CCNC_CLUSTER_ALERTS[cluster_alert]
  return cluster_alert if stock_161[alert_field] == 0 and stock_161[sound_field] == 0 else None


def create_ccnc_mdps(packer, CAN, mdps, lfa_alt=None):
  values = {k: v for k, v in mdps.items() if k != "COUNTER"}

  values.update({
    "MDPS_LkaToiActvSta": 0,
    "MDPS_LkaToiUnblSta": 1,
  })

  if lfa_alt is not None:
    values.update(mdps_aci_lv2_for_camera(mdps, lfa_alt))

  return packer.make_can_msg("MDPS", CAN.CAM, values)


# the lateral fields upstream's create_ccnc_0x161 sets: fork_0x161 sets every one of them again (lateral_dash, the grey dash, or the
# camera's own with passthrough_lat), so none of upstream's lateral values reaches the car
UPSTREAM_LATERAL_161 = ("LKA_ICON", "LFA_ICON", "LANELINE_LEFT", "LANELINE_RIGHT", "CENTERLINE", "LCA_LEFT_ICON", "LCA_RIGHT_ICON")


def fork_0x161(values, msg_161, enabled, lat_active, paused, long_enabled, main_cruise_enabled, hud_control, show_distance_bars, cue=None,
               passthrough_lat=False, camera_lfa_on=False, *, out, cc, msg_1b5=None, break_chime_tail=False) -> None:
  """The fork's edits of the 0x161 frame upstream's create_ccnc_0x161 built (values, from msg_161), in place, as its last step: every CCNC
  car with openpilot's 0x161 (update_ccnc), not only the GV70.
  msg_161: camera_frame, the camera's frame less the lead-departure alert we hide. cue: the red/green-light cue to show (cluster_cue,
  which also decides the 0x162 vibration). passthrough_lat: openpilot does not own the lateral axis this frame (the car's own lane-keeping
  nudge steers), so the camera's own dash fields for it are kept as received.
  camera_lfa_on: the car's own LFA is on but cannot steer (openpilot steering is off and the panda blocks its lane centering): its icon is
  shown grey, never green, while openpilot's lateral state is off. out: CarState (blind spots, speed, steering angle) and cc: CarControl
  (openpilot's lane change) for the lane-change picture; msg_1b5: the camera's lane positions. break_chime_tail: "Consider taking a break"
  showed within BREAK_CHIME_TAIL_FRAMES."""
  if passthrough_lat:
    values.update({k: msg_161[k] for k in UPSTREAM_LATERAL_161})
  elif lat_active or paused:
    values.update(lateral_dash(lat_active, hud_control, out, msg_1b5, cc))
  else:
    values.update({"LKA_ICON": 3, "LFA_ICON": 1 if camera_lfa_on else 0, "LANELINE_LEFT": LANELINE_GRAY, "LANELINE_RIGHT": LANELINE_GRAY,
                   "CENTERLINE": 0, "LCA_LEFT_ICON": LCA_HIDDEN, "LCA_RIGHT_ICON": LCA_HIDDEN})

  # upstream mutes SOUNDS_2 whenever ALERTS_2 is 0 ("Consider taking a break" and its chime, which outlasts the alert by ~30 s with ALERTS_2
  # 0): only in the BREAK_CHIME_TAIL_FRAMES after the alert here, so outside that window a stock chime without ALERTS_2 text still sounds,
  # e.g. "Leading vehicle is driving away" (ALERTS_5 11 + SOUNDS_2 2)
  if msg_161["ALERTS_2"] == 0 and not break_chime_tail:
    values["SOUNDS_2"] = msg_161["SOUNDS_2"]

  if long_enabled:
    # the camera's pop-up shows its own gap (it reaches 4 and drifts from the 3 personalities), never openpilot's: replaced by ours, also
    # with main on
    alerts_3 = msg_161["ALERTS_3"]
    if ALERTS_3_DISTANCE_1 <= alerts_3 <= ALERTS_3_DISTANCE_4:
      alerts_3 = 0
    if (enabled or main_cruise_enabled) and show_distance_bars and not alerts_3:
      alerts_3 = ALERTS_3_DISTANCE_1 - 1 + hud_control.leadDistanceBars
    values.update({
      "ALERTS_3": alerts_3,
      "DISTANCE": hud_control.leadDistanceBars if enabled or main_cruise_enabled else 0,
      "HDA_ICON": msg_161["HDA_ICON"],  # the camera's own
    })

  # last, after the suppressions above
  if cue in CCNC_CLUSTER_ALERTS:
    alert_field, alert, sound_field, sound = CCNC_CLUSTER_ALERTS[cue]
    values.update({alert_field: alert, sound_field: sound})


def create_ccnc_0x161(packer, CAN, frame, msg_161, enabled, lat_active, paused, long_enabled, main_cruise_enabled, gas_override,
                      hud_control, set_speed, v_ego, lead_visible, show_distance_bars, cue=None, passthrough_lat=False, camera_lfa_on=False,
                      *, out=None, cc=None, msg_1b5=None, break_chime_tail=False, adas_drv_interceptor=False, lead_data=None):
  """Upstream's frame, then fork_0x161 (GV70 path only). msg_161 must be camera_frame's (the lead-departure alert we hide already taken out)."""
  # TODO-SP: LCA standby icon for all ccNC cars
  lca_standby = 1 if adas_drv_interceptor and main_cruise_enabled else 0

  values = {k: v for k, v in msg_161.items() if k != "COUNTER"}  # the packer counts

  values.update({
    "LKA_ICON": 4 if lat_active else 3,
    "LFA_ICON": 2 if lat_active else 1 if paused else 0,
    "LANELINE_LEFT": 6 if lat_active else 0,
    "LANELINE_RIGHT": 6 if lat_active else 0,
    "CENTERLINE": 1 if lat_active else 0,
    "LCA_LEFT_ICON": 2 if lat_active else lca_standby,
    "LCA_RIGHT_ICON": 2 if lat_active else lca_standby,
    "DAW_ICON": 0,
  })

  # suppress consider taking a break and its chime, which outlasts the alert by ~30 s with ALERTS_2 0
  if values["ALERTS_2"] in (0, 5):
    values.update({
      "ALERTS_2": 0,
      "SOUNDS_2": 0,
    })

  if long_enabled:
    if adas_drv_interceptor:
      drop_adas_drv_cruise_alerts(values)
    override_blink = gas_override and frame % OVERRIDE_BLINK_FRAMES < OVERRIDE_BLINK_ON_FRAMES
    long_active = enabled and not gas_override
    hud_state = 2 if long_active else (3 if override_blink else 0) if enabled else 1 if main_cruise_enabled else 0
    spacing_state = 1 if long_active or (enabled and override_blink) else 0

    t_follow = T_FOLLOW.get(hud_control.leadDistanceBars, 1.45)
    stop_distance = float(np.interp(v_ego, STOP_DISTANCE_BP, STOP_DISTANCE_V))
    target_distance = min(TARGET_DISTANCE_MAX, max(0.0, t_follow * v_ego + stop_distance))

    if enabled and show_distance_bars and not values["ALERTS_3"]:
      values["ALERTS_3"] = 6 + hud_control.leadDistanceBars

    values.update({
      "SETSPEED": hud_state,
      "SETSPEED_HUD": hud_state,
      "SETSPEED_SPEED": set_speed if main_cruise_enabled else 255,
      "DISTANCE": hud_control.leadDistanceBars if enabled else 4 if main_cruise_enabled else 0,
      "DISTANCE_SPACING": spacing_state,
      "DISTANCE_LEAD": (2 if long_active else 1 if main_cruise_enabled else 0) if lead_visible else 0,
      "DISTANCE_CAR": 2 if enabled else 1 if main_cruise_enabled else 0,
      "HDA_ICON": hud_state,
      "SLA_ICON": 0,
      "NAV_ICON": 0,
      "TARGET": spacing_state,
      "TARGET_DISTANCE": target_distance if enabled else TARGET_DISTANCE_MAX,
    })

    if adas_drv_interceptor:
      values.update({
        "DISTANCE_LEAD": lead_state(enabled, gas_override, main_cruise_enabled, lead_data),
        "TARGET_DISTANCE": lead_data.target_distance,
      })

  if out is not None:
    fork_0x161(values, msg_161, enabled, lat_active, paused, long_enabled, main_cruise_enabled, hud_control, show_distance_bars, cue,
               passthrough_lat, camera_lfa_on, out=out, cc=cc, msg_1b5=msg_1b5, break_chime_tail=break_chime_tail)
  return packer.make_can_msg("CCNC_0x161", CAN.ECAN, values)


# side slot laterals are unsigned
CCNC_SIDE_SLOTS = {"LEAD_LEFT": -1, "LEAD_RIGHT": 1}


def ccnc_lead_slots(msg_162) -> tuple[tuple[float, float] | None, dict[str, tuple[float, float]]]:
  ecu_lead = (msg_162["LEAD_DISTANCE"], msg_162["LEAD_LATERAL"]) if msg_162.get("LEAD") else None
  side_slots = {slot: (msg_162[f"{slot}_DISTANCE"], sign * msg_162[f"{slot}_LATERAL"])
                for slot, sign in CCNC_SIDE_SLOTS.items() if msg_162.get(slot)}
  return ecu_lead, side_slots


def create_ccnc_0x162(packer, CAN, msg_162, enabled, long_enabled, main_cruise_enabled, gas_override, lead_visible, lead_distance, cue=None,
                      adas_drv_interceptor=False, lead_data: LeadData | None = None, hidden_slot=None):
  """cue: the red/green-light cue this frame's 0x161 shows (cluster_cue): the steering wheel vibrates with it."""
  values = {k: v for k, v in msg_162.items() if k != "COUNTER"}  # the packer counts

  if long_enabled:
    values.update({
      "LEAD": (2 if enabled and not gas_override else 1 if main_cruise_enabled else 0) if lead_visible else 0,
      "LEAD_DISTANCE": min(TARGET_DISTANCE_MAX, max(0.0, lead_distance)) if lead_visible else TARGET_DISTANCE_MAX,
      "LEAD_LATERAL": 0,
    })

    if adas_drv_interceptor:
      values.update({
        "LEAD": lead_state(enabled, gas_override, main_cruise_enabled, lead_data),
        "LEAD_DISTANCE": lead_data.lead_distance,
        "LEAD_LATERAL": lead_data.lead_lateral,
      })
      if hidden_slot is not None:
        values.update({hidden_slot: 0, f"{hidden_slot}_DISTANCE": 0, f"{hidden_slot}_LATERAL": 0})

  if cue in CCNC_CLUSTER_ALERTS:
    values["VIBRATE"] = 1

  return packer.make_can_msg("CCNC_0x162", CAN.ECAN, values)


def create_ccnc_buttons(packer, CAN, cruise_buttons_msg, main_btn, counter):
  """CRUISE_BUTTONS to the camera with ADAPTIVE_CRUISE_MAIN_BTN = main_btn. The car's long MAIN (NORMAL_CRUISE_MAIN_BTN) never reaches the camera."""
  values = cruise_buttons_msg.copy()

  values.update({
    "COUNTER": counter,
    "ADAPTIVE_CRUISE_MAIN_BTN": 1 if main_btn else 0,
    "NORMAL_CRUISE_MAIN_BTN": 0,
  })

  dat = packer.make_can_msg("CRUISE_BUTTONS", CAN.CAM, values)[1]
  values["_CHECKSUM"] = cruise_buttons_checksum(dat[1:])

  return packer.make_can_msg("CRUISE_BUTTONS", CAN.CAM, values)


def create_ccnc_alt_buttons(packer, CAN, cruise_buttons_msg, cnt, btn):
  values = cruise_buttons_msg.copy()

  values.update({
    "COUNTER": cnt,
    "CRUISE_BUTTONS": btn,
  })

  return packer.make_can_msg("CRUISE_BUTTONS_ALT", CAN.ECAN, values)


class LongMain:
  """The car's long MAIN (NORMAL_CRUISE_MAIN_BTN), which openpilot reads itself (speed-limit follow) and the camera never gets. The engine ECU on
  the car side gets it and starts its speed limiter (Manual Speed Limit Assist: EMS_01_10ms ENG_SldSwSta 2 at 30 ms, ENG_SldFuncSta 1 at 50 ms).
  The camera turns its cruise main off while the limiter is on, and the engine turns the limiter off once the car sees cruise main on (the
  camera's main rose 40 ms into the press, the limiter came on 10 ms later, the camera's main fell 10-30 ms after that, and the limiter went
  off 10-20 ms after openpilot's SCC_CONTROL showed main on; with main off on the car side it stays on).
  - From cruise main off: the camera gets nothing while the limiter comes. Once it is on, the car is shown cruise main on (show_main:
    openpilot's SCC_CONTROL and dash) until the engine has turned it off; then the camera gets a short MAIN and its main rises as for a short
    press. No limiter within LONG_MAIN_LIMITER_WAIT_FRAMES: the short MAIN goes out then. Still on at LONG_MAIN_TIMEOUT_FRAMES: the short MAIN
    goes out anyway (the pre-fix behaviour), so the camera's main comes on and the engine is not left with its limiter on.
    The short MAIN waits LONG_MAIN_LIMITER_OFF_FRAMES after the limiter's first off frame: a press edge the camera gets while it still has the
    limiter on is dropped, holding the button afterwards does not help (seen 6 ms after, and 0-5 ms before).
    Camera's main not on LONG_MAIN_RETRY_FRAMES after the short MAIN started (and never on since): one more short MAIN, at most one, none
    starting after LONG_MAIN_RETRY_LAST_FRAME. The camera's main seen on in the retry's first 10 ms (before the camera could answer the retry
    itself, >= 14 ms) is a late answer to the first short MAIN: the retry stops at once, its frame not yet out if that is an odd frame (CRUISE_BUTTONS
    copies on even frames only), so the camera gets no second press that would turn its main off again.
  - From cruise main on: the camera gets the short MAIN at once and turns its main off, as for a short press (no retry). The engine starts its
    limiter on the long bit all the same (request 30 ms, on 50 ms) and keeps it on while the car sees main off (seen for 4-18 s, until the
    driver's next MAIN, which the camera then drops): while it is on the car is shown cruise main on, as from main off, until the engine has
    turned it off; none seen within LONG_MAIN_LIMITER_WAIT_FRAMES, or still on at LONG_MAIN_TIMEOUT_FRAMES: nothing more."""

  def __init__(self):
    self.frames: int | None = None  # frames since the long MAIN started; None: none in progress
    self.short_main_start: int | None = None  # value of frames when the camera's short MAIN started
    self.retry_start: int | None = None  # value of frames when the one retried short MAIN started
    self.retry_stopped = False  # the camera's main came on in the retry's first 10 ms: the rest of the retry is not sent
    self.limiter_off_frames = -1  # frames since the limiter's first off frame in this press (-1: limiter not seen yet, or on)
    self.camera_main_seen = False  # the camera's main was on at some frame since the short MAIN started
    self.from_off = False
    self.limiter_seen = False  # the limiter's request or on state seen in this press
    self.limiter_on_seen = False
    self.long_main_prev = False
    self.short_main = False  # the camera's CRUISE_BUTTONS copy carries a short MAIN this frame
    self.show_main = False  # openpilot's SCC_CONTROL and dash show cruise main on this frame, also while the camera's main is off

  def update(self, long_main: bool, camera_main: bool, limiter_request: bool, limiter_on: bool) -> None:
    if long_main and not self.long_main_prev:
      self.frames, self.from_off = 0, not camera_main
      self.short_main_start = None if self.from_off else 0
      self.retry_start, self.retry_stopped = None, False
      self.limiter_seen = self.limiter_on_seen = self.camera_main_seen = False
      self.limiter_off_frames = -1
    elif self.frames is not None:
      self.frames += 1
    self.long_main_prev = long_main
    self.short_main = self.show_main = False
    if self.frames is None:
      return

    limiter = limiter_request or limiter_on
    if self.short_main_start is None or not self.from_off:
      self.limiter_seen |= limiter
      self.limiter_on_seen |= limiter_on
    if self.short_main_start is None:
      self.limiter_off_frames = -1 if limiter or not self.limiter_seen else self.limiter_off_frames + 1
      if (self.limiter_off_frames >= LONG_MAIN_LIMITER_OFF_FRAMES or (not self.limiter_seen and self.frames >= LONG_MAIN_LIMITER_WAIT_FRAMES) or
          self.frames >= LONG_MAIN_TIMEOUT_FRAMES):
        self.short_main_start = self.frames
      else:
        self.show_main = self.limiter_on_seen
        return

    since_short_main = self.frames - self.short_main_start
    self.camera_main_seen |= camera_main
    if (self.from_off and self.retry_start is None and since_short_main == LONG_MAIN_RETRY_FRAMES and not self.camera_main_seen and
        self.frames <= LONG_MAIN_RETRY_LAST_FRAME):
      self.retry_start = self.frames
    since_last = self.frames - (self.short_main_start if self.retry_start is None else self.retry_start)
    self.retry_stopped |= self.retry_start is not None and self.camera_main_seen and since_last <= 1
    self.short_main = since_last < MAIN_PRESS_FRAMES and not self.retry_stopped
    clearing = False  # from main on: the limiter may still come, or is up and being cleared
    if self.from_off:
      self.show_main = not camera_main and since_last < LONG_MAIN_SHOW_FRAMES
    else:
      in_time = self.frames < LONG_MAIN_TIMEOUT_FRAMES
      self.show_main = in_time and self.limiter_on_seen and limiter
      clearing = in_time and (limiter or (not self.limiter_seen and self.frames < LONG_MAIN_LIMITER_WAIT_FRAMES))
    if not (self.short_main or self.show_main or clearing):
      self.frames = None


class CcncCarController:
  CP: structs.CarParams
  CAN: CanBus
  packer: CANPacker
  frame: int
  mads: MadsDataSP
  lead_one: structs.LeadData
  lead_distance: float
  lead_visible: bool
  cancel_counter: int
  cluster_alert: structs.CarControlSP.ClusterAlert  # ClusterAlertCarController
  takeover: TakeoverFilter  # CarController
  lat_unsent: bool  # CarController
  adas_drv_interceptor: bool
  lead_data: LeadData
  lead_hidden_slot: str | None
  update_lead_handover: Callable[..., None]

  def __init__(self, CP, CP_SP):
    self.handback = None  # CameraHandback on the GV70 (CAMERA_HANDBACK), set by the car controller
    self.send_lat = True  # openpilot sends the lateral frames (0xCB, MDPS copy) this frame, False while the camera's nudge steers
    self.ccnc_lfa_steering = ccnc_lfa_steering(CP, CP_SP)
    self.ccnc_hud = ccnc_hud_enabled(CP, CP_SP)
    self.lfa_alt_steering = bool(CP_SP.flags & HyundaiFlagsSP.CANFD_LFA_ALT_STEER)
    self.ccnc_lka_alt_buttons = bool(CP_SP.flags & HyundaiFlagsSP.CCNC and CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG and
                                     CP.flags & HyundaiFlags.CANFD_ALT_BUTTONS)
    self.lead_distance_filter = FirstOrderFilter(TARGET_DISTANCE_MAX, LEAD_FILTER_RC, 5 * DT_CTRL, initialized=False)
    self.lead_distance_bars_last = None
    self.enabled_last = False
    self.distance_bar_frame = None
    self.buttons_counter = 0
    self.main_button_engage = bool(CP_SP.safetyParam & HyundaiSafetyFlagsSP.MAIN_BUTTON_ENGAGE)
    self.long_main = LongMain()
    self.break_alert_frame = None  # the last frame the camera showed "Consider taking a break"

  def create_alt_button_msgs(self, CS, CC):
    can_sends = []

    if (self.frame - self.last_button_frame) * DT_CTRL > 0.25:
      btn = None
      if CC.cruiseControl.cancel:
        if self.cancel_counter > CANCEL_BUTTON_DELAY_FRAMES:
          btn = Buttons.CANCEL
      elif CC.cruiseControl.resume:
        btn = Buttons.RES_ACCEL

      if btn is not None:
        for _ in range(10):
          can_sends.append(create_ccnc_alt_buttons(self.packer, self.CAN, CS.cruise_buttons_msg, CS.buttons_counter + 1, btn))
        self.last_button_frame = self.frame

    return can_sends

  @staticmethod
  def _get_set_speed(v_cruise_cluster, is_metric):
    unit_conv = 1 if is_metric else CV.KPH_TO_MPH
    max_speed = 145 if is_metric else 90
    min_speed = 40 if is_metric else 25
    set_speed = round(v_cruise_cluster * unit_conv)
    return min_speed if set_speed > max_speed else set_speed

  def main_shown(self, CS) -> bool:
    """The cruise main state openpilot shows the car (SCC_CONTROL MainMode_ACC, dash): the camera's, or on during a long MAIN (LongMain)."""
    return bool(CS.main_cruise_enabled or self.long_main.show_main)

  def update_ccnc(self, CS, CC):
    can_sends = []

    if self.ccnc_lka_alt_buttons and not self.CP.openpilotLongitudinalControl:
      can_sends.extend(self.create_alt_button_msgs(CS, CC))

    if not self.ccnc_hud:
      return can_sends

    # no MDPS copy until a real MDPS frame has been received; the panda forwards the real one until our first copy
    if self.ccnc_lfa_steering and CS.mdps and self.send_lat:
      can_sends.append(create_ccnc_mdps(self.packer, self.CAN, CS.mdps, CS.lfa_alt if self.lfa_alt_steering else None))

    if self.CP.openpilotLongitudinalControl:
      # the pop-up shows for 4 s after a personality change (main on or engaged) and after engaging, as the camera's own did
      bars = CC.hudControl.leadDistanceBars
      if (self.lead_distance_bars_last is not None and bars != self.lead_distance_bars_last) or (CC.enabled and not self.enabled_last):
        self.distance_bar_frame = self.frame
      self.lead_distance_bars_last = bars
      self.enabled_last = CC.enabled

      if self.main_button_engage:
        self.long_main.update(bool(CS.cruise_buttons_msg.get("NORMAL_CRUISE_MAIN_BTN")), CS.main_cruise_enabled, CS.speed_limiter_request,
                              CS.speed_limiter_on)
      if self.frame % 2 == 0 and self.CP.flags & HyundaiFlags.CANFD_CAMERA_SCC:
        if self.main_button_engage:
          # the driver's own frame (the physical one is blocked by the panda), with a short MAIN in place of a long one (see LongMain)
          main_btn = bool(CS.cruise_buttons_msg.get("ADAPTIVE_CRUISE_MAIN_BTN")) or self.long_main.short_main
          can_sends.append(create_ccnc_buttons(self.packer, self.CAN, CS.cruise_buttons_msg, main_btn, self.buttons_counter))
        else:
          press_main = CS.cruise_info["MainMode_ACC"] and self.frame % (2 * MAIN_PRESS_FRAMES) < MAIN_PRESS_FRAMES
          can_sends.append(create_ccnc_buttons(self.packer, self.CAN, CS.cruise_buttons_msg, press_main, self.buttons_counter))
        self.buttons_counter = (self.buttons_counter + 1) % 15  # stock counts 0-14

      if self.frame % 5 == 0:
        if not self.lead_visible:
          self.lead_distance_filter.initialized = False
        elif self.lead_one.status:
          self.lead_distance_filter.update(self.lead_distance)

    if self.frame % 5 == 0:
      if self.adas_drv_interceptor and self.CP.openpilotLongitudinalControl:
        self.update_lead_handover(*ccnc_lead_slots(CS.msg_162), 5 * DT_CTRL)

      lat_active, paused, long_enabled_icons = self.dash_states(CS, CC)
      set_speed = self._get_set_speed(CS.out.vCruiseCluster, CS.is_metric)

      # the camera's own lateral fields while its nudge steers and openpilot's lateral axis is off, a grey wheel while its (blocked) LFA is on
      passthrough_lat = not self.send_lat and not lat_active and not paused
      camera_lfa_on = bool(self.handback and self.handback.lka_window.lfa_on)
      if CS.msg_161["ALERTS_2"] == ALERTS_2_TAKE_A_BREAK:
        self.break_alert_frame = self.frame
      break_chime_tail = self.break_alert_frame is not None and self.frame - self.break_alert_frame < BREAK_CHIME_TAIL_FRAMES

      stock_161 = camera_frame(CS.msg_161, long_enabled_icons, self.CP.openpilotLongitudinalControl)
      cue = cluster_cue(stock_161, self.cluster_alert)
      main_shown = self.main_shown(CS)
      can_sends.append(create_ccnc_0x161(self.packer, self.CAN, self.frame, stock_161, long_enabled_icons, lat_active, paused,
                                         self.CP.openpilotLongitudinalControl, main_shown, CC.cruiseControl.override,
                                         CC.hudControl, set_speed, CS.out.vEgo, self.lead_visible,
                                         self.distance_bar_frame is not None and self.frame - self.distance_bar_frame < 400, cue,
                                         passthrough_lat, camera_lfa_on, out=CS.out if self.ccnc_lfa_steering else None, cc=CC,
                                         msg_1b5=CS.msg_1b5, break_chime_tail=break_chime_tail,
                                         adas_drv_interceptor=self.adas_drv_interceptor, lead_data=self.lead_data))
      can_sends.append(create_ccnc_0x162(self.packer, self.CAN, CS.msg_162, long_enabled_icons, self.CP.openpilotLongitudinalControl,
                                         main_shown, CC.cruiseControl.override, self.lead_visible,
                                         self.lead_distance_filter.x, cue, self.adas_drv_interceptor, self.lead_data, self.lead_hidden_slot))

    return can_sends

  def dash_states(self, CS, CC):
    """(lat_active, lat_paused, cruise_shown) for the dash: what each axis is really doing, independent of the other. A steering fault is not a
    pause (wheel hidden, not grey), and a faulted ACC shows no cruise at all. Green only while an ACTIVE 0xCB goes out: a driver takeover, or a
    cycle where nothing steers (gain 0, a request the panda would reject), is a grey wheel."""
    lat_active = self.mads.lat_active if self.mads.enable_mads else CC.enabled
    paused = self.mads.enable_mads and self.mads.paused
    if not lat_active and (CS.out.steerFaultTemporary or CS.out.steerFaultPermanent):
      paused = False
    if CC.latActive and (self.takeover.paused or self.lat_unsent):
      lat_active, paused = False, True
    return lat_active, paused, bool(CC.enabled and not CS.out.accFaulted)
