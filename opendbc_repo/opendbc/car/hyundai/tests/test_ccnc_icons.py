import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.tests.gv70 import DBC_NAME, dbc_defaults as _defaults, gv70_controller
from opendbc.sunnypilot.car.hyundai.ccnc import CcncCarController, create_ccnc_0x161, create_ccnc_0x162, lane_line_positions
from opendbc.car.hyundai.handback import CameraHandback
from opendbc.sunnypilot.car.hyundai.mads import MadsDataSP

# CCNC_0x161 value tables: LFA_ICON 0 hidden / 1 grey / 2 green; SETSPEED / SETSPEED_HUD 0 hidden / 1 grey standby / 2 green
LFA_OFF, LFA_GREY, LFA_GREEN = 0, 1, 2


def _carcontroller():
  return gv70_controller()[2:]


class TestDashStates(unittest.TestCase):
  """Per axis, what the dash shows is what the car really does; the axes do not touch each other."""

  def setUp(self):
    self.cc, self.cs = _carcontroller()
    self.cs.out = structs.CarState(vEgo=20.0, vCruiseCluster=100.0)
    self.cs.mdps = {"MDPS_ADASAciActvSta_Lv2": 1}
    self.cs.lfa_alt = {"COUNTER": 100, "ADAS_ActvACILvl2Sta": 2}
    self.cs.cruise_info = {"COUNTER": 50, "MainMode_ACC": 1}
    self.cs.msg_161, self.cs.msg_162 = _defaults("CCNC_0x161"), _defaults("CCNC_0x162")
    self.cs.main_cruise_enabled = True
    self.cc.frame = 5  # icon cadence

  def _icons(self, enabled=False, lat_active=False, mads_enabled=True, steer_fault=False, acc_fault=False, override=False, main=True,
             lane_change_left=False, driver_blinker=False, msg="CCNC_0x161"):
    cc = structs.CarControl(enabled=enabled, latActive=lat_active, leftBlinker=lane_change_left)
    cc.cruiseControl.override = override
    self.cc.mads = MadsDataSP(mads_enabled, lat_active, False, mads_enabled and not lat_active)
    self.cs.out.steerFaultTemporary = steer_fault
    self.cs.out.accFaulted = acc_fault
    self.cs.main_cruise_enabled = main
    self.cs.out.leftBlinker = driver_blinker
    msgs = CcncCarController.update_ccnc(self.cc, self.cs, cc)
    parser = CANParser(DBC_NAME, [(msg, 0)], 0)
    dat = next(m for m in msgs if m[0] == {"CCNC_0x161": 0x161, "CCNC_0x162": 0x162}[msg])
    parser.update([(0, [dat])])
    return parser.vl[msg]

  def test_steering_states(self):
    for kwargs, expected in (({}, LFA_GREY), ({"lat_active": True}, LFA_GREEN), ({"mads_enabled": False}, LFA_OFF)):
      with self.subTest(**kwargs):
        self.assertEqual(self._icons(**kwargs)["LFA_ICON"], expected)

  def test_steer_fault_hides_the_wheel_instead_of_a_grey_pause(self):
    self.assertEqual(self._icons(steer_fault=True)["LFA_ICON"], LFA_OFF)
    self.assertEqual(self._icons(lat_active=True, steer_fault=True)["LFA_ICON"], LFA_GREEN)

  def test_cruise_states(self):
    # (kwargs): SETSPEED_HUD
    for kwargs, expected in (({}, 1), ({"enabled": True}, 2), ({"enabled": True, "override": True}, 3), ({"main": False}, 0)):
      with self.subTest(**kwargs):
        self.assertEqual(self._icons(**kwargs)["SETSPEED_HUD"], expected)

  def test_acc_fault_hides_cruise_only(self):
    out = self._icons(enabled=True, lat_active=True, acc_fault=True)
    self.assertEqual(out["SETSPEED_HUD"], 1)  # standby: not engaged
    self.assertEqual(out["DISTANCE_CAR"], 1)
    self.assertEqual(out["LFA_ICON"], LFA_GREEN)  # steering untouched

  def test_axes_are_independent(self):
    for lat_active in (False, True):
      for enabled in (False, True):
        out = self._icons(enabled=enabled, lat_active=lat_active)
        self.assertEqual(out["LFA_ICON"], LFA_GREEN if lat_active else LFA_GREY)
        self.assertEqual(out["SETSPEED_HUD"], 2 if enabled else 1)

  def test_lane_change_picture_follows_openpilot_not_the_drivers_blinker(self):
    out = self._icons(lat_active=True, driver_blinker=True)
    self.assertEqual((out["LCA_LEFT_ICON"], out["LCA_LEFT_ARROW"]), (4, 0))
    out = self._icons(lat_active=True, lane_change_left=True)
    self.assertEqual((out["LCA_LEFT_ICON"], out["LCA_LEFT_ARROW"]), (2, 2))

  def test_camera_lead_departure_text_hidden_only_while_engaged(self):
    self.cs.msg_161 = dict(_defaults("CCNC_0x161"), ALERTS_5=11)
    self.assertEqual(self._icons(enabled=True)["ALERTS_5"], 0)
    self.assertEqual(self._icons(enabled=False)["ALERTS_5"], 11)

  def test_camera_lead_departure_chime_muted_only_while_engaged(self):
    self.cs.msg_161 = dict(_defaults("CCNC_0x161"), ALERTS_5=11, SOUNDS_2=2)
    self.assertEqual(self._icons(enabled=True)["SOUNDS_2"], 0)
    self.assertEqual(self._icons(enabled=False)["SOUNDS_2"], 2)
    self.cs.msg_161 = dict(_defaults("CCNC_0x161"), ALERTS_5=11, ALERTS_2=7, SOUNDS_2=2)  # a collision alert owns the sound: kept
    self.assertEqual(self._icons(enabled=True)["SOUNDS_2"], 2)
    self.cs.msg_161 = dict(_defaults("CCNC_0x161"), ALERTS_5=11, ALERTS_1=11, SOUNDS_2=2)  # emergency braking graphic: kept
    self.assertEqual(self._icons(enabled=True)["SOUNDS_2"], 2)
    # the camera's lead-departure alert set no sound in 11/11 logs (R1 2026-12-09): only the single chime is muted, any other SOUNDS_2 kept
    self.cs.msg_161 = dict(_defaults("CCNC_0x161"), ALERTS_5=11, SOUNDS_2=3)
    self.assertEqual(self._icons(enabled=True)["SOUNDS_2"], 3)

  def test_our_green_cue_shows_and_vibrates_over_a_hidden_camera_lead_departure(self):
    # R1 2026-12-09 F1: one cue decision for both frames, so the 0x162 vibration comes with the 0x161 text and chime
    self.cs.msg_161 = dict(_defaults("CCNC_0x161"), ALERTS_5=11)
    self.cc.cluster_alert = structs.CarControlSP.ClusterAlert.green
    out_161 = self._icons(enabled=True)
    self.assertEqual((out_161["ALERTS_5"], out_161["SOUNDS_2"], self._icons(enabled=True, msg="CCNC_0x162")["VIBRATE"]), (11, 2, 1))


def _ccnc_0x161(lat_active=False, paused=False, passthrough_lat=False, camera_lfa_on=False, msg_161=None, out=None, msg_1b5=None, hud=None, cc=None):
  """The 0x161 frame create_ccnc_0x161 builds (openpilot long, main cruise on, not engaged)."""
  fingerprint = gen_empty_fingerprint()
  can = CanBus(None, fingerprint)
  hud = hud or structs.CarControl.HUDControl(leadDistanceBars=2, leftLaneVisible=True, rightLaneVisible=True)
  msg = create_ccnc_0x161(CANPacker(DBC_NAME), can, 5, msg_161 if msg_161 is not None else _defaults("CCNC_0x161"), False, lat_active, paused, True,
                          True, False, hud, 62, 20.0, False, False, None, passthrough_lat, camera_lfa_on,
                          out=out if out is not None else structs.CarState(), cc=cc if cc is not None else structs.CarControl(), msg_1b5=msg_1b5)
  parser = CANParser(DBC_NAME, [("CCNC_0x161", 0)], msg[2])
  parser.update([(0, [msg])])
  return parser.vl["CCNC_0x161"]

class TestCameraFaults(unittest.TestCase):
  """F4: the camera's FAULT_* (0x162) and its alert (0x161) reach the dash whatever openpilot does, so a real fault is never hidden by our copies."""
  FAULTS = {"FAULT_SCC": 1, "FAULT_LFA": 2, "FAULT_LSS": 1, "FAULT_FCA": 1}

  def _162(self, enabled, lead_visible):
    can = CanBus(None, gen_empty_fingerprint())
    msg = create_ccnc_0x162(CANPacker(DBC_NAME), can, dict(_defaults("CCNC_0x162"), **self.FAULTS), enabled, True, True, False, lead_visible, 30.0)
    parser = CANParser(DBC_NAME, [("CCNC_0x162", 0)], msg[2])
    parser.update([(0, [msg])])
    return parser.vl["CCNC_0x162"]

  def test_faults_pass_through(self):
    for enabled in (False, True):
      for lead_visible in (False, True):
        out = self._162(enabled, lead_visible)
        self.assertEqual({k: out[k] for k in self.FAULTS}, self.FAULTS, (enabled, lead_visible))

  def test_camera_alert_passes_through(self):
    for kw in ({}, {"lat_active": True}, {"paused": True}, {"passthrough_lat": True}):
      out = _ccnc_0x161(msg_161=dict(_defaults("CCNC_0x161"), ALERTS_1=3), out=structs.CarState(vEgo=25.0), **kw)
      self.assertEqual(out["ALERTS_1"], 3, kw)


class TestLaneChangeDash(unittest.TestCase):
  """While openpilot steers: one green wheel + centre line, white lane lines and lane-change icons; openpilot's lane change (CarControl
  blinkers) turns the lines green and that side's icon green with its arrow; a car in the blind spot turns that side grey; no lane-change
  icons below 20 mph."""
  LANES = {"Info_LftLnPosVal": -1.7, "Info_RtLnPosVal": 1.7, "Info_LftLnQualSta": 3, "Info_RtLnQualSta": 3}

  def _out(self, v=25.0, change=None, **cs):
    cc = structs.CarControl(leftBlinker=change == "left", rightBlinker=change == "right")
    return _ccnc_0x161(lat_active=True, out=structs.CarState(vEgo=v, **cs), msg_1b5=dict(self.LANES), cc=cc)

  def test_lane_keeping_shows_one_green_wheel_and_white_lines(self):
    out = self._out()
    self.assertEqual((out["LFA_ICON"], out["LKA_ICON"], out["CENTERLINE"]), (2, 0, 1))
    self.assertEqual((out["LANELINE_LEFT"], out["LANELINE_RIGHT"]), (2, 2))
    self.assertEqual((out["LCA_LEFT_ICON"], out["LCA_RIGHT_ICON"], out["LCA_LEFT_ARROW"], out["LCA_RIGHT_ARROW"]), (4, 4, 0, 0))

  def test_lane_change_side_turns_green_with_its_arrow(self):
    out = self._out(change="left", leftBlinker=True)
    self.assertEqual((out["LANELINE_LEFT"], out["LANELINE_RIGHT"]), (6, 6))
    self.assertEqual((out["LCA_LEFT_ICON"], out["LCA_LEFT_ARROW"], out["LCA_RIGHT_ICON"], out["LCA_RIGHT_ARROW"]), (2, 2, 4, 0))

  def test_drivers_blinker_without_an_openpilot_lane_change_is_plain_lane_keeping(self):
    # Auto Lane Change off, or openpilot's lane-change state otherwise off: the blinker alone changes nothing on the dash
    for side in ("leftBlinker", "rightBlinker"):
      with self.subTest(side=side):
        out = self._out(**{side: True})
        self.assertEqual((out["LANELINE_LEFT"], out["LANELINE_RIGHT"]), (2, 2))
        self.assertEqual((out["LCA_LEFT_ICON"], out["LCA_RIGHT_ICON"], out["LCA_LEFT_ARROW"], out["LCA_RIGHT_ARROW"]), (4, 4, 0, 0))

  def test_lane_lines_slide_with_the_camera_lanes_during_a_change(self):
    msg_1b5 = dict(self.LANES, Info_LftLnPosVal=-0.4, Info_RtLnPosVal=3.0)  # the car is near the left line, crossing it
    out = _ccnc_0x161(lat_active=True, out=structs.CarState(vEgo=25.0), msg_1b5=msg_1b5, cc=structs.CarControl(leftBlinker=True))
    self.assertLess(out["LANELINE_LEFT_POSITION"], 15)
    self.assertEqual(out["LANELINE_LEFT_POSITION"] + out["LANELINE_RIGHT_POSITION"], 30)

  def test_blind_spot_side_is_grey(self):
    out = self._out(change="right", rightBlinker=True, rightBlindspot=True)
    self.assertEqual((out["LCA_RIGHT_ICON"], out["LCA_LEFT_ICON"]), (1, 4))

  def test_curvature_raw_bits_are_sign_magnitude(self):
    # the dash reads the raw bits: 1..15 left, 16..30 right (steeringAngleDeg + = left); the DBC's physical value is raw + 15 in two's complement
    for angle, bits in ((0.0, 0), (4.5, 1), (45.0, 10), (90.0, 15), (-4.5, 16), (-45.0, 25), (-90.0, 30)):
      with self.subTest(angle=angle):
        out = _ccnc_0x161(lat_active=True, out=structs.CarState(vEgo=25.0, steeringAngleDeg=angle))
        self.assertEqual(int(out["LANELINE_CURVATURE"] - 15) & 0x1F, bits)

  def test_no_lane_change_icons_below_20_mph(self):
    out = self._out(v=5.0)
    self.assertEqual((out["LCA_LEFT_ICON"], out["LCA_RIGHT_ICON"], out["LCA_LEFT_ARROW"]), (0, 0, 0))
    self.assertEqual(out["LANELINE_LEFT"], 2)  # white: no lane change, positions stay the camera's

  def test_lane_positions_stay_inside_the_picture(self):
    for left, right in ((0.0, 3.5), (-3.6, 0.0), (-4.0, 4.0)):
      with self.subTest(left=left, right=right):
        l, r = lane_line_positions(dict(self.LANES, Info_LftLnPosVal=left, Info_RtLnPosVal=right))
        self.assertTrue(0 <= l <= 30 and 0 <= r <= 30 and l + r == 30)

  def test_paused_is_a_grey_wheel_with_plain_lines(self):
    out = _ccnc_0x161(paused=True, out=structs.CarState(vEgo=25.0), cc=structs.CarControl(leftBlinker=True))
    self.assertEqual((out["LFA_ICON"], out["CENTERLINE"], out["LANELINE_LEFT"], out["LCA_LEFT_ICON"], out["LCA_LEFT_ARROW"]), (1, 0, 2, 0, 0))

  def test_lane_departure_line_is_orange(self):
    hud = structs.CarControl.HUDControl(leftLaneVisible=True, rightLaneVisible=True, rightLaneDepart=True)
    out = _ccnc_0x161(lat_active=True, out=structs.CarState(vEgo=25.0), hud=hud)
    self.assertEqual((out["LANELINE_LEFT"], out["LANELINE_RIGHT"]), (2, 4))

  def test_hda_icon_is_the_cameras(self):
    cam = _defaults("CCNC_0x161")
    cam["HDA_ICON"] = 0
    self.assertEqual(_ccnc_0x161(lat_active=True, msg_161=cam, out=structs.CarState(vEgo=25.0))["HDA_ICON"], 0)


class TestCameraLfaIcon(unittest.TestCase):
  def test_blocked_camera_lfa_shows_grey_never_green(self):
    # openpilot steering is off but the car's own LFA is on (it cannot steer: the panda blocks its lane centering): grey wheel, no centre line
    out = _ccnc_0x161(camera_lfa_on=True)
    self.assertEqual((out["LFA_ICON"], out["CENTERLINE"]), (LFA_GREY, 0))
    out = _ccnc_0x161(camera_lfa_on=False)
    self.assertEqual((out["LFA_ICON"], out["CENTERLINE"]), (LFA_OFF, 0))

  def test_openpilot_state_wins_when_it_steers_or_pauses(self):
    self.assertEqual(_ccnc_0x161(paused=True, camera_lfa_on=True)["LFA_ICON"], LFA_GREY)
    self.assertEqual(_ccnc_0x161(lat_active=True, camera_lfa_on=True)["LFA_ICON"], LFA_GREEN)

  def test_lka_nudge_keeps_the_cameras_own_fields(self):
    # the camera's lane-keeping nudge steers (no frame of ours): its dash fields, LKA icon and warning included, pass through as received
    cam = _defaults("CCNC_0x161")
    cam.update({"LFA_ICON": 0, "LKA_ICON": 4, "LANELINE_LEFT": 4})
    out = _ccnc_0x161(passthrough_lat=True, camera_lfa_on=True, msg_161=cam)
    self.assertEqual((out["LFA_ICON"], out["LKA_ICON"], out["LANELINE_LEFT"]), (0, 4, 4))


class TestPassthrough(unittest.TestCase):
  """Lateral only: the cruise axis is never handed back (there is no longitudinal passthrough)."""

  def _camera(self):
    m161 = _defaults("CCNC_0x161")
    m161.update({"LFA_ICON": 2, "LKA_ICON": 4, "CENTERLINE": 1, "LANELINE_LEFT": 6, "LANELINE_RIGHT": 6, "LCA_LEFT_ICON": 2, "SETSPEED": 2,
                 "SETSPEED_HUD": 2, "SETSPEED_SPEED": 33, "DISTANCE": 3})
    return m161

  def test_camera_lateral_kept(self):
    out = _ccnc_0x161(passthrough_lat=True, msg_161=self._camera())
    self.assertEqual((out["LFA_ICON"], out["LKA_ICON"], out["CENTERLINE"], out["LANELINE_LEFT"], out["LANELINE_RIGHT"], out["LCA_LEFT_ICON"]),
                     (2, 4, 1, 6, 6, 2))
    self.assertEqual((out["SETSPEED_HUD"], out["SETSPEED"], out["DISTANCE"]), (1, 1, 2))  # cruise is still ours (main on, standby, our bars)

  def test_lateral_is_ours_without_passthrough(self):
    out = _ccnc_0x161(msg_161=self._camera())
    self.assertEqual((out["LFA_ICON"], out["LKA_ICON"], out["CENTERLINE"], out["LANELINE_LEFT"], out["LCA_LEFT_ICON"]), (0, 3, 0, 0, 0))

  def test_fault_passthrough_kept(self):
    cam = self._camera()
    cam.update({"ALERTS_1": 3, "ALERTS_2": 7})
    out = _ccnc_0x161(passthrough_lat=True, msg_161=cam)
    self.assertEqual((out["ALERTS_1"], out["ALERTS_2"]), (3, 7))


class TestDistancePopup(unittest.TestCase):
  """CcncCarController.update_ccnc frame by frame: the "Distance N" pop-up (ALERTS_3 7..10) and the DISTANCE icon always show the same level,
  openpilot's personality (leadDistanceBars 1..3), never the camera's own 4-level gap (route b3 segment 3, 2026-11-28: the camera stepped
  3 -> 2 -> 1 -> 4 and its pop-up reached the dash as "Distance 4" next to a 1-bar icon)."""

  def setUp(self):
    self.cc, self.cs = _carcontroller()
    self.cs.out = structs.CarState(vEgo=20.0, vCruiseCluster=100.0)
    self.cs.mdps = {"MDPS_ADASAciActvSta_Lv2": 1}
    self.cs.lfa_alt = {"COUNTER": 100, "ADAS_ActvACILvl2Sta": 2}
    self.cs.cruise_info = {"COUNTER": 50, "MainMode_ACC": 1}
    self.cs.cruise_buttons_msg = _defaults("CRUISE_BUTTONS")
    self.cs.speed_limiter_request = self.cs.speed_limiter_on = False
    self.cs.msg_161, self.cs.msg_162 = _defaults("CCNC_0x161"), _defaults("CCNC_0x162")
    self.cs.main_cruise_enabled = True
    self.cc.mads = MadsDataSP(True, False, False, True)
    self.frame = 0

  def _run(self, frames, bars, enabled, camera_popup=0):
    """Steps the controller `frames` frames; returns the (ALERTS_3, DISTANCE) of every 0x161 sent."""
    self.cs.msg_161 = dict(_defaults("CCNC_0x161"), ALERTS_3=camera_popup, DISTANCE=camera_popup - 6 if camera_popup else 4)
    cc = structs.CarControl(enabled=enabled)
    cc.hudControl.leadDistanceBars = bars
    out = []
    for _ in range(frames):
      self.cc.frame = self.frame
      for m in CcncCarController.update_ccnc(self.cc, self.cs, cc):
        if m[0] == 0x161:
          parser = CANParser(DBC_NAME, [("CCNC_0x161", 0)], m[2])
          parser.update([(0, [m])])
          out.append((parser.vl["CCNC_0x161"]["ALERTS_3"], parser.vl["CCNC_0x161"]["DISTANCE"]))
      self.frame += 1
    return out

  def assertInSync(self, out, bars, popup):
    self.assertTrue(out)
    for alerts_3, distance in out:
      self.assertEqual(distance, bars)
      self.assertEqual(alerts_3, 6 + bars if popup else 0)

  def test_route_b3_presses(self):
    self._run(10, 1, False)  # standby, aggressive, the camera at its 3
    self.assertInSync(self._run(100, 1, True, camera_popup=9), 1, True)  # engage: the camera's "Distance 3", ours 1
    self.assertInSync(self._run(300, 1, True), 1, True)  # 4 s after engaging
    self.assertInSync(self._run(100, 1, True), 1, False)
    # each press: openpilot 1 -> 3 -> 2 -> 1 (relaxed, standard, aggressive), the camera 3 -> 2 -> 1 -> 4
    for bars, camera in ((3, 8), (2, 7), (1, 10)):
      with self.subTest(bars=bars, camera=camera):
        self.assertInSync(self._run(100, bars, True, camera_popup=camera), bars, True)
    self.assertInSync(self._run(300, 1, True, camera_popup=10), 1, True)
    self.assertInSync(self._run(100, 1, True, camera_popup=10), 1, False)  # the camera's late pop-up never reaches the dash

  def test_standby_press(self):
    """Main on, not engaged: the press still steps openpilot's personality, so the icon and the pop-up are ours too."""
    self.assertInSync(self._run(10, 3, False), 3, False)
    self.assertInSync(self._run(400, 2, False, camera_popup=10), 2, True)
    self.assertInSync(self._run(50, 2, False, camera_popup=10), 2, False)

  def test_a_stock_alert_on_alerts_3_still_wins(self):
    self._run(10, 2, False)
    out = self._run(20, 2, True, camera_popup=0)
    self.assertEqual(out[-1], (8, 2))
    self.cs.msg_161 = dict(_defaults("CCNC_0x161"), ALERTS_3=19)  # "Conditions not met"
    cc = structs.CarControl(enabled=True)
    cc.hudControl.leadDistanceBars = 2
    self.cc.frame = self.frame + (5 - self.frame % 5) % 5
    m = next(m for m in CcncCarController.update_ccnc(self.cc, self.cs, cc) if m[0] == 0x161)
    parser = CANParser(DBC_NAME, [("CCNC_0x161", 0)], m[2])
    parser.update([(0, [m])])
    self.assertEqual(parser.vl["CCNC_0x161"]["ALERTS_3"], 19)


class TestHandbackDash(unittest.TestCase):
  """CcncCarController.update_ccnc: the dash follows the hand-back state (the camera's nudge steers, or the car's blocked LFA is on)."""

  def setUp(self):
    self.cc, self.cs = _carcontroller()
    self.cs.out = structs.CarState(vEgo=20.0, vCruiseCluster=100.0)
    self.cs.mdps = {"MDPS_ADASAciActvSta_Lv2": 1}
    self.cs.lfa_alt = {"COUNTER": 100, "ADAS_ActvACILvl2Sta": 2}
    self.cs.cruise_info = {"COUNTER": 50, "MainMode_ACC": 1}
    cam = _defaults("CCNC_0x161")
    cam.update({"LFA_ICON": 0, "LKA_ICON": 4, "LANELINE_LEFT": 4})
    self.cs.msg_161, self.cs.msg_162 = cam, _defaults("CCNC_0x162")
    self.cs.main_cruise_enabled = True
    self.cc.frame = 5
    self.cc.mads = MadsDataSP(False, False, False, False)
    self.cc.handback = CameraHandback()

  def _out(self, send_lat, lfa_on=False):
    self.cc.send_lat = send_lat
    self.cc.handback.lka_window.lfa_on = lfa_on
    msgs = CcncCarController.update_ccnc(self.cc, self.cs, structs.CarControl())
    parser = CANParser(DBC_NAME, [("CCNC_0x161", 0)], 0)
    parser.update([(0, [next(m for m in msgs if m[0] == 0x161)])])
    return parser.vl["CCNC_0x161"], {m[0] for m in msgs}

  def test_camera_nudge_passes_its_dash_fields_and_the_mdps_copy_stops(self):
    out, sent = self._out(send_lat=False)
    self.assertEqual((out["LFA_ICON"], out["LKA_ICON"], out["LANELINE_LEFT"]), (0, 4, 4))
    self.assertNotIn(0xEA, sent)

  def test_openpilot_sending_lateral_owns_the_fields_and_the_mdps_copy(self):
    out, sent = self._out(send_lat=True)
    self.assertEqual((out["LFA_ICON"], out["LKA_ICON"], out["LANELINE_LEFT"]), (0, 3, 0))
    self.assertIn(0xEA, sent)

  def test_blocked_cars_lfa_is_grey_while_openpilot_is_off(self):
    self.assertEqual(self._out(send_lat=True, lfa_on=True)[0]["LFA_ICON"], LFA_GREY)
    self.assertEqual(self._out(send_lat=True, lfa_on=False)[0]["LFA_ICON"], LFA_OFF)

  def test_cruise_axis_is_not_handed_back(self):
    self.cs.msg_161.update({"SETSPEED": 2, "SETSPEED_HUD": 2, "SETSPEED_SPEED": 33})
    out, _ = self._out(send_lat=False)  # the camera's nudge steers, the cruise icon is still openpilot's: main on, standby
    self.assertEqual((out["SETSPEED"], out["SETSPEED_HUD"]), (1, 1))


class TestMainForward(unittest.TestCase):
  """The camera's CRUISE_BUTTONS copy (main-button engage): a short MAIN (ADAPTIVE_CRUISE_MAIN_BTN pulse) passes unchanged; the car's long MAIN
  (NORMAL_CRUISE_MAIN_BTN, openpilot's speed-limit follow) never reaches the camera, which gets a short MAIN in its place. With cruise main on it
  goes out at once (main off, as for a short press). From cruise main off it waits for the engine's speed limiter, which the long MAIN starts on
  the car side and which turns the camera's main off (route ab: main on 40 ms in, off again 30 ms later): the car is shown main on until the
  limiter is off, then the camera gets its short MAIN (ccnc.py LongMain)."""
  setUp = TestHandbackDash.setUp

  def _camera_main(self, signal, held_frames, total_frames):
    self.cc.send_lat = True
    buttons = _defaults("CRUISE_BUTTONS")
    seen = []
    for i in range(total_frames):
      self.cc.frame = i
      self.cs.cruise_buttons_msg = dict(buttons, **{signal: 1 if i < held_frames else 0})
      msgs = CcncCarController.update_ccnc(self.cc, self.cs, structs.CarControl())
      for m in msgs:
        if m[0] == 0x1CF and m[2] == self.cc.CAN.CAM:
          parser = CANParser(DBC_NAME, [("CRUISE_BUTTONS", 0)], m[2])
          parser.update([(0, [m])])
          vl = parser.vl["CRUISE_BUTTONS"]
          seen.append((i, vl["ADAPTIVE_CRUISE_MAIN_BTN"], vl["NORMAL_CRUISE_MAIN_BTN"]))
    return [i for i, a, _ in seen if a], [i for i, _, n in seen if n]

  def test_short_main_passes_unchanged(self):
    self.assertEqual(self._camera_main("ADAPTIVE_CRUISE_MAIN_BTN", 12, 40), ([0, 2, 4, 6, 8, 10], []))

  def test_long_main_reaches_the_camera_as_a_short_press(self):
    short, long = self._camera_main("NORMAL_CRUISE_MAIN_BTN", 147, 200)
    self.assertEqual(long, [])
    self.assertEqual(short, [0, 2, 4, 6, 8, 10])

  def _from_off(self, limiter, camera_rise_after=4, frames=60):
    """A long MAIN held from frame 0 with the camera's main off. limiter(i, shown) -> (request, on): the engine's limiter at frame i, shown =
    frames openpilot has shown the car main on so far. The camera's main rises camera_rise_after frames after its first short MAIN frame.
    Returns per frame (short MAIN to the camera, main shown to the car, 0x161 SETSPEED or None)."""
    self.cc.send_lat = True
    self.cs.main_cruise_enabled = False
    buttons = _defaults("CRUISE_BUTTONS")
    out, shown, short_start = [], 0, None
    for i in range(frames):
      self.cc.frame = i
      self.cs.speed_limiter_request, self.cs.speed_limiter_on = limiter(i, shown)
      if short_start is not None and i - short_start >= camera_rise_after:
        self.cs.main_cruise_enabled = True
      self.cs.cruise_buttons_msg = dict(buttons, NORMAL_CRUISE_MAIN_BTN=1)
      msgs = CcncCarController.update_ccnc(self.cc, self.cs, structs.CarControl())
      short = self.cc.long_main.short_main
      if short and short_start is None:
        short_start = i
      main = self.cc.main_shown(self.cs)
      shown += main
      setspeed = None
      for m in msgs:
        if m[0] == 0x1CF and m[2] == self.cc.CAN.CAM:
          parser = CANParser(DBC_NAME, [("CRUISE_BUTTONS", 0)], m[2])
          parser.update([(0, [m])])
          self.assertEqual(parser.vl["CRUISE_BUTTONS"]["ADAPTIVE_CRUISE_MAIN_BTN"], int(short))
          self.assertEqual(parser.vl["CRUISE_BUTTONS"]["NORMAL_CRUISE_MAIN_BTN"], 0)
        if m[0] == 0x161:
          parser = CANParser(DBC_NAME, [("CCNC_0x161", 0)], 0)
          parser.update([(0, [m])])
          setspeed = parser.vl["CCNC_0x161"]["SETSPEED"]
      out.append((short, main, setspeed))
    return out

  def test_long_main_from_off_clears_the_limiter_before_the_camera_gets_its_main(self):
    # route ab: the limiter's request 3 frames in, on 5 frames in, off 2 frames after the car first saw main on
    def limiter(i, shown):
      if shown >= 2:
        return False, False
      return (i >= 3, i >= 5)
    out = self._from_off(limiter)
    short = [i for i, (s, _, _) in enumerate(out) if s]
    main = [i for i, (_, m, _) in enumerate(out) if m]
    self.assertEqual(short, list(range(9, 21)))  # 2 frames after the limiter's off frame (frame 7), MAIN_PRESS_FRAMES long
    self.assertEqual(main[0], 5)  # shown from the limiter on, and on through the camera's own main (frame 13)
    self.assertEqual(main, list(range(5, 60)))
    self.assertEqual(out[5][2], 1)  # the dash shows main on (grey standby) with it

  def test_a_limiter_back_on_restarts_the_off_wait(self):
    def limiter(i, shown):
      if shown >= 2 and i != 8:
        return False, False
      return (i >= 3, i >= 5)
    short = [i for i, (s, _, _) in enumerate(self._from_off(limiter)) if s]
    self.assertEqual(short[0], 11)  # off at 7, on again at 8, off from 9: 2 frames after 9

  def test_no_limiter_the_camera_gets_its_main_after_the_wait(self):
    out = self._from_off(lambda i, shown: (False, False))
    short = [i for i, (s, _, _) in enumerate(out) if s]
    self.assertEqual(short, list(range(15, 27)))
    self.assertFalse(any(m for _, m, _ in out[:15]))  # no limiter: nothing shown before the short MAIN

  def test_a_limiter_that_stays_on_gets_the_short_main_at_the_timeout(self):
    out = self._from_off(lambda i, shown: (i >= 3, i >= 5), frames=80)
    short = [i for i, (s, _, _) in enumerate(out) if s]
    self.assertEqual(short, list(range(35, 47)))  # the pre-fix short MAIN at 350 ms: the camera's main comes on, the limiter is not left on
    main = [i for i, (_, m, _) in enumerate(out) if m]
    self.assertEqual(main, list(range(5, 80)))  # shown while waiting, then through the camera's own main


if __name__ == "__main__":
  unittest.main()
