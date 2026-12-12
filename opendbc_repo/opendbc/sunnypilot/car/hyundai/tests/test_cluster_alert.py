import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import structs
from opendbc.sunnypilot.car.hyundai import ccnc
from opendbc.sunnypilot.car.hyundai.cluster_alert import ClusterAlertCarController, CLUSTER_ALERT_HOLD_FRAMES

ClusterAlert = structs.CarControlSP.ClusterAlert
DBC = "hyundai_canfd_generated"

FAULT_VALUES = {"FAULT_FSS": 1, "FAULT_FCA": 2, "FAULT_LSS": 1, "FAULT_SCC": 1, "FAULT_LFA": 1, "FAULT_HDA": 2, "FAULT_DAS": 1, "FAULT_ESS": 1}


class FakePacker:
  def make_can_msg(self, name, bus, values):
    return name, dict(values)


class FakeCAN:
  ECAN = 0


CLUSTER_FIELDS_161 = [f"ALERTS_{i}" for i in range(1, 6)] + [f"SOUNDS_{i}" for i in range(1, 5)]


def stock_frames(**overrides):
  msg_161 = {"ALERTS_1": 0, "ALERTS_2": 0, "ALERTS_3": 0, "ALERTS_4": 0, "ALERTS_5": 0, "SOUNDS_1": 0, "SOUNDS_2": 0, "SOUNDS_3": 0,
             "SOUNDS_4": 0, "LFA_ICON": 0, "HDA_ICON": 0}
  msg_162 = {"VIBRATE": 0, **FAULT_VALUES}
  msg_161.update(overrides)
  return msg_161, msg_162


def run_ccnc(msg_161, msg_162, cluster_alert, long_control=False, enabled=False, break_chime_tail=False):
  """The 0x161 / 0x162 frames as CcncCarController.update_ccnc builds them: one camera frame (camera_frame) and one cue decision (cluster_cue)
  for both."""
  stock_161 = ccnc.camera_frame(msg_161, enabled, long_control)
  cue = ccnc.cluster_cue(stock_161, cluster_alert)
  out_161 = ccnc.create_ccnc_0x161(FakePacker(), FakeCAN(), 0, stock_161, enabled, False, False, long_control, False, False,
                                   structs.CarControl.HUDControl(), 0, 0.0, False, False, cue,
                                   out=structs.CarState(), cc=structs.CarControl(), break_chime_tail=break_chime_tail)[1]
  out_162 = ccnc.create_ccnc_0x162(FakePacker(), FakeCAN(), msg_162, enabled, long_control, False, False, False, 0.0, cue)[1]
  return out_161, out_162


class TestCcncClusterAlert(unittest.TestCase):
  def test_red_sets_text_chime_vibrate(self):
    out_161, out_162 = run_ccnc(*stock_frames(), ClusterAlert.red)
    self.assertEqual((out_161["ALERTS_3"], out_161["SOUNDS_3"], out_162["VIBRATE"]), (18, 5, 1))
    self.assertEqual((out_161["ALERTS_5"], out_161["SOUNDS_2"]), (0, 0))

  def test_green_sets_text_chime_vibrate(self):
    out_161, out_162 = run_ccnc(*stock_frames(), ClusterAlert.green)
    self.assertEqual((out_161["ALERTS_5"], out_161["SOUNDS_2"], out_162["VIBRATE"]), (11, 2, 1))
    self.assertEqual((out_161["ALERTS_3"], out_161["SOUNDS_3"]), (0, 0))

  def test_none_leaves_frames_untouched(self):
    for alert in (ClusterAlert.none, None):
      out_161, out_162 = run_ccnc(*stock_frames(), alert)
      self.assertEqual((out_161["ALERTS_3"], out_161["ALERTS_5"], out_162["VIBRATE"]), (0, 0, 0))

  def test_stock_alert_wins(self):
    any_alert = [{"ALERTS_1": 1}, {"ALERTS_1": 11}, {"ALERTS_1": 22}, {"ALERTS_2": 7}, {"ALERTS_2": 8}, {"ALERTS_2": 9}, {"ALERTS_2": 14},
                 {"ALERTS_2": 21}]
    cases = {
      ClusterAlert.red: any_alert + [{"ALERTS_3": 20}, {"SOUNDS_3": 3}],
      ClusterAlert.green: any_alert + [{"ALERTS_5": 3}, {"SOUNDS_2": 3}],
    }
    for alert, overrides_list in cases.items():
      for overrides in overrides_list:
        msg_161, msg_162 = stock_frames(**overrides)
        before = {k: msg_161[k] for k in CLUSTER_FIELDS_161}
        out_161, out_162 = run_ccnc(msg_161, msg_162, alert)
        self.assertEqual({k: out_161[k] for k in CLUSTER_FIELDS_161}, before, (alert, overrides))
        self.assertEqual(out_162["VIBRATE"], 0, (alert, overrides))

  def test_unrelated_stock_alert_does_not_block(self):
    # hands-on-wheel text lives in ALERTS_2 and is not a collision alert
    out_161, _ = run_ccnc(*stock_frames(ALERTS_2=1), ClusterAlert.red)
    self.assertEqual((out_161["ALERTS_2"], out_161["ALERTS_3"]), (1, 18))

  def test_break_chime_muted_only_in_its_tail(self):
    # "Consider taking a break": text and chime always; its chime keeps sounding ~30 s after the text, muted in that tail only
    out_161, _ = run_ccnc(*stock_frames(ALERTS_2=5, SOUNDS_2=3), ClusterAlert.none)
    self.assertEqual((out_161["ALERTS_2"], out_161["SOUNDS_2"]), (0, 0))
    out_161, _ = run_ccnc(*stock_frames(SOUNDS_2=3), ClusterAlert.none, break_chime_tail=True)
    self.assertEqual(out_161["SOUNDS_2"], 0)
    # the car's own "Leading vehicle is driving away" keeps its chime outside the tail
    out_161, _ = run_ccnc(*stock_frames(ALERTS_5=11, SOUNDS_2=2), ClusterAlert.none)
    self.assertEqual((out_161["ALERTS_5"], out_161["SOUNDS_2"]), (11, 2))

  def test_faults_untouched(self):
    for alert in (ClusterAlert.red, ClusterAlert.green):
      _, out_162 = run_ccnc(*stock_frames(), alert)
      for k, v in FAULT_VALUES.items():
        self.assertEqual(out_162[k], v)

  def test_cue_over_a_hidden_camera_lead_departure(self):
    # engaged with openpilot long, the camera's lead-departure alert (ALERTS_5 11) is hidden: our cue shows with its chime and vibration
    # (R1 2026-12-09 F1: 0x162 decided on the uncleared frame and did not vibrate)
    out_161, out_162 = run_ccnc(*stock_frames(ALERTS_5=11), ClusterAlert.green, long_control=True, enabled=True)
    self.assertEqual((out_161["ALERTS_5"], out_161["SOUNDS_2"], out_162["VIBRATE"]), (11, 2, 1))
    out_161, out_162 = run_ccnc(*stock_frames(ALERTS_5=11), ClusterAlert.red, long_control=True, enabled=True)
    self.assertEqual((out_161["ALERTS_3"], out_161["SOUNDS_3"], out_161["ALERTS_5"], out_162["VIBRATE"]), (18, 5, 0, 1))
    # not engaged the camera's alert is shown, and it owns ALERTS_5: no green cue, no vibration
    out_161, out_162 = run_ccnc(*stock_frames(ALERTS_5=11), ClusterAlert.green, long_control=True)
    self.assertEqual((out_161["ALERTS_5"], out_161["SOUNDS_2"], out_162["VIBRATE"]), (11, 0, 0))

  def test_stock_target_field_never_overwritten_in_long_and_non_long(self):
    # the stock frame decides, in long and non-long mode
    cases = [(ClusterAlert.red, {"ALERTS_3": 1}), (ClusterAlert.red, {"ALERTS_3": 9}), (ClusterAlert.red, {"SOUNDS_3": 5}),
             (ClusterAlert.green, {"ALERTS_5": 4}), (ClusterAlert.red, {"ALERTS_3": 20}),
             (ClusterAlert.green, {"ALERTS_5": 12})]
    for long_control in (False, True):
      for alert, overrides in cases:
        out_161, out_162 = run_ccnc(*stock_frames(**overrides), alert, long_control=long_control)
        field, our_value = ("ALERTS_3", 18) if alert == ClusterAlert.red else ("ALERTS_5", 11)
        self.assertNotEqual(out_161[field], our_value, (long_control, alert, overrides))
        self.assertEqual(out_162["VIBRATE"], 0, (long_control, alert, overrides))
        if not long_control:
          for k, v in overrides.items():
            self.assertEqual(out_161[k], v)

  def test_long_mode_sets_cue_when_stock_frame_is_clear(self):
    out_161, out_162 = run_ccnc(*stock_frames(), ClusterAlert.green, long_control=True)
    self.assertEqual((out_161["ALERTS_5"], out_161["SOUNDS_2"], out_162["VIBRATE"]), (11, 2, 1))

  def test_values_survive_dbc_packing(self):
    packer = CANPacker(DBC)
    out_161, out_162 = run_ccnc(*stock_frames(), ClusterAlert.red)
    parser = CANParser(DBC, [("CCNC_0x161", 0), ("CCNC_0x162", 0)], 0)
    for name, vals in (("CCNC_0x161", out_161), ("CCNC_0x162", out_162)):
      addr, dat, bus = packer.make_can_msg(name, 0, vals)
      parser.update([(0, [(addr, dat, bus)])])
    self.assertEqual((parser.vl["CCNC_0x161"]["ALERTS_3"], parser.vl["CCNC_0x161"]["SOUNDS_3"], parser.vl["CCNC_0x162"]["VIBRATE"]), (18, 5, 1))
    for k, v in FAULT_VALUES.items():  # the camera's real faults survive the re-sent frame
      self.assertEqual(parser.vl["CCNC_0x162"][k], v)
    out_161, out_162 = run_ccnc(*stock_frames(), ClusterAlert.green)
    for name, vals in (("CCNC_0x161", out_161), ("CCNC_0x162", out_162)):
      addr, dat, bus = packer.make_can_msg(name, 0, vals)
      parser.update([(0, [(addr, dat, bus)])])
    self.assertEqual((parser.vl["CCNC_0x161"]["ALERTS_5"], parser.vl["CCNC_0x161"]["SOUNDS_2"]), (11, 2))


class TestFork0x161(unittest.TestCase):
  # fork_0x161 runs after upstream's create_ccnc_0x161 body: lateral_dash must set every lateral field upstream sets (or upstream's value
  # reaches the car) and none of the fields upstream sets later in its body (or the order of the two writers decides)
  UPSTREAM_LATER_FIELDS = {"DAW_ICON", "ALERTS_2", "SOUNDS_2", "ALERTS_3", "SETSPEED", "SETSPEED_HUD", "SETSPEED_SPEED", "DISTANCE",
                           "DISTANCE_SPACING", "DISTANCE_LEAD", "DISTANCE_CAR", "HDA_ICON", "SLA_ICON", "NAV_ICON", "TARGET", "TARGET_DISTANCE"}

  def test_lateral_dash_owns_exactly_the_lateral_fields(self):
    msg_1b5 = {"Info_LftLnPosVal": -1.5, "Info_RtLnPosVal": 1.9, "Info_LftLnQualSta": 2, "Info_RtLnQualSta": 3}
    for lat_active in (True, False):
      for blinker in (False, True):
        for v_ego in (0.0, 12.0):
          cc, out = structs.CarControl(), structs.CarState()
          cc.leftBlinker, out.vEgo = blinker, v_ego
          keys = set(ccnc.lateral_dash(lat_active, structs.CarControl.HUDControl(), out, msg_1b5, cc))
          self.assertLessEqual(set(ccnc.UPSTREAM_LATERAL_161), keys, (lat_active, blinker, v_ego))
          self.assertFalse(keys & self.UPSTREAM_LATER_FIELDS, (lat_active, blinker, v_ego))


class TestClusterAlertLatch(unittest.TestCase):
  @staticmethod
  def cc_sp(alert):
    c = structs.CarControlSP()
    c.clusterAlert = alert
    return c

  def test_hold_then_clear(self):
    ctrl = ClusterAlertCarController()
    ctrl.update_cluster_alert(self.cc_sp(ClusterAlert.red), 100)
    self.assertEqual(ctrl.cluster_alert, ClusterAlert.red)
    for f in (101, 100 + CLUSTER_ALERT_HOLD_FRAMES - 1):  # request was one-shot, latch holds
      ctrl.update_cluster_alert(self.cc_sp(ClusterAlert.none), f)
      self.assertEqual(ctrl.cluster_alert, ClusterAlert.red)
    ctrl.update_cluster_alert(self.cc_sp(ClusterAlert.none), 100 + CLUSTER_ALERT_HOLD_FRAMES)
    self.assertEqual(ctrl.cluster_alert, ClusterAlert.none)

  def test_new_request_during_hold_is_ignored(self):
    ctrl = ClusterAlertCarController()
    ctrl.update_cluster_alert(self.cc_sp(ClusterAlert.red), 0)
    ctrl.update_cluster_alert(self.cc_sp(ClusterAlert.green), 10)
    self.assertEqual(ctrl.cluster_alert, ClusterAlert.red)


if __name__ == "__main__":
  unittest.main()
