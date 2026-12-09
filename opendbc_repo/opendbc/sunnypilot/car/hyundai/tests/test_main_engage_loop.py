"""
Controller -> simulated camera -> panda safety, closed loop for MAIN_BUTTON_ENGAGE: the driver's real MAIN press has to reach the camera through
the controller (the panda blocks the physical 0x1CF), the camera answers with its MainMode_ACC, and the panda and carstate engage from the pair.
"""

import unittest

from opendbc.can import CANPacker, CANParser
from opendbc.car import structs
from opendbc.car.hyundai.tests.gv70 import DBC_NAME, dbc_defaults as _defaults, gv70_controller, start_panda, stop_panda
from opendbc.safety.tests.common import CANPackerSafety
from opendbc.safety.tests.libsafety import libsafety_py
from opendbc.sunnypilot.car.hyundai.ccnc import CcncCarController

MAIN_STEP = 20_000  # us per controller frame pair


class TestMainEngageLoop(unittest.TestCase):
  def setUp(self):
    self.cp, self.cp_sp, self.cc, self.cs = gv70_controller()
    self.cs.out = structs.CarState(vEgo=20.0, vCruiseCluster=100.0)
    self.cs.mdps = {"MDPS_ADASAciActvSta_Lv2": 1}
    self.cs.lfa_alt = {"COUNTER": 100, "ADAS_ActvACILvl2Sta": 2}
    self.cs.cruise_info = {"COUNTER": 50, "MainMode_ACC": 0}
    self.cs.msg_161, self.cs.msg_162 = _defaults("CCNC_0x161"), _defaults("CCNC_0x162")
    self.cs.cruise_buttons_msg = _defaults("CRUISE_BUTTONS")

    self.safety = start_panda(self.cp, self.cp_sp)
    self.safety.set_timer(0)
    self.packer = CANPackerSafety(DBC_NAME)
    self.packer_car = CANPacker(DBC_NAME)

    self.cam_main = False
    self.cam_seen_main_btn = False
    self.t = 0
    self.frame = 0
    self.engage_requests = 0
    self.sent_main_pulses = 0

  def tearDown(self):
    stop_panda(self)

  def _camera_sends_main(self):
    self.safety.safety_rx_hook(self.packer.make_can_msg_safety("SCC_CONTROL", 2, {"MainMode_ACC": int(self.cam_main)}))

  def _step(self, driver_main: bool):
    """One controller frame pair: the driver's physical frame on bus 0, the controller's frames, the camera's reaction."""
    self.t += MAIN_STEP
    self.safety.set_timer(self.t)
    self.cs.cruise_buttons_msg = {**_defaults("CRUISE_BUTTONS"), "ADAPTIVE_CRUISE_MAIN_BTN": int(driver_main)}
    self.safety.safety_rx_hook(self.packer.make_can_msg_safety("CRUISE_BUTTONS", 0, {"ADAPTIVE_CRUISE_MAIN_BTN": int(driver_main)}))

    for _ in range(2):
      self.cc.frame = self.frame
      self.frame += 1
      for addr, dat, bus in CcncCarController.update_ccnc(self.cc, self.cs, structs.CarControl()):
        if (addr, bus) != (0x1CF, 2):
          continue
        # the frame passes the panda tx checks and the (simulated) camera sees it
        self.assertTrue(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
        parser = CANParser(DBC_NAME, [("CRUISE_BUTTONS", 0)], 2)
        parser.update([(self.t, [(addr, dat, bus)])])
        main_btn = bool(parser.vl["CRUISE_BUTTONS"]["ADAPTIVE_CRUISE_MAIN_BTN"])
        self.sent_main_pulses += main_btn and not driver_main
        if main_btn and not self.cam_seen_main_btn:
          self.cam_main = not self.cam_main  # the camera toggles its main state on a press
          self._camera_sends_main()
        self.cam_seen_main_btn = main_btn

    # carstate side of the same frame: the camera's main and the driver's press
    self.engage_requests += self.cs.update_camera_main(self.cam_main, driver_main)

  def _hold_main(self, frames):
    for _ in range(frames):
      self._step(True)
    self._step(False)

  def test_driver_press_reaches_the_camera_and_engages(self):
    self._hold_main(10)
    self.assertTrue(self.cam_main)
    self.assertTrue(self.safety.get_acc_main_on())
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertEqual(self.engage_requests, 1)  # carstate and panda agree

  def test_second_press_switches_the_camera_off(self):
    self._hold_main(10)
    self._hold_main(10)
    self.assertFalse(self.cam_main)
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertFalse(self.safety.get_acc_main_on())

  def test_no_synthetic_main_pulses(self):
    # camera main on after a press, driver idle: nothing is sent that would toggle it off
    self._hold_main(10)
    for _ in range(300):
      self._step(False)
    self.assertEqual(self.sent_main_pulses, 0)
    self.assertTrue(self.cam_main)

  def test_other_buttons_are_the_drivers(self):
    self.cs.cruise_buttons_msg = {**_defaults("CRUISE_BUTTONS"), "CRUISE_BUTTONS": 4}
    msgs = CcncCarController.update_ccnc(self.cc, self.cs, structs.CarControl())
    dat = next(m[1] for m in msgs if m[0] == 0x1CF)
    parser = CANParser(DBC_NAME, [("CRUISE_BUTTONS", 0)], 2)
    parser.update([(1, [(0x1CF, dat, 2)])])
    self.assertEqual(parser.vl["CRUISE_BUTTONS"]["CRUISE_BUTTONS"], 4)

  def _long_main(self, limiter_start=(3, 5), sticky=False, frames=120, camera_drops=0, camera_delay=0):
    """A long MAIN held from the camera's current main state (off unless a test turned it on) through the whole CarController.update, with a
    simulated engine limiter (EMS_01_10ms 0xB5): its request limiter_start[0] frames and its on state limiter_start[1] frames into the press,
    off once the car has had two SCC_CONTROL frames with MainMode_ACC=1 while it is on (route ab; from main on it stays on, f6 31:44.9) or,
    sticky, only once the camera's main is on. Every SCC_CONTROL and CRUISE_BUTTONS copy must pass the panda. The camera drops its first
    camera_drops short MAIN presses (b2 17:26.0, b3 3:22.5) and answers the others camera_delay frames late.
    Returns the controller frames of the camera's short MAIN."""
    self.cs.main_cruise_enabled = self.cam_main
    scc_main_frames, limiter_off, short_frames, toggle_at = 0, False, [], []
    CC = structs.CarControl().as_reader()
    for i in range(frames):
      driver_main = i < 100
      if i % 2 == 0:
        self.t += MAIN_STEP
        self.safety.set_timer(self.t)
        self.safety.safety_rx_hook(self.packer.make_can_msg_safety("CRUISE_BUTTONS", 0, {"NORMAL_CRUISE_MAIN_BTN": int(driver_main)}))
      limiter_off |= (self.cam_main if sticky else scc_main_frames >= 2)
      self.cs.speed_limiter_request = not limiter_off and i >= limiter_start[0]
      self.cs.speed_limiter_on = not limiter_off and i >= limiter_start[1]
      self.cs.cruise_buttons_msg = {**_defaults("CRUISE_BUTTONS"), "NORMAL_CRUISE_MAIN_BTN": int(driver_main)}
      self.cc.frame = i
      _, sends = self.cc.update(CC, structs.CarControlSP(), self.cs, 0)
      for addr, dat, bus in sends:
        if addr == 0x1A0:
          self.assertTrue(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
          parser = CANParser(DBC_NAME, [("SCC_CONTROL", 0)], bus)
          parser.update([(self.t, [(addr, dat, bus)])])
          scc_main_frames += parser.vl["SCC_CONTROL"]["MainMode_ACC"] == 1 and self.cs.speed_limiter_on
        elif (addr, bus) == (0x1CF, 2):
          self.assertTrue(self.safety.safety_tx_hook(libsafety_py.make_CANPacket(addr, bus, dat)))
          parser = CANParser(DBC_NAME, [("CRUISE_BUTTONS", 0)], 2)
          parser.update([(self.t, [(addr, dat, bus)])])
          main_btn = bool(parser.vl["CRUISE_BUTTONS"]["ADAPTIVE_CRUISE_MAIN_BTN"])
          short_frames += [i] if main_btn else []
          if main_btn and not self.cam_seen_main_btn:
            if camera_drops:
              camera_drops -= 1
            else:
              toggle_at.append(i + camera_delay)
          self.cam_seen_main_btn = main_btn
      if i in toggle_at:
        self.cam_main = not self.cam_main  # the camera toggles its main state on a press
        self._camera_sends_main()
      self.cs.main_cruise_enabled = self.cam_main
      if i % 2 == 1:
        self.engage_requests += self.cs.update_camera_main(self.cam_main, driver_main)
    return short_frames

  @staticmethod
  def _runs(frames):
    """(first, last) controller frame of each short MAIN (one CRUISE_BUTTONS copy every second frame)."""
    runs = []
    for f in frames:
      if runs and f - runs[-1][1] <= 2:
        runs[-1][1] = f
      else:
        runs.append([f, f])
    return [tuple(r) for r in runs]

  def _assert_engaged(self):
    self.assertTrue(self.cam_main)
    self.assertTrue(self.safety.get_acc_main_on())
    self.assertTrue(self.safety.get_controls_allowed())
    self.assertEqual(self.engage_requests, 1)

  def test_long_main_from_off_clears_the_limiter_then_engages(self):
    short = self._long_main()
    # limiter on at 5, SCC_CONTROL MainMode_ACC=1 at frames 6 and 8 (show_main one frame late), limiter off at 9, still off at 11: the short
    # MAIN at 12 (b2 / b3: the camera drops a short MAIN 6 ms after the limiter's off frame)
    self.assertEqual(self._runs(short), [(12, 22)])
    self._assert_engaged()

  def test_limiter_already_on_at_the_press(self):
    short = self._long_main(limiter_start=(0, 0))
    self.assertLess(short[0], 15)
    self._assert_engaged()

  def test_limiter_stuck_on_gets_the_short_main_at_the_timeout(self):
    short = self._long_main(sticky=True)
    self.assertEqual(short[0], 36)  # LONG_MAIN_TIMEOUT_FRAMES (frame 35), on the next CRUISE_BUTTONS copy (even frames)
    self._assert_engaged()
    self.assertFalse(self.cs.speed_limiter_on)  # the camera's main is on, so the engine's limiter is off

  def test_dropped_short_main_gets_one_retry_inside_the_engage_window(self):
    short = self._long_main(camera_drops=1)
    self.assertEqual(self._runs(short), [(12, 22), (30, 40)])  # retry LONG_MAIN_RETRY_FRAMES after the first started (frame 11)
    self._assert_engaged()  # 0.3 s after the press: carstate and panda still pair it with the driver's long MAIN

  def test_never_more_than_one_retry(self):
    short = self._long_main(camera_drops=2)
    self.assertEqual(len(self._runs(short)), 2)
    self.assertFalse(self.cam_main)
    self.assertEqual(self.engage_requests, 0)

  def test_late_camera_answer_before_the_retry_is_due_gets_no_retry(self):
    # first short MAIN 12-22 (start 11), retry due at 29: an answer 160 ms late is seen at 29, so no retry starts
    short = self._long_main(camera_delay=16)
    self.assertEqual(self._runs(short), [(12, 22)])
    self._assert_engaged()

  def test_late_camera_answer_after_the_retry_started_stops_it_before_it_goes_out(self):
    # 170 ms late: the retry has started (frame 29) when the answer is seen (frame 30), but its first frame (30, even) is not sent yet
    short = self._long_main(camera_delay=17)
    self.assertEqual(self._runs(short), [(12, 22)])
    self._assert_engaged()

  def test_late_camera_answer_after_the_retry_went_out_turns_the_main_off(self):
    # 180 ms late (the camera answered in 14-43 ms on 35 presses): the retry's first frame (30) reached the camera before its main was seen,
    # and a main seen later can be the retry's own answer, so the retry is held; the camera toggles the main off again. Pinned so a
    # LONG_MAIN_RETRY_FRAMES change cannot move this edge unnoticed
    short = self._long_main(camera_delay=18)
    self.assertEqual(self._runs(short), [(12, 22), (30, 40)])
    self.assertFalse(self.cam_main)

  def test_no_retry_after_the_timeout(self):
    # the timeout's short MAIN (frame 35) is too late for a retry the camera could still answer inside the 0.5 s engage window
    short = self._long_main(sticky=True, camera_drops=1)
    self.assertEqual(self._runs(short), [(36, 46)])
    self.assertFalse(self.cam_main)
    self.assertEqual(self.engage_requests, 0)

  def test_long_main_from_standby_turns_cruise_off_and_clears_the_limiter(self):
    # f6 31:44.9, 107 11:28.3: openpilot in standby (main on, not engaged), a long MAIN: the camera gets the short MAIN at once and turns its
    # main off 30-40 ms in, the engine's limiter comes on at 50 ms and stayed on 17.7 s / 3.8 s, until the driver's next MAIN (which the camera
    # dropped). The car is shown main on while it is up (frames 6 and 8), so it goes off at 9: cruise off, no limiter, nothing engaged
    self._hold_main(10)
    self.safety.set_controls_allowed(False)
    self.engage_requests = 0
    short = self._long_main(camera_delay=3)
    self.assertEqual(self._runs(short), [(0, 10)])
    self.assertFalse(self.cam_main)
    self.assertFalse(self.cs.speed_limiter_on)
    self.assertFalse(self.safety.get_acc_main_on())
    self.assertFalse(self.safety.get_controls_allowed())
    self.assertEqual(self.engage_requests, 0)


if __name__ == "__main__":
  unittest.main()
