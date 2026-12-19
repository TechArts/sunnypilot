from types import SimpleNamespace

import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.lib.map_signals import LIGHT
from openpilot.sunnypilot.selfdrive.traffic_light import approach as ap
from openpilot.sunnypilot.selfdrive.traffic_light import light_colour as lc
from openpilot.sunnypilot.selfdrive.traffic_light import traffic_lightd as tld
from openpilot.sunnypilot.selfdrive.traffic_light.tests.test_light_colour import GREEN, RED, nv12
from openpilot.sunnypilot.selfdrive.traffic_light.tests.test_traffic_lightd import FakeClient, FakePM

W, H = 1344, 760  # os04c10
AMBER = (255, 185, 0)
F, CX, CY = 1141.5, 672.0, 380.0
LEVEL = (0.0, 0.0, 0.0)


def pixel(x: float, y: float, h: float, cam_h: float = ap.CAM_H) -> tuple[int, int]:
  """Chroma px (half the full resolution) of a point x m ahead, y m right (the device frame), h m above the road, for a level camera."""
  return int(round((CX + F * y / x) / 2)), int(round((CY - F * (h - cam_h) / x) / 2))


def frame(lamps, r: int = 1) -> SimpleNamespace:
  """lamps: ((u, v) chroma px, colour), each a (2r + 1)-px square."""
  half = np.full((H // 2, W // 2, 3), 20, np.uint8)
  for (u, v), colour in lamps:
    half[v - r:v + r + 1, u - r:u + r + 1] = colour
  data, stride, uv_offset = nv12(np.kron(half, np.ones((2, 2, 1), np.uint8)))
  return SimpleNamespace(data=data, width=W, height=H, stride=stride, uv_offset=uv_offset)


SIGNAL = pixel(60.0, 0.0, 5.5)  # the signal head over the lane, 60 m ahead
TAIL_LIGHT = pixel(25.0, 0.0, 0.8)  # a car ahead's brake light
STREETLIGHT = pixel(60.0, -15.0, 5.5)  # an amber streetlight 15 m to the left at the same distance
PX_M = ap.px_per_m(60.0, tld.intrinsics_for(W), 0.5)  # chroma px per m at the signal


class TestWindow(OpenpilotTestCase):
  def box(self, d=60.0, y_path=0.0, rpy=LEVEL, cam_h=ap.CAM_H):
    return ap.window_box(d, y_path, rpy, cam_h, tld.intrinsics_for(W), 0.5)

  def inside(self, box, uv):
    return box[0] <= uv[0] <= box[2] and box[1] <= uv[1] <= box[3]

  def test_the_window_holds_the_signal_and_not_the_streetlight_or_tail_light(self):
    b = self.box()
    assert self.inside(b, SIGNAL)
    assert not self.inside(b, STREETLIGHT)
    assert not self.inside(b, TAIL_LIGHT)

  def test_the_window_follows_the_path(self):
    # a curve: the model's path 12 m to the left at the line puts the streetlight's spot in and the lane's out
    b = self.box(y_path=-12.0)
    assert self.inside(b, STREETLIGHT) and not self.inside(b, pixel(60.0, 5.0, 5.5))

  def test_pitch_moves_the_window(self):
    # the camera pitched 2 deg down (calibration): the scene moves up in the frame, and so must the window
    assert self.box(rpy=(0.0, np.radians(2.0), 0.0))[1] < self.box()[1] - 10

  def test_the_window_grows_as_the_light_nears(self):
    far, near = self.box(d=150.0), self.box(d=30.0)
    assert (near[2] - near[0]) > 2 * (far[2] - far[0])

  def test_nv12_box_matches_the_full_conversion(self):
    f = frame([(SIGNAL, AMBER)])
    full = lc.nv12_top_rgb(f.data, f.width, f.height, f.stride, f.uv_offset)
    x0, y0 = SIGNAL[0] - 5, SIGNAL[1] - 5
    sub = lc.nv12_box_rgb(f.data, f.stride, f.uv_offset, (x0, y0, x0 + 10, y0 + 10))
    assert np.abs(sub.astype(int) - full[y0:y0 + 10, x0:x0 + 10].astype(int)).max() <= 1

  def test_colours(self):
    scale = (W // 2) / lc.SCALE_REF_W
    rgb = np.full((40, 40, 3), 20, np.uint8)
    rgb[5:8, 5:8], rgb[20:23, 20:23] = AMBER, RED
    c = ap.window_counts(rgb, scale, PX_M)
    assert (c['amber'], c['red'], c['green']) == (1, 1, 0)
    assert ap.frame_state(c) == ap.AMBER
    assert ap.frame_state({'red': 1, 'amber': 1, 'green': 1}) == ap.GREEN  # a red or yellow turn arrow beside a green through light

  def test_a_sunlit_sign_is_not_amber_and_a_teal_lamp_is_green(self):
    scale = (W // 2) / lc.SCALE_REF_W
    rgb = np.full((40, 40, 3), 20, np.uint8)
    rgb[5:8, 5:8] = (190, 150, 40)  # a yellow sign in the sun: amber hue and saturation, not a lamp's brightness
    rgb[20:23, 20:23] = (0, 220, 220)  # a green lamp at the teal end of its hue
    rgb[30:33, 5:8] = (140, 215, 230)  # blue sky at the same hue
    c = ap.window_counts(rgb, scale, PX_M)
    assert c is not None and (c['amber'], c['red'], c['green']) == (0, 0, 1)
    assert ap.frame_state(c) == ap.GREEN

  def test_sunlit_trim_and_yellow_paint_do_not_outvote_a_red(self):
    # 14d 11:19-11:25, low sun: the corner building's pale trim and lemon-yellow sign are as bright as a lamp and outnumbered the red head
    scale = (W // 2) / lc.SCALE_REF_W
    rgb = np.full((60, 80, 3), 20, np.uint8)
    rgb[5:8, 5:8] = RED
    rgb[20:24, 5:15], rgb[20:24, 30:40] = (230, 190, 51), (240, 215, 110)  # trim: s 0.78 hue 46.6 (pale, amber hue); s 0.54 hue 48.5
    rgb[40:50, 30:34] = (250, 220, 0)  # yellow paint, s 1, hue 53
    c = ap.window_counts(rgb, scale, PX_M)
    assert c is not None and (c['amber'], c['red']) == (0, 1)
    assert ap.frame_state(c) == ap.RED

  def test_a_lit_amber_lamp_still_counts(self):
    scale = (W // 2) / lc.SCALE_REF_W
    rgb = np.full((60, 80, 3), 20, np.uint8)
    rgb[5:8, 5:8], rgb[20:23, 20:23] = AMBER, RED
    rgb[40:44, 40:43] = (250, 200, 40)  # a daytime amber lamp, hue 46, s 0.84
    rgb[50:52, 60:62] = (240, 215, 40)  # a far amber lamp, 2 x 2 chroma px: too few to read its hue (here 52)
    c = ap.window_counts(rgb, scale, PX_M)
    assert c is not None and (c['amber'], c['red']) == (3, 1)

  def test_a_lit_window_is_not_read(self):
    # a sunset sky filling the window near the light: no read (and no flood fill over it)
    scale = (W // 2) / lc.SCALE_REF_W
    rgb = np.full((162, 672, 3), AMBER, np.uint8)
    assert ap.window_counts(rgb, scale, PX_M) is None


class TestApproachTracker(OpenpilotTestCase):
  def test_a_change_needs_two_frames_and_a_gap_is_held(self):
    tr = ap.ApproachTracker()
    amber, green = {'red': 0, 'amber': 1, 'green': 0}, {'red': 0, 'amber': 0, 'green': 1}
    assert tr.update(0.0, green) == ap.NONE
    assert tr.update(0.2, green) == ap.GREEN
    assert tr.update(0.4, amber) == ap.GREEN  # one frame
    assert tr.update(0.6, amber) == ap.AMBER
    assert tr.update(1.0, None) == ap.AMBER  # out of view for 0.4 s
    assert tr.update(1.8, None) == ap.NONE

  def test_a_red_does_not_turn_amber(self):
    # route 140 at night: in the last 15-30 m streetlights come into the window beside the three heads still lit red
    tr = ap.ApproachTracker()
    red, streetlight = {'red': 3, 'amber': 0, 'green': 0}, {'red': 3, 'amber': 1, 'green': 0}
    assert tr.update(0.0, red) == ap.NONE
    assert tr.update(0.2, red) == ap.RED
    assert tr.update(0.4, streetlight) == ap.RED
    assert tr.update(0.6, streetlight) == ap.RED
    more_amber = {'red': 3, 'amber': 4, 'green': 0}  # 13f 4:22.7: four lamps read amber at 14 m beside the three red heads
    assert ap.frame_state(more_amber) == ap.AMBER
    assert [tr.update(0.8 + 0.2 * k, more_amber, 20.0 - k) for k in range(3)] == [ap.RED] * 3
    assert ap.frame_state(streetlight) == ap.RED  # route 140 0:47: the window opens 22 m out on three reds and a streetlight

  def test_after_green_and_at_the_next_light_amber_reads(self):
    red, green, amber = {'red': 2, 'amber': 0, 'green': 0}, {'red': 0, 'amber': 0, 'green': 2}, {'red': 0, 'amber': 2, 'green': 0}
    tr = ap.ApproachTracker()
    states = [tr.update(0.2 * k, f, 100.0 - k) for k, f in enumerate([red] * 2 + [green] * 2 + [amber] * 2)]
    assert states[-1] == ap.AMBER  # red -> green -> amber
    tr = ap.ApproachTracker()
    tr.update(0.0, red, 10.0)
    tr.update(0.2, red, 8.0)
    assert [tr.update(0.4 + 0.2 * k, amber, 150.0 - k) for k in range(2)] == [ap.RED, ap.AMBER]  # the next light, the last red held over


class TestStopRead(OpenpilotTestCase):
  """The stop read with the calibration and the radar lead (traffic_lightd's view): stopped 5.5 m behind a lead."""
  LEAD = (5.5, 0.0)
  TAIL = pixel(7.0, 0.6, 1.1)  # the lead's tail lamp, below the horizon line
  CAB = pixel(7.0, 0.0, 1.8)  # a pickup's cab brake lamp, above the horizon line inside the lead's box
  OVER_ROOF = pixel(40.0, 0.0, 3.5)  # a far head seen over the lead's roof
  UNDER_ROOF = pixel(40.0, 0.0, 3.2)  # its green lamp
  MAST = pixel(30.0, -4.0, 5.5)  # a mast-arm head above the lead

  def read(self, frames, lead=LEAD, leads=None):
    """leads: the radar lead of each frame (lead for all of them without it)."""
    pm, client = FakePM(), FakeClient(frames)
    d = tld.TrafficLightD(client, pm, (W // 2) / lc.SCALE_REF_W, tld.intrinsics_for(W))
    for k, ld in enumerate(leads or [lead] * len(frames)):
      d.step(0.0, k * 0.25, None, tld.View(LEVEL, ap.CAM_H, ld))
    return pm.sent[-1].trafficLightSP

  def test_a_leads_lamps_are_not_a_red_light(self):
    lamps = frame([(self.TAIL, RED), (self.CAB, RED)])
    assert self.read([lamps] * 12).state == lc.NO_RED
    assert self.read([lamps] * 12, lead=None).state == lc.RED  # no lead: the cab lamp could be a far head
    assert self.read([frame([(self.TAIL, RED)])] * 12, lead=None).state == lc.NO_RED  # below the horizon line: never a signal's
    assert self.read([frame([(self.TAIL, RED), (self.CAB, RED), (self.MAST, RED)])] * 12).state == lc.RED

  def test_the_lead_box_follows_the_leads_side(self):
    lamp = frame([(pixel(7.0, -2.0, 1.8), RED)])  # a high brake lamp 2 m left
    assert self.read([lamp] * 12, lead=(5.5, 2.0)).state == lc.NO_RED  # radar yRel + left: the lead is there
    assert self.read([lamp] * 12, lead=(5.5, -2.0)).state == lc.RED  # the lead on the right: this lamp is not its

  def test_a_head_the_lead_uncovers_makes_the_stop_red(self):
    # second in the queue at a red: the head 42 m out, 5 m up, inside the box of a lead 4 m ahead for the first 2 s; the lead moves up
    # to 8 m and turns off while the head stays lit (115 1:50: the lead turns right on red)
    head = frame([(pixel(42.0, 0.0, 5.0), RED)])
    near, up, gone = [(4.0, 0.0)] * 10, [(8.0, 0.0)] * 2, [None] * 3
    tl = self.read([head] * 15, leads=near + up + gone)
    assert tl.state == lc.RED and tl.redHeads == 1
    assert self.read([head] * 12, leads=near + up).state == lc.NO_RED  # two frames are not enough: the radar can drop a stopped lead

  def test_the_leads_lamp_driving_off_does_not_make_the_stop_red(self):
    lamp, empty = frame([(self.CAB, RED)]), frame([])
    tl = self.read([lamp] * 10 + [empty] * 5, leads=[self.LEAD] * 10 + [None] * 5)
    assert tl.state == lc.NO_RED and tl.redHeads == 1  # its heads were behind the lead: red_hold at a mapped light still counts them

  def test_a_boxed_head_turns_green(self):
    # the only red head is over the lead's roof (noRed, redHeads 1): its green comes on under it, with the lead staying or driving off
    red, green = frame([(self.OVER_ROOF, RED)]), frame([(self.UNDER_ROOF, GREEN)])
    tl = self.read([red] * 12 + [green] * 2)
    assert tl.state == lc.GREEN and tl.redHeads == 1
    tl = self.read([red] * 12 + [green] * 3, leads=[self.LEAD] * 12 + [(9.0, 0.0), (14.0, 0.0), None])
    assert tl.state == lc.GREEN

  def test_a_head_over_the_leads_roof_still_turns_green(self):
    red = frame([(self.OVER_ROOF, RED), (self.MAST, RED)])
    green = frame([(self.UNDER_ROOF, GREEN), (self.MAST, RED)])
    tl = self.read([red] * 12 + [green] * 2)
    assert tl.state == lc.GREEN and tl.redHeads == 2


class TestApproachDaemon(OpenpilotTestCase):
  def daemon(self, frames):
    self.pm, self.client = FakePM(), FakeClient(frames)
    return tld.TrafficLightD(self.client, self.pm, (W // 2) / lc.SCALE_REF_W, tld.intrinsics_for(W))

  def test_a_yellow_signal_among_streetlights_reads_amber(self):
    f = frame([(SIGNAL, AMBER), (STREETLIGHT, AMBER), (TAIL_LIGHT, RED)])
    d = self.daemon([f] * 3)
    a = tld.Approach(60.0, 0.0, LEVEL, ap.CAM_H)
    for k in range(3):
      d.step(15.0, k * 0.2, a)
    tl = self.pm.sent[-1].trafficLightSP
    assert (tl.windowAmber, tl.windowRed, tl.windowGreen) == (1, 0, 0)
    assert tl.approachState == ap.AMBER and tl.approachDistance == 60.0
    assert tl.state == lc.NONE  # the stop tracker is off while moving

  def test_a_gold_decoration_wider_than_a_lamp_is_not_amber(self):
    # sunlit gold street decorations at a light 100 m out: an amber blob 7 px (1.2 m) across, where a lit lamp's is 3 px (0.5 m)
    a = tld.Approach(100.0, 0.0, LEVEL, ap.CAM_H)
    at = pixel(100.0, 0.0, 5.5)
    for r, want in ((1, ap.AMBER), (3, ap.NONE)):
      d = self.daemon([frame([(at, AMBER)], r)] * 2)
      d.step(15.0, 0.0, a)
      d.step(15.0, 0.2, a)
      tl = self.pm.sent[-1].trafficLightSP
      assert (tl.approachState, tl.windowAmber) == (want, int(want == ap.AMBER)), r

  def test_green_reads_green_and_no_approach_reads_nothing(self):
    d = self.daemon([frame([(SIGNAL, GREEN)])] * 2)
    a = tld.Approach(60.0, 0.0, LEVEL, ap.CAM_H)
    d.step(15.0, 0.0, a)
    d.step(15.0, 0.2, a)
    assert self.pm.sent[-1].trafficLightSP.approachState == ap.GREEN
    d.step(15.0, 0.4, None)
    assert self.client.reads == 2 and d.approach.state == ap.NONE

  def test_approach_of_needs_a_mapped_light_in_range(self):
    model = SimpleNamespace(position=SimpleNamespace(x=[0.0, 100.0], y=[0.0, 10.0]))
    cal = SimpleNamespace(rpyCalib=[0.0, 0.01, 0.0], height=[1.3])

    def sm(kind, dist, valid=True):
      return {'longitudinalPlanSP': SimpleNamespace(waitForGreen=SimpleNamespace(mapValid=valid, mapAheadKind=kind, mapAheadDistance=dist)),
              'modelV2': model, 'extrinsicsCalibration': cal}

    a = tld.approach_of(sm(LIGHT, 50.0))
    assert a == tld.Approach(50.0, 5.0, (0.0, 0.01, 0.0), 1.3)
    assert tld.approach_of(sm(LIGHT, 250.0)) is None
    assert tld.approach_of(sm(LIGHT, 50.0, valid=False)) is None
    assert tld.approach_of(sm(-1, 50.0)) is None
