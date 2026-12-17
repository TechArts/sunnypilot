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
