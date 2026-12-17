import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.traffic_light import light_colour as lc
from openpilot.system.camerad.cameras.nv12_info import get_nv12_info

W, H = 526, 330
RED, GREEN, SKY = (255, 40, 30), (40, 255, 170), (110, 170, 255)


def image(lamps=(), background=(20, 20, 20)) -> np.ndarray:
  img = np.zeros((H, W, 3), np.uint8)
  img[:] = background
  for x, y, colour in lamps:
    img[y - 2:y + 3, x - 2:x + 3] = colour
  return img


def nv12(rgb: np.ndarray) -> tuple[np.ndarray, int, int]:
  """(data, stride, uv_offset) of an RGB image as camerad's NV12: BT.601 limited range (common/yuv.cc decodes it), the standard
  integer forward transform with a 2 x 2 chroma box filter, in camerad's padded layout (the sim's rgb_to_nv12 halves the chroma gain)."""
  h, w = rgb.shape[:2]
  stride, y_height, _, size = get_nv12_info(w, h)
  r, g, bl = (rgb[..., k].astype(np.int32) for k in range(3))
  y = ((66 * r + 129 * g + 25 * bl + 128) >> 8) + 16
  rs, gs, bs = ((c[0::2, 0::2] + c[0::2, 1::2] + c[1::2, 0::2] + c[1::2, 1::2] + 2) >> 2 for c in (r, g, bl))
  u = ((-38 * rs - 74 * gs + 112 * bs + 128) >> 8) + 128
  v = ((112 * rs - 94 * gs - 18 * bs + 128) >> 8) + 128
  data = np.zeros(size, np.uint8)
  data[:h * stride].reshape(h, stride)[:, :w] = y.clip(0, 255)
  uvp = data[stride * y_height:stride * (y_height + h // 2)].reshape(h // 2, stride)
  uvp[:, 0:w:2], uvp[:, 1:w:2] = u.clip(0, 255), v.clip(0, 255)
  return data, stride, stride * y_height


def b(colour, x, y):
  return lc.Blob(colour, float(x), float(y), 9)


def above_horizon(img: np.ndarray) -> np.ndarray:
  return img[:int(img.shape[0] * lc.ROI_Y)]


class TestBlobs(OpenpilotTestCase):
  def test_red_and_green_lamps(self):
    found = lc.blobs_in(above_horizon(image([(100, 60, RED), (300, 80, GREEN)])))
    assert {(f.colour, round(f.x), round(f.y)) for f in found} == {('red', 100, 60), ('green', 300, 80)}

  def test_blue_sky_is_not_green(self):
    assert lc.blobs_in(above_horizon(image([(100, 60, SKY)], background=(150, 190, 240)))) == []

  def test_scaled_frame_keeps_the_area_limits(self):
    big = np.kron(image([(100, 60, RED)]), np.ones((2, 2, 1), np.uint8))
    found = lc.blobs_in(above_horizon(big), scale=2.0)
    assert len(found) == 1 and found[0].colour == 'red'

  def test_too_much_lit_is_unreadable(self):
    assert lc.blobs_in(above_horizon(image(background=RED))) is None

  def test_nv12_top_rgb_decodes_camerad_frames(self):
    rgb = np.kron(image([(100, 60, RED), (300, 80, GREEN)], background=(90, 120, 160)), np.ones((2, 2, 1), np.uint8))
    h, w = rgb.shape[:2]
    data, stride, uv_offset = nv12(rgb)
    top = lc.nv12_top_rgb(data, w, h, stride, uv_offset)
    assert top.shape == (int(h * lc.ROI_Y) // 2, w // 2, 3)
    want = rgb[:top.shape[0] * 2:2, ::2].astype(np.int32)
    assert np.abs(top.astype(np.int32) - want).max() <= 3
    assert {f.colour for f in lc.blobs_in(top)} == {'red', 'green'}

  def test_states_match_the_message_enum(self):
    from openpilot.cereal import custom
    S = custom.TrafficLightSP.State
    assert (lc.NONE, lc.COLLECTING, lc.NO_RED, lc.RED, lc.GREEN, lc.AMBER) == (S.none, S.collecting, S.noRed, S.red, S.green, S.amber)


class TestLightTracker(OpenpilotTestCase):
  def run_frames(self, tracker, frames, t0=0.0, dt=0.2):
    state = None
    for n, f in enumerate(frames):
      state = tracker.update(t0 + n * dt, f)
    return state

  def test_red_then_green_under_it(self):
    tr = lc.LightTracker()
    red_head = [b('red', 100, 60)]
    assert self.run_frames(tr, [red_head] * 12) == lc.RED
    assert len(tr.red_heads) == 1
    assert self.run_frames(tr, [[b('green', 100, 80)]], t0=2.4) == lc.RED  # one frame is not enough
    assert self.run_frames(tr, [[b('green', 100, 80)]] * 2, t0=2.6) == lc.GREEN

  def test_green_while_the_red_is_still_lit_is_not_green(self):
    tr = lc.LightTracker()
    self.run_frames(tr, [[b('red', 100, 60)]] * 12)
    assert self.run_frames(tr, [[b('red', 100, 60), b('green', 100, 80)]] * 5, t0=2.4) == lc.RED

  def test_green_elsewhere_is_not_this_light(self):
    tr = lc.LightTracker()
    self.run_frames(tr, [[b('red', 100, 60)]] * 12)
    assert self.run_frames(tr, [[b('green', 300, 80)]] * 5, t0=2.4) == lc.RED  # a green on another head or a sign

  def test_green_lit_at_the_stop_does_not_count(self):
    tr = lc.LightTracker()
    self.run_frames(tr, [[b('red', 100, 60), b('green', 100, 80)]] * 12)  # a green arrow under the red
    assert self.run_frames(tr, [[b('green', 100, 80)]] * 5, t0=2.4) == lc.RED

  def test_no_red_at_the_stop(self):
    tr = lc.LightTracker()
    assert self.run_frames(tr, [[b('green', 100, 80)]] * 12) == lc.NO_RED
    assert self.run_frames(tr, [[b('red', 100, 60)]] * 5, t0=2.4) == lc.NO_RED  # a red later is a tail light

  def test_a_flickering_red_is_not_a_head(self):
    tr = lc.LightTracker()
    assert self.run_frames(tr, [[b('red', 100, 60)], [], [], []] * 3) == lc.NO_RED

  def test_unreadable_frames_are_skipped_and_reset_clears(self):
    tr = lc.LightTracker()
    assert self.run_frames(tr, [None] * 3 + [[b('red', 100, 60)]] * 12) == lc.RED
    tr.reset()
    assert tr.state == lc.NONE and tr.red_heads == []

  def test_scale_moves_the_head_window(self):
    tr = lc.LightTracker(scale=2.0)
    self.run_frames(tr, [[b('red', 200, 120)]] * 12)
    assert self.run_frames(tr, [[b('green', 200, 170)]] * 2, t0=2.4) == lc.GREEN  # 50 px under: inside 2 x 30 px
