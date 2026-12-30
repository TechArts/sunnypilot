from types import SimpleNamespace

import numpy as np

from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.traffic_light import light_colour as lc
from openpilot.sunnypilot.selfdrive.traffic_light import traffic_lightd as tld
from openpilot.sunnypilot.selfdrive.traffic_light.tests.test_light_colour import GREEN, RED, image, nv12

W, H = 1344, 760


class FakePM:
  def __init__(self):
    self.sent = []

  def send(self, service, msg):
    self.sent.append(msg.as_reader())


class FakeClient:
  def __init__(self, frames):
    self.frames = list(frames)
    self.frame_id = 0
    self.reads = 0

  def recv(self, timeout):
    self.reads += 1
    self.frame_id += 1
    return self.frames.pop(0) if self.frames else None


def dark_frame():
  stride, y_height = W + 64, H
  data = np.full(stride * y_height * 3 // 2, 16, np.uint8)
  data[stride * y_height:] = 128
  return SimpleNamespace(data=data, width=W, height=H, stride=stride, uv_offset=stride * y_height)


class TestTrafficLightD(OpenpilotTestCase):
  def setUp(self):
    self.pm = FakePM()

  def daemon(self, frames=(), width=W):
    self.client = FakeClient(frames)
    return tld.TrafficLightD(self.client, self.pm, (width // 2) / lc.SCALE_REF_W)

  def test_moving_reads_nothing_and_publishes_none_at_1hz(self):
    d = self.daemon([dark_frame()])
    for k in range(10):
      d.step(10.0, k * 0.2)
    assert self.client.reads == 0
    assert len(self.pm.sent) == 2  # t = 0 and t = 1.0
    assert all(m.trafficLightSP.state == lc.NONE and m.valid for m in self.pm.sent)

  def test_stopped_reads_at_5hz_and_a_missing_frame_is_invalid(self):
    d = self.daemon([dark_frame()])
    d.step(0.0, 0.0)
    d.step(0.0, 0.1)  # too soon
    d.step(0.0, 0.2)  # no frame
    assert self.client.reads == 2
    assert self.pm.sent[0].trafficLightSP.state == lc.COLLECTING and self.pm.sent[0].valid
    assert not self.pm.sent[1].valid

  def test_moving_off_resets_the_stop(self):
    d = self.daemon([dark_frame()] * 15)
    for k in range(13):
      d.step(0.0, k * 0.2)
    assert d.tracker.state == lc.NO_RED
    d.step(1.0, 3.0)
    assert d.tracker.state == lc.NONE

  def test_lamps_down_to_the_horizon_line_are_read(self):
    # a red head at 0.45 H with its green below, both above the 0.55 H line: the daemon's frame is cut to that line once, not twice
    h = image().shape[0]
    rgb = np.kron(image([(200, int(h * 0.45), RED), (260, int(h * 0.45) + 25, GREEN)]), np.ones((2, 2, 1), np.uint8))
    data, stride, uv_offset = nv12(rgb)
    frame = SimpleNamespace(data=data, width=rgb.shape[1], height=rgb.shape[0], stride=stride, uv_offset=uv_offset)
    d = self.daemon([frame], width=rgb.shape[1])
    d.step(0.0, 0.0)
    tl = self.pm.sent[0].trafficLightSP
    assert tl.redBlobs >= 1 and tl.greenBlobs >= 1

  def test_counts_are_clamped_to_the_field_sizes(self):
    from openpilot.cereal import messaging
    tr = lc.LightTracker()
    tr.red_heads = [(float(k), 0.0) for k in range(400)]
    msg = messaging.new_message('trafficLightSP')
    tld.fill(msg, tr, 2**33, [lc.Blob('red', 0.0, 0.0, 9)] * 70000, 0.01)
    assert msg.trafficLightSP.redHeads == 255 and msg.trafficLightSP.redBlobs == 65535
