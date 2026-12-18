import numpy as np
import pytest

import openpilot.cereal.messaging as messaging
from openpilot.sunnypilot.selfdrive.pedestrian import pedestriand as pd
from openpilot.sunnypilot.selfdrive.pedestrian import person_detect as pdet
from openpilot.sunnypilot.selfdrive.pedestrian.lane_rule import Path
from openpilot.sunnypilot.selfdrive.pedestrian.person_hazard import PERSON_H, ROAD, PersonHazard

W, H = 64, 36


def nv12_of(y: np.ndarray, u: float, v: float, stride: int) -> tuple[np.ndarray, int]:
  """An NV12 buffer with luma y (H x W) and one chroma value, rows padded to stride."""
  data = np.zeros(stride * H * 3 // 2, np.uint8)
  data[:stride * H].reshape(H, stride)[:, :W] = y
  uv = data[stride * H:].reshape(H // 2, stride)
  uv[:, 0:W:2], uv[:, 1:W:2] = u, v
  return data, stride * H


@pytest.mark.parametrize("stride", [W, W + 32])
def test_scaler_colour_and_stride(stride):
  """A flat BT.601 red is red in BGR order at every output pixel, with or without row padding."""
  data, uv_off = nv12_of(np.full((H, W), 81, np.uint8), 90, 240, stride)
  bgr = pdet.Nv12Scaler(W, H, 0.5)(data, stride, uv_off)
  assert bgr.shape == (H // 2, W // 2, 3)
  b, g, r = bgr[..., 0].mean(), bgr[..., 1].mean(), bgr[..., 2].mean()
  assert r > 230 and g < 20 and b < 20


def test_scaler_keeps_a_luma_edge_in_place():
  """A vertical luma edge at x = W/2 stays at the output's middle column (no half-pixel shift)."""
  y = np.full((H, W), 16, np.uint8)
  y[:, W // 2:] = 235
  data, uv_off = nv12_of(y, 128, 128, W)
  g = pdet.Nv12Scaler(W, H, 0.5)(data, W, uv_off)[..., 1].astype(int)
  row = g[H // 4]
  assert row[W // 4 - 2] < 20 and row[W // 4 + 1] > 235


class Frame:
  def __init__(self):
    data, uv_off = nv12_of(np.full((H, W), 60, np.uint8), 128, 128, W)
    self.data, self.width, self.height, self.stride, self.uv_offset = data, W, H, W, uv_off


class Client:
  def __init__(self):
    self.frame_id, self.timestamp_eof, self.reads = 0, 0, 0

  def recv(self, timeout):
    self.reads += 1
    self.frame_id += 1
    self.timestamp_eof += 250_000_000
    return Frame()


class Pub:
  def __init__(self):
    self.sent = []

  def send(self, service, msg):
    self.sent.append(msg.as_reader().pedestrianSP)


def car(v):
  return pd.Car(type('CS', (), {'vEgo': v, 'aEgo': 0.0})(), 0.0)


def daemon():
  out = np.zeros((1, 3549, 85), np.float32)
  return pd.PedestrianD(Client(), Pub(), lambda x: out)


def test_backs_off_while_the_driving_model_drops_frames():
  d = daemon()
  d.step(0.0, car(10.0), 0.0, 0.022)
  assert d.client.reads == 1 and d.pm.sent[-1].state == 'running'
  d.step(1.0, car(10.0), 5.0, 0.022)  # dropping frames: no read, backedOff
  d.step(3.0, car(10.0), 0.0, 0.022)  # recovered, but inside BACKOFF_S
  assert d.client.reads == 1 and d.pm.sent[-1].state == 'backedOff'
  d.step(1.0 + pd.BACKOFF_S + 0.1, car(10.0), 0.0, 0.022)
  assert d.client.reads == 2 and d.pm.sent[-1].state == 'running'


def test_slow_model_backs_off_too():
  d = daemon()
  d.step(0.0, car(10.0), 0.0, pd.EXEC_MAX + 0.01)
  assert d.client.reads == 0 and d.pm.sent[-1].state == 'backedOff'


def test_no_reads_when_stopped():
  d = daemon()
  for k in range(8):
    d.step(k * 0.25, car(0.5), 0.0, 0.022)
  assert d.client.reads == 0
  assert {m.state for m in d.pm.sent} == {'off'}


def test_fill_logs_the_danger():
  h = PersonHazard()
  t, cs = 0.0, type('CS', (), {'vEgo': 8.0, 'aEgo': 0.0, 'yawRate': 0.0})()
  cx = ROAD.width / 2
  box = (cx - 20.0, 300.0, cx + 20.0, 300.0 + PERSON_H * ROAD.focal / 12.0, 0.9)  # 12 m ahead, on the path
  for _ in range(4):
    h.update(t, cs, [box], Path.straight())
    t += 0.25
  assert h.rule.danger is not None
  msg = messaging.new_message('pedestrianSP')
  pd.fill(msg, 'running', h, Path.straight(), frame_id=7, n_boxes=1)
  ps = msg.as_reader().pedestrianSP
  assert ps.hasDanger and ps.danger.kind == 'inLane' and abs(ps.danger.d - h.rule.danger.person.d) < 1e-3
  assert ps.danger.stopM == -1.0  # not braking
  assert len(ps.people) == 1 and ps.frameId == 7
