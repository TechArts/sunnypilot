#!/usr/bin/env python3
"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Shadow pedestrian alarm: YOLOX-tiny person boxes on the road camera at READ_HZ, tracked on the ground (person_hazard.py) and judged by the
lane rule (lane_rule.py) against openpilot's planned path, published as pedestrianSP. Logged only: no event, no sound. selfdrived ignores
this process, and an exception in a step is logged and the loop goes on.
The detector yields the GPU to the driving model: while modelV2 drops frames or runs slow it pauses for BACKOFF_S (state backedOff).
"""
import os
import pickle
import time

import numpy as np

import openpilot.cereal.messaging as messaging
from msgq.visionipc import VisionIpcClient
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.pedestrian import person_detect as pdet
from openpilot.sunnypilot.selfdrive.pedestrian.lane_rule import Path
from openpilot.sunnypilot.selfdrive.pedestrian.person_hazard import ROAD, Camera, PersonHazard

READ_HZ = 4.0  # the replay's rate (ENTER_MIN_N, CONFIRM_N are counted in these frames)
IDLE_HZ = 1.0
MIN_SPEED = 1.0  # m/s: below it no detection (the lane rule needs 2.0; this gives the tracks a head start)
NICE = 10
ERROR_LOG_S = 60.0
DROP_MAX = 1.0  # % modelV2.frameDropPerc above which the detector backs off
EXEC_MAX = 0.040  # s modelV2.modelExecutionTime above which it backs off (the driving model runs ~22.5 ms here)
BACKOFF_S = 10.0
MODEL = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'models', 'yolox_tiny.onnx')
CACHE_DIR = '/data/media/0/pedestrian' if os.path.isdir('/data/media/0') else '/tmp/pedestrian'


def build_runner(model: str = MODEL, cache_dir: str = CACHE_DIR):
  """run(x: (1, 3, 416, 416) float32) -> (1, 3549, 85) float32. The TinyJit captured on the first drive is pickled next to the model's
  hash and reloaded after; tinygrad's DEV picks the GPU (QCOM on the comma)."""
  from tinygrad import Tensor, TinyJit
  from tinygrad.nn.onnx import OnnxRunner
  st = os.stat(model)
  cache = os.path.join(cache_dir, f'yolox_tiny_{st.st_size}_{int(st.st_mtime)}.pkl')
  jit = None
  if os.path.isfile(cache):
    try:
      with open(cache, 'rb') as f:
        jit = pickle.load(f)
    except Exception:
      cloudlog.exception(f"pedestriand: cache {cache} unreadable, recompiling")
  if jit is None:
    runner = OnnxRunner(model)
    name = next(iter(runner.graph_inputs))

    @TinyJit
    def compiled(x):
      return next(iter(runner({name: x}).values())).realize()
    x = np.zeros((1, 3, pdet.INPUT, pdet.INPUT), np.float32)
    for _ in range(3):  # TinyJit captures on the second call
      compiled(Tensor(x)).numpy()
    jit = compiled
    try:
      os.makedirs(cache_dir, exist_ok=True)
      with open(cache + '.tmp', 'wb') as f:
        pickle.dump(jit, f)
      os.replace(cache + '.tmp', cache)
    except Exception:
      cloudlog.exception("pedestriand: could not save the compiled detector")
  return lambda x: jit(Tensor(x)).numpy()


def fill(msg, state, hazard: PersonHazard | None, path: Path, frame_id: int = 0, dt: float = 0.0, night: bool = False, n_boxes: int = 0,
         drop: float = 0.0, exec_s: float = 0.0) -> None:
  ps = msg.pedestrianSP
  ps.state = state
  ps.frameId = frame_id & 0xFFFFFFFF
  ps.processingTime = dt
  ps.night = night
  ps.boxes = min(n_boxes, 255)
  ps.modelFrameDropPerc = drop
  ps.modelExecutionTime = exec_s
  if hazard is None:
    return
  people = ps.init('people', len(hazard.people))
  for out, p in zip(people, hazard.people, strict=True):
    out.trackId, out.d, out.y, out.lat = p.track_id & 0xFFFF, p.d, p.y, path.offset(p.d, p.y)
  dg = hazard.rule.danger
  ps.hasDanger = dg is not None
  ps.wouldChime = hazard.alert
  if dg is not None:
    d = ps.danger
    d.kind = 'inLane' if dg.kind == 'in_lane' else 'entering'
    d.trackId, d.d, d.lat, d.arriveS = dg.person.track_id & 0xFFFF, dg.person.d, dg.lat, dg.arrive_s
    d.stopM, d.closing = (-1.0 if dg.stop_m == float('inf') else dg.stop_m), dg.closing


class Car:
  """The inputs PersonHazard reads, from carState and controlsState (this car's carState.yawRate is zero: yaw from the curvature)."""
  __slots__ = ('aEgo', 'vEgo', 'yawRate')

  def __init__(self, cs, curvature: float):
    self.vEgo, self.aEgo, self.yawRate = cs.vEgo, cs.aEgo, -cs.vEgo * curvature


class PedestrianD:
  def __init__(self, client, pm, run, cam: Camera = ROAD):
    self.client, self.pm, self.run = client, pm, run
    self.hazard = PersonHazard(cam)
    self.scaler: pdet.Nv12Scaler | None = None
    self.full_scale = 1.0 / pdet.SCALE
    self.path = Path.straight()
    self.backoff_until = -1e9
    self.last_read = self.last_pub = -1e9

  def model_ok(self, now: float, drop: float, exec_s: float) -> bool:
    if drop > DROP_MAX or exec_s > EXEC_MAX:
      self.backoff_until = now + BACKOFF_S
    return now >= self.backoff_until

  def send(self, state, valid: bool = True, **kw) -> None:
    msg = messaging.new_message('pedestrianSP')
    msg.valid = valid
    fill(msg, state, self.hazard if state == 'running' else None, self.path, **kw)
    self.pm.send('pedestrianSP', msg)

  def odometry(self, t: float, car: Car) -> None:
    """Every carState: the ground tracks move with the car between camera frames."""
    self.hazard.update(t, car)

  def step(self, now: float, car: Car, drop: float, exec_s: float) -> float:
    """One camera read when due; returns how long to sleep."""
    if now - self.last_read < 1.0 / READ_HZ:
      return 1.0 / READ_HZ - (now - self.last_read)
    self.last_read = now
    if car.vEgo < MIN_SPEED or not self.model_ok(now, drop, exec_s):
      if now - self.last_pub >= 1.0 / IDLE_HZ:
        self.last_pub = now
        self.send('backedOff' if now < self.backoff_until else 'off', drop=drop, exec_s=exec_s)
      return 1.0 / READ_HZ
    buf = self.client.recv(100)
    if buf is None:
      self.send('off', False, drop=drop, exec_s=exec_s)
      return 0.0
    t0 = time.monotonic()
    if self.scaler is None or self.scaler.width != buf.width:
      self.scaler = pdet.Nv12Scaler(buf.width, buf.height)
      self.full_scale = buf.width / self.scaler.out_w
    bgr = self.scaler(buf.data, buf.stride, buf.uv_offset)
    lut = pdet.night_lut(bgr)
    boxes = pdet.detect(bgr, self.run, self.scaler.out_h / 2, lut=lut, full_scale=self.full_scale)
    t_frame = self.client.timestamp_eof * 1e-9
    self.hazard.update(t_frame, car, [(b.x0, b.y0, b.x1, b.y1, b.score) for b in boxes], self.path)
    self.last_pub = now
    self.send('running', frame_id=self.client.frame_id, dt=time.monotonic() - t0, night=lut is not None, n_boxes=len(boxes),
              drop=drop, exec_s=exec_s)
    return 0.0


def main() -> None:
  os.nice(NICE)
  sm = messaging.SubMaster(['carState', 'controlsState', 'modelV2'])
  pm = messaging.PubMaster(['pedestrianSP'])
  client = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_NARROW_ROAD, True)
  while not client.connect(False):
    time.sleep(0.1)
  cloudlog.warning(f"pedestriand: road camera {client.width} x {client.height}")
  msg = messaging.new_message('pedestrianSP')
  fill(msg, 'compiling', None, Path.straight())
  pm.send('pedestrianSP', msg)
  t0 = time.monotonic()
  run = build_runner()
  cloudlog.warning(f"pedestriand: detector ready in {time.monotonic() - t0:.1f} s")
  d = PedestrianD(client, pm, run)
  errors, last_logged = 0, -1e9
  while True:
    sm.update(20)
    try:
      if sm.updated['modelV2']:
        d.path = Path.from_model(sm['modelV2'].position)
      car = Car(sm['carState'], sm['controlsState'].curvature)
      if sm.updated['carState']:
        d.odometry(sm.logMonoTime['carState'] * 1e-9, car)
      md = sm['modelV2']
      wait = d.step(time.monotonic(), car, md.frameDropPerc, md.modelExecutionTime)
    except Exception:
      errors += 1
      if time.monotonic() - last_logged >= ERROR_LOG_S:
        cloudlog.exception(f"pedestriand: step failed ({errors} so far)")
        last_logged = time.monotonic()
      d.hazard = PersonHazard(d.hazard.cam)
      wait = 1.0 / READ_HZ
    if wait > 0.05:
      time.sleep(0.05)  # keep the odometry fed between reads


if __name__ == "__main__":
  main()
