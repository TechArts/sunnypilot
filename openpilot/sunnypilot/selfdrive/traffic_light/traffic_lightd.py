#!/usr/bin/env python3
"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Traffic light colour from the full-res road camera, published as trafficLightSP, at READ_HZ while it reads and IDLE_HZ otherwise:
- stopped: the light at the stop (light_colour.py: red heads, then the green under them);
- approaching a mapped light (plannerd's map lookup, longitudinalPlanSP.waitForGreen, a light within approach.APPROACH_M): only a window
  around the signal (approach.py), its colour as approachState.
Its stopped colour latches the start-on-red guard (wait_for_green.py); the approach colour is logged only. selfdrived ignores this process
(its death does not disengage: the guard then latches no red), and an exception in a step is logged and the loop goes on.
"""
import os
import time
from dataclasses import dataclass

import numpy as np

import openpilot.cereal.messaging as messaging
from msgq.visionipc import VisionIpcClient
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.common.swaglog import cloudlog
from openpilot.common.transformations.camera import DEVICE_CAMERAS
from openpilot.sunnypilot.selfdrive.controls.lib.map_signals import CROSSING_LIGHT, LIGHT
from openpilot.sunnypilot.selfdrive.traffic_light import approach as ap
from openpilot.sunnypilot.selfdrive.traffic_light import light_colour as lc
from openpilot.sunnypilot.selfdrive.traffic_light.light_colour import STOPPED_SPEED

READ_HZ = 5.0
IDLE_HZ = 1.0
NICE = 10
ERROR_LOG_S = 60.0


@dataclass(frozen=True)
class Approach:
  distance: float  # m to the mapped stop line
  y_path: float  # m, the model's path offset there
  rpy: tuple[float, float, float]  # the road camera's calibration
  cam_h: float  # m


def intrinsics_for(width: int) -> np.ndarray:
  """The road camera's intrinsics for the frame width VisionIPC reports (os04c10 1344, ar0231/ox03c10 1928)."""
  for cams in DEVICE_CAMERAS.values():
    if cams.narrow_road.width == width:
      return cams.narrow_road.intrinsics
  raise ValueError(f"no road camera {width} px wide")


def approach_of(sm) -> Approach | None:
  g = sm['longitudinalPlanSP'].waitForGreen
  if not (g.mapValid and g.mapAheadKind in (LIGHT, CROSSING_LIGHT) and 0.0 <= g.mapAheadDistance <= ap.APPROACH_M):
    return None
  md, cal = sm['modelV2'], sm['extrinsicsCalibration']
  if len(md.position.x) < 2 or len(cal.rpyCalib) != 3:
    return None
  return Approach(g.mapAheadDistance, float(np.interp(g.mapAheadDistance, md.position.x, md.position.y)), tuple(cal.rpyCalib),
                  float(cal.height[0]) if len(cal.height) else ap.CAM_H)


def fill(msg, tracker: lc.LightTracker, frame_id: int, blobs, dt: float, approach_state: int = ap.NONE,
         approach: Approach | None = None, counts: dict[str, int] | None = None) -> None:
  tl = msg.trafficLightSP
  tl.state = tracker.state
  tl.redHeads = min(len(tracker.red_heads), 255)
  tl.redBlobs = min(sum(b.colour == 'red' for b in blobs or []), 65535)
  tl.greenBlobs = min(sum(b.colour == 'green' for b in blobs or []), 65535)
  tl.frameId = frame_id & 0xFFFFFFFF
  tl.processingTime = dt
  tl.approachState = approach_state
  tl.approachDistance = -1.0 if approach is None else approach.distance
  c = counts or {}
  tl.windowRed, tl.windowAmber, tl.windowGreen = (min(c.get(k, 0), 255) for k in ('red', 'amber', 'green'))


class TrafficLightD:
  def __init__(self, client, pm, scale: float, intrinsics: np.ndarray | None = None):
    self.client, self.pm = client, pm
    self.tracker = lc.LightTracker(scale=scale)
    self.approach = ap.ApproachTracker()
    self.scale = scale
    self.intrinsics = intrinsics
    self.last_pub = -1e9

  def send(self, frame_id: int, blobs, dt: float, valid: bool, approach: Approach | None = None, counts=None) -> None:
    msg = messaging.new_message('trafficLightSP')
    msg.valid = valid
    fill(msg, self.tracker, frame_id, blobs, dt, self.approach.state, approach, counts)
    self.pm.send('trafficLightSP', msg)

  def _due(self, now: float, hz: float) -> bool:
    if now - self.last_pub < 1.0 / hz:
      return False
    self.last_pub = now
    return True

  def step(self, v_ego: float, now: float, approach: Approach | None = None) -> float:
    """One loop step; returns how long to sleep."""
    if v_ego >= STOPPED_SPEED:
      if self.tracker.state != lc.NONE:
        self.tracker.reset()
      if approach is None or self.intrinsics is None:
        self.approach.reset()
        if self._due(now, IDLE_HZ):
          self.send(0, None, 0.0, True)
        return 1.0 / READ_HZ
      return self._approach_step(now, approach)
    self.approach.reset()
    if not self._due(now, READ_HZ):
      return 1.0 / READ_HZ - (now - self.last_pub)
    buf = self.client.recv(100)
    if buf is None:
      self.send(0, None, 0.0, False)
      return 0.0
    t0 = time.monotonic()
    rgb = lc.nv12_top_rgb(buf.data, buf.width, buf.height, buf.stride, buf.uv_offset)
    blobs = lc.blobs_in(rgb, self.scale)
    self.tracker.update(now, blobs)
    self.send(self.client.frame_id, blobs, time.monotonic() - t0, blobs is not None)
    return 0.0

  def _approach_step(self, now: float, approach: Approach) -> float:
    if not self._due(now, READ_HZ):
      return 1.0 / READ_HZ - (now - self.last_pub)
    buf = self.client.recv(100)
    if buf is None:
      self.send(0, None, 0.0, False, approach)
      return 0.0
    t0 = time.monotonic()
    box = ap.window_box(approach.distance, approach.y_path, approach.rpy, approach.cam_h, self.intrinsics, 0.5)  # chroma px
    box = None if box is None else ap.clip_box(box, buf.width // 2, int(buf.height * lc.ROI_Y) // 2)
    counts = None
    if box is not None:
      counts = ap.window_counts(ap.nv12_box_rgb(buf.data, buf.stride, buf.uv_offset, box), self.scale)
    self.approach.update(now, counts)
    self.send(self.client.frame_id, None, time.monotonic() - t0, True, approach, counts)
    return 0.0


def main() -> None:
  os.nice(NICE)
  sm = messaging.SubMaster(['carState', 'longitudinalPlanSP', 'modelV2', 'extrinsicsCalibration'])
  pm = messaging.PubMaster(['trafficLightSP'])
  client = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_NARROW_ROAD, True)
  while not client.connect(False):
    time.sleep(0.1)
  cloudlog.warning(f"traffic_lightd: road camera {client.width} x {client.height}")
  try:
    intrinsics = intrinsics_for(client.width)
  except ValueError:
    cloudlog.exception("traffic_lightd: approach window off")
    intrinsics = None
  d = TrafficLightD(client, pm, (client.width // 2) / lc.SCALE_REF_W, intrinsics)
  errors, last_logged = 0, -1e9
  while True:
    sm.update(0)
    try:
      wait = d.step(sm['carState'].vEgo, time.monotonic(), approach_of(sm))
    except Exception:
      errors += 1
      if time.monotonic() - last_logged >= ERROR_LOG_S:  # errorLogMessage goes to the qlog: not every frame
        cloudlog.exception(f"traffic_lightd: step failed ({errors} so far)")
        last_logged = time.monotonic()
      d.tracker.reset()
      d.approach.reset()
      wait = 1.0 / READ_HZ
    if wait > 0:
      time.sleep(wait)


if __name__ == "__main__":
  main()
