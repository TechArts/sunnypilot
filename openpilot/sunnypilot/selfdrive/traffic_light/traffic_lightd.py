#!/usr/bin/env python3
"""
Copyright (c) 2021-, sunnypilot, and a number of other contributors.

This file is part of sunnypilot and is licensed under the MIT License.
See the LICENSE.md file in the root directory for more details.

Traffic light colour at a stop (light_colour.py), from the full-res road camera, published as trafficLightSP. Reads frames only while the
car is stopped, at READ_HZ; while it moves it publishes state none at IDLE_HZ and reads nothing. Shadow only: selfdrived ignores this
process, and an exception in a step is logged and the loop goes on.
"""
import os
import time

import openpilot.cereal.messaging as messaging
from msgq.visionipc import VisionIpcClient
from openpilot.cereal.visionipc import VisionStreamType
from openpilot.common.swaglog import cloudlog
from openpilot.sunnypilot.selfdrive.traffic_light import light_colour as lc

READ_HZ = 5.0
IDLE_HZ = 1.0
STOPPED_SPEED = 0.3  # m/s
NICE = 10
ERROR_LOG_S = 60.0


def fill(msg, tracker: lc.LightTracker, frame_id: int, blobs, dt: float) -> None:
  tl = msg.trafficLightSP
  tl.state = tracker.state
  tl.redHeads = min(len(tracker.red_heads), 255)
  tl.redBlobs = min(sum(b.colour == 'red' for b in blobs or []), 65535)
  tl.greenBlobs = min(sum(b.colour == 'green' for b in blobs or []), 65535)
  tl.frameId = frame_id & 0xFFFFFFFF
  tl.processingTime = dt


class TrafficLightD:
  def __init__(self, client, pm, scale: float):
    self.client, self.pm = client, pm
    self.tracker = lc.LightTracker(scale=scale)
    self.scale = scale
    self.last_pub = -1e9

  def send(self, frame_id: int, blobs, dt: float, valid: bool) -> None:
    msg = messaging.new_message('trafficLightSP')
    msg.valid = valid
    fill(msg, self.tracker, frame_id, blobs, dt)
    self.pm.send('trafficLightSP', msg)

  def step(self, v_ego: float, now: float) -> float:
    """One loop step; returns how long to sleep."""
    if v_ego >= STOPPED_SPEED:
      if self.tracker.state != lc.NONE:
        self.tracker.reset()
      if now - self.last_pub >= 1.0 / IDLE_HZ:
        self.send(0, None, 0.0, True)
        self.last_pub = now
      return 1.0 / READ_HZ
    if now - self.last_pub < 1.0 / READ_HZ:
      return 1.0 / READ_HZ - (now - self.last_pub)
    self.last_pub = now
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


def main() -> None:
  os.nice(NICE)
  sm = messaging.SubMaster(['carState'])
  pm = messaging.PubMaster(['trafficLightSP'])
  client = VisionIpcClient("camerad", VisionStreamType.VISION_STREAM_NARROW_ROAD, True)
  while not client.connect(False):
    time.sleep(0.1)
  cloudlog.warning(f"traffic_lightd: road camera {client.width} x {client.height}")
  d = TrafficLightD(client, pm, (client.width // 2) / lc.SCALE_REF_W)
  errors, last_logged = 0, -1e9
  while True:
    sm.update(0)
    try:
      wait = d.step(sm['carState'].vEgo, time.monotonic())
    except Exception:
      errors += 1
      if time.monotonic() - last_logged >= ERROR_LOG_S:  # errorLogMessage goes to the qlog: not every frame
        cloudlog.exception(f"traffic_lightd: step failed ({errors} so far)")
        last_logged = time.monotonic()
      d.tracker.reset()
      wait = 1.0 / READ_HZ
    if wait > 0:
      time.sleep(wait)


if __name__ == "__main__":
  main()
