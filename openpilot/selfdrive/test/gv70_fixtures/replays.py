"""Replays of the GV70 fixtures through the current planner-side and card-side code, open loop: the recorded car, model, radar and map
messages go in, in log order; what the code decides comes out as compact event lines "m:ss.ss event detail" (fixtures.fmt).

One pass per fixture (simulate) drives, like the device does:
- card, per carState (100 Hz): VCruiseHelper + SpeedLimitFollow on the recorded buttons, cruise state and carControl.enabled, with the limit
  the planner below published (channels follow, and set_speed: the set speed and engagement). A follow already running at the fixture's
  first frame is warm-started from the recorded carStateSP, its saved offset for that limit's class from the recorded offset, the other
  class from the drive's initData params.
- selfdrived, per carState: MainNotAccepted on the recorded buttons and cruise state, its alert text as main_not_accepted_alert renders it
  (channel main_alert).
- plannerd, per modelV2 (20 Hz): the GV70's LongitudinalPlanner as plannerd builds it (harness.gv70_planner, with WaitForGreen), on the
  recorded inputs and the card's speed-limit follow state (on a fixture with CAN, carStateSP.speedLimitCurveSign from the camera's
  FR_CMR_02_100ms on bus 2, as the car interface reads it: routes logged before the field have it False). Its map lookup runs on fixtures
  with gpsLocationSP and $GV70_SIGNALS (the signals npz); elsewhere the map is invalid, as on a car without the signals file. Every planner
  channel is read off the planner's own helpers and events: e2e, red_cue, stop_cue, over_speed, the follow alert and its text
  (follow_alert), the vote (its speed-limit resolver), early_stop, wfg (the cross alarm and its crossTrafficAlert), guard (the start-on-red
  guard's hold and the stop-sign hold; on a drive openpilot long never drove, a second pass as if engaged), banner (the hold's
  waitForGreenHold / crossTrafficHold and the waitForGreenPrompt it adds; wfg_ fixtures), map_hold (CruiseGain), yellow (yellowWouldBrake), even_stop
  (CruiseGain.even_stop, shadow) and planner (its aTarget, shouldStop and source; "plannerd" is the same channel).
- traffic_lightd, per modelV2, on fixtures with clip.npz: TrafficLightD.step on the clip's frames (the plan's waitForGreen of the frame
  before opens the approach window); its trafficLightSP replaces the logged one, and its state changes are the light channel.
Params are the planner's own, under an OpenpilotPrefix: PARAMS (the alerts on, SpeedLimitOverSpeedAlert 10, imperial, the vote policy)
plus the drive's offsets; the speed-limit code's clock is the replay's. The profile is DEFAULT_PROFILE (the repo's defaults, not the
driver's saved profile), so a default change shows in the pins. The fixtures replace the old-log replay_planner_gv70.py (archived in the
notes' tools/analysis/oneoff/): its windows (stop, red, launch1-3) and study_launch_gv70.py's logged launches are fixtures."""
import dataclasses
import functools
import os
from collections import defaultdict
from types import SimpleNamespace
from unittest import mock

import numpy as np

from opendbc.sunnypilot.car.hyundai.carstate_ext import ISLA_SIGN_CURVES
from opendbc.sunnypilot.car.hyundai.tests import recorded
from openpilot.common.constants import CV
from openpilot.selfdrive.test.gv70_fixtures import fixtures
from openpilot.selfdrive.test.gv70_fixtures.fixtures import fmt

CAMERA_SIGNS_ADDR = 0x1FA  # FR_CMR_02_100ms
PARAMS = {"GreenLightAlert": True, "LeadDepartAlert": True, "RedLightAlert": True, "SpeedLimitOverSpeedAlert": 10, "IsMetric": False,
          "SpeedLimitMode": 2, "SpeedLimitPolicy": 5, "UbloxAvailable": True}


@functools.cache
def _names(enum) -> dict:
  """A capnp enum's names by value."""
  return {v: k for k, v in enum.schema.enumerants.items()}


def _event_name(e: int) -> str:
  from openpilot.cereal import custom
  return _names(custom.OnroadEventSP.EventName)[e]


class _Override:
  """A recorded message with some fields replaced by the replay's own values."""

  def __init__(self, msg, **fields):
    self._msg, self._fields = msg, fields

  def __getattr__(self, k):
    return self._fields[k] if k in self._fields else getattr(self._msg, k)


def _int_param(raw: bytes | None, default: int) -> int:
  try:
    return int(raw) if raw is not None else default
  except ValueError:
    return default


class Card:
  """card.py's set-speed path: SpeedLimitFollow.card_step / publish.
  Until the replay has seen a MAIN press of its own, a recorded follow is adopted (the long MAIN that started it came before the window):
  following, its saved offset for the limit's class from the recorded offset (builds before the low-limit cap published the saved one). On a
  low limit the recorded offset is the capped one, so the saved offsets stay the drive's initData params (f5 59:25.7: +5 on a 25, saved +10)."""

  def __init__(self, name: str, params, profile):
    from opendbc.car.hyundai.tests.gv70 import car_params
    from openpilot.sunnypilot.selfdrive.car.main_button_engage import MainButtonVCruiseHelper
    from openpilot.sunnypilot.selfdrive.car.speed_limit_follow import SpeedLimitFollow
    cp, cp_sp = car_params()
    init = fixtures.init_params(name)
    for key, default in (("SpeedLimitFollowOffsetStreet", 5), ("SpeedLimitFollowOffsetFreeway", 15), ("CustomAccShortPressIncrement", 1),
                         ("CustomAccLongPressIncrement", 5)):
      params.put(key, _int_param(init.get(key), default), block=True)
    params.put_bool("CustomAccIncrementsEnabled", init.get("CustomAccIncrementsEnabled") == b"1", block=True)  # the drive's RES+/SET- step
    self.initial_speed = _int_param(init.get("InitialCruiseSpeedKph"), 0)
    self.vch = MainButtonVCruiseHelper(cp, cp_sp)
    self.follow = SpeedLimitFollow(cp, cp_sp, params, profile)
    self.cs_prev = None
    self.enabled_prev = False
    self.saw_main_press = False
    self.out = SimpleNamespace(speedLimitFollow=False, speedLimitFollowOffset=0., speedLimitFollowClass="none", speedLimitFollowFeedback=0)

  def _adopt(self, cs, cs_sp, resolver):
    from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import freeway_min
    f = self.follow
    f.follow = f.resume_follow = True
    f.enabled_prev = True
    f.applied_kph = cs.vCruise if self.cs_prev is None else None
    limit_u = round(resolver.speedLimitLast * CV.MS_TO_MPH)
    if limit_u > f.low_limit[False][0]:
      f.offsets[limit_u >= freeway_min(f.speed_limit_cfg, False)] = round(cs_sp.speedLimitFollowOffset)

  def step(self, cs, cs_sp, enabled, resolver):
    from openpilot.sunnypilot.selfdrive.car.speed_limit_follow import ButtonType
    if self.cs_prev is None:
      self.vch.v_cruise_kph, self.vch.v_cruise_cluster_kph = cs.vCruise, cs.vCruiseCluster
      self.vch.enabled_prev = self.enabled_prev = enabled
    self.saw_main_press |= any(getattr(b.type, "raw", b.type) == ButtonType.mainCruise and b.pressed for b in cs.buttonEvents)
    if not self.saw_main_press and cs_sp.speedLimitFollow and enabled and not self.follow.follow:
      self._adopt(cs, cs_sp, resolver)
    self.follow.card_step(cs, cs_sp, enabled, self.enabled_prev, self.cs_prev, self.initial_speed, resolver, self.vch, False)
    self.follow.publish(self.out)
    self.cs_prev, self.enabled_prev = cs, enabled


def _resolver_msg(planner):
  """The speed-limit resolver fields card and selfdrived read off the planner's published longitudinalPlanSP."""
  r = planner.resolver
  return SimpleNamespace(speedLimitLast=r.speed_limit_last, speedLimitLastValid=r.speed_limit_last_valid)


def _mph(v: float) -> int:
  return round(v * CV.MS_TO_MPH)


@dataclasses.dataclass
class Output:
  vote: list = dataclasses.field(default_factory=list)
  over_speed: list = dataclasses.field(default_factory=list)
  e2e: list = dataclasses.field(default_factory=list)
  red_cue: list = dataclasses.field(default_factory=list)
  stop_cue: list = dataclasses.field(default_factory=list)
  follow: list = dataclasses.field(default_factory=list)
  follow_alert: list = dataclasses.field(default_factory=list)
  early_stop: list = dataclasses.field(default_factory=list)
  wfg: list = dataclasses.field(default_factory=list)
  guard: list = dataclasses.field(default_factory=list)
  banner: list = dataclasses.field(default_factory=list)
  map_hold: list = dataclasses.field(default_factory=list)
  yellow: list = dataclasses.field(default_factory=list)
  even_stop: list = dataclasses.field(default_factory=list)
  light: list = dataclasses.field(default_factory=list)
  map_sign: list = dataclasses.field(default_factory=list)
  set_speed: list = dataclasses.field(default_factory=list)
  main_alert: list = dataclasses.field(default_factory=list)
  planner: list = dataclasses.field(default_factory=list)
  plan: list = dataclasses.field(default_factory=list)  # (t, vEgo, aTarget) per planner frame: not a channel


SIGNALS_ENV = "GV70_SIGNALS"
# empty or skipped without $GV70_SIGNALS (light: its approach half reads the map)
MAP_CHANNELS = ("wfg", "guard", "banner", "map_hold", "yellow", "even_stop", "light", "map_sign")
PLAN_CHANNELS = ("stop_cue", "planner", "plannerd", "early_stop")  # on a fixture with gpsLocationSP the map lookup acts on them: skipped without it


def signals_path() -> str | None:
  path = os.environ.get(SIGNALS_ENV)
  return os.path.expanduser(path) if path else None


@functools.lru_cache(maxsize=1)
def _signals(path: str):
  from openpilot.sunnypilot.selfdrive.controls.lib.map_signals import MapSignals
  return MapSignals(path)


def map_replayed(name: str) -> bool:
  """The map lookup runs on this fixture: $GV70_SIGNALS set and the fused GPS (gpsLocationSP) logged."""
  return signals_path() is not None and "gpsLocationSP" in fixtures.services(name)


def skip_reason(name: str, replay: str) -> str | None:
  """Why a replay's output can't be compared on this fixture in this environment: the map channels (and PLAN_CHANNELS on a fixture with
  gpsLocationSP, which the map lookup acts on) without $GV70_SIGNALS, light without the fixture's clip, long_main and fca without its CAN;
  None when it can."""
  if replay == "light" and not fixtures.has_clip(name):
    return f"no {fixtures.CLIP}"
  if replay in ("long_main", "fca") and not fixtures.index().get(name, {}).get("can"):
    return "no CAN in the fixture"
  if signals_path() is None and (replay in MAP_CHANNELS or (replay in PLAN_CHANNELS and "gpsLocationSP" in fixtures.services(name))):
    return f"${SIGNALS_ENV} not set"
  return None


_DEFAULTS: dict = {}


def _default(s: str):
  """A service's default message, as a SubMaster holds it before the first one arrives."""
  if s not in _DEFAULTS:
    from openpilot.cereal import messaging
    _DEFAULTS[s] = getattr(messaging.new_message(s).as_reader(), s)
  return _DEFAULTS[s]


class _SubMaster(dict):
  """plannerd's SubMaster at a modelV2 frame: sm[s] the latest message (a default one before the first, as SubMaster starts), logMonoTime
  (ns in the replay's time base), recv_time (s, the replay's clock), alive (received within 10 periods), valid (the message's flag) and
  updated (since the last frame)."""

  def __init__(self, latest: dict, t: float, t_of: dict, valid_of: dict, updated: set):
    from openpilot.cereal.services import SERVICE_LIST
    super().__init__(latest)
    self.logMonoTime = defaultdict(int, {s: int(ts * 1e9) for s, ts in t_of.items()})
    self.recv_time = defaultdict(float, t_of)
    self.alive = defaultdict(bool, {s: t - ts < 10. / SERVICE_LIST[s].frequency for s, ts in t_of.items()
                                    if s in SERVICE_LIST and SERVICE_LIST[s].frequency > 0})
    self.valid = defaultdict(bool, valid_of)
    self.updated = defaultdict(bool, dict.fromkeys(updated, True))

  def __missing__(self, s: str):
    return _default(s)


class _ClipCamera:
  """traffic_lightd's VisionIpcClient on the fixture's clip, at the replay's time now: recv() gives the newest clip frame up to now when it
  wasn't given yet, else the next one if it comes within the timeout (VisionIpcClient.recv waits that long), else None."""

  def __init__(self, c):
    self.c, self.last, self.now, self.frame_id = c, -1, 0.0, 0

  def covers(self, t: float) -> bool:
    return self.c.t[0] - 1.0 / self.c.rate_hz <= t <= self.c.t[-1] + 1.0 / self.c.rate_hz

  def recv(self, timeout_ms: int = 100):
    t = self.c.t
    i = int(np.searchsorted(t, self.now, "right")) - 1
    if i <= self.last:
      i = self.last + 1
      if i >= len(t) or t[i] > self.now + timeout_ms * 1e-3:
        return None
    self.last, self.frame_id = i, int(self.c.frame_id[i])
    return fixtures.nv12(self.c, i)


class _PubMaster:
  def __init__(self):
    self.sent: list = []

  def send(self, service: str, msg) -> None:
    self.sent.append(msg)


def _tl_state(x) -> str:
  """A TrafficLightSP.State, as an int (the module constants) or an enum read off a message, by name."""
  from openpilot.cereal import custom
  return _names(custom.TrafficLightSP.State)[x] if isinstance(x, int) else str(x)


class _Light:
  """traffic_lightd (TrafficLightD.step) on the clip, a step per modelV2 frame the clip covers, with the plan's waitForGreen of the frame
  before (it reads the published longitudinalPlanSP); its trafficLightSP replaces the logged one."""

  def __init__(self, c):
    from openpilot.sunnypilot.selfdrive.traffic_light import light_colour as lc
    from openpilot.sunnypilot.selfdrive.traffic_light.traffic_lightd import TrafficLightD, intrinsics_for
    self.cam, self.pm = _ClipCamera(c), _PubMaster()
    self.d = TrafficLightD(self.cam, self.pm, (c.width // 2) / lc.SCALE_REF_W, intrinsics_for(c.width))
    self.prev = None

  def step(self, t: float, v_ego: float, sm, out: list) -> list:
    """The trafficLightSP messages sent at t, with the light channel's lines for their state changes."""
    from openpilot.sunnypilot.selfdrive.traffic_light.traffic_lightd import approach_of, view_of
    if not self.cam.covers(t):
      return []
    self.cam.now = t
    self.d.step(v_ego, t, approach_of(sm), view_of(sm))
    sent, self.pm.sent = self.pm.sent, []
    for m in sent:
      tl = m.trafficLightSP
      state = (_tl_state(tl.state), _tl_state(tl.approachState))
      prev = self.prev or ("none", "none")
      if state[0] != prev[0]:
        out.append(f"{fmt(t)} stopped {state[0]} red heads {tl.redHeads}")
      if state[1] != prev[1]:
        out.append(f"{fmt(t)} approach {state[1]}" + (f" {tl.approachDistance:.0f} m" if tl.approachDistance >= 0. else ""))
      self.prev = state
    return sent


# seen before plannerd's first frame: a window starts mid-drive, so the speed-limit vote starts with the map, as on the drive
NEED = ("carState", "carControl", "controlsState", "radarState", "selfdriveState", "carStateSP", "liveMapDataSP", "gpsLocationExternal")


class _PlannerLines:
  """The planner channels, read off the planner after its update: a line per change of what each shows."""

  def __init__(self):
    from openpilot.cereal import custom, log
    self.sources = _names(log.LongitudinalPlan.LongitudinalPlanSource)
    self.map_source = custom.LongitudinalPlanSP.SpeedLimit.Source.map
    self.prev: dict = {}

  def _changed(self, ch: str, v, initial=None) -> bool:
    """v differs from the last value shown on channel ch (initial before the first): then it is the last."""
    if self.prev.get(ch, initial) == v:
      return False
    self.prev[ch] = v
    return True

  def step(self, t: float, sm, p, in_force: float, card: Card, out: Output, pending_alerts: list) -> None:
    """p: the planner after its update; in_force: the limit in force its alerts saw (the resolver's of the frame before)."""
    cs, model, lead = sm["carState"], sm["modelV2"], sm["radarState"].leadOne
    w, boost, v = p.wait_for_green, p.cruise_gain, cs.vEgo
    cross_alert, banner = False, "none"
    for n in (_event_name(e) for e in p.events_sp.names):
      if n == "e2eChime":
        kind = "green" if p.e2e_alerts_helper.green_light_alert else "lead_depart"
        out.e2e.append(f"{fmt(t)} {kind} chime vLead {lead.vLead:.2f} dRel {lead.dRel:.1f}" if lead.present else f"{fmt(t)} {kind} chime")
      elif n == "redLightAlert":
        out.red_cue.append(f"{fmt(t)} red cue {_mph(v)} mph a {cs.aEgo:.2f}")
      elif n == "stopSignAlert":
        sign_m, flash_m = w.map_ahead.cue_sign_ahead_m(), w.flashing_red_ahead_m()
        mapped = f" map {sign_m:.0f} m" if sign_m is not None and p.stop_cue_helper.camera_marked else ""
        mapped += f" flashing red {flash_m:.0f} m" if sign_m is None and flash_m is not None else ""
        out.stop_cue.append(f"{fmt(t)} stop sign cue {_mph(v)} mph{mapped}")
      elif n == "brakeNowAlert":
        out.stop_cue.append(f"{fmt(t)} BRAKE! cue {_mph(v)} mph accel {model.action.desiredAcceleration:.2f}")
      elif n == "overSpeedAlert":
        follow = f" follow {card.out.speedLimitFollowOffset:+.0f}" if card.out.speedLimitFollow else ""
        out.over_speed.append(f"{fmt(t)} over-speed chime {_mph(v)} mph in {_mph(in_force)}{follow}")
      elif n == "speedLimitFollowActive":
        pending_alerts.append("follow")
      elif n == "crossTrafficAlert":
        cross_alert = True
      elif n in ("waitForGreenHold", "crossTrafficHold"):
        banner = n
      elif n == "waitForGreenPrompt":
        out.banner.append(f"{fmt(t)} prompt v {v:.2f}")

    yellow = (w.yellow_would_brake, _tl_state(w.yellow_state) if w.yellow_would_brake else "none")
    if self._changed("wfg", w.would_alarm, False):
      out.wfg.append(f"{fmt(t)} cross alarm {'on' if w.would_alarm else 'off'} v {v:.2f} a {cs.aEgo:.2f}")
    if cross_alert:
      out.wfg.append(f"{fmt(t)} cross traffic alert {_mph(v)} mph")
    if self._changed("map_hold", boost.hold, False):
      out.map_hold.append(f"{fmt(t)} map hold on {boost.map_m:.0f} m v {v:.2f}" if boost.hold else f"{fmt(t)} map hold off v {v:.2f}")
    if self._changed("green_lift", boost.green_lift, False):
      out.map_hold.append(f"{fmt(t)} green lifts map hold {boost.map_m:.0f} m v {v:.2f}" if boost.green_lift else f"{fmt(t)} green lift off v {v:.2f}")
    if self._changed("yellow", yellow, (False, "none")):
      out.yellow.append(f"{fmt(t)} yellow brake on {yellow[1]} {w.map_ahead.ahead_distance:.0f} m accel {w.yellow_accel:.2f} v {v:.2f}" if yellow[0]
                        else f"{fmt(t)} yellow brake off v {v:.2f}")
    flash_m = w.flashing_red_ahead_m()
    if self._changed("flashing_red", flash_m is not None, False):
      out.stop_cue.append(f"{fmt(t)} flashing red on {flash_m:.0f} m v {v:.2f}" if flash_m is not None else f"{fmt(t)} flashing red off v {v:.2f}")
    if self._changed("guard", w.guard_hold, False):
      out.guard.append(f"{fmt(t)} guard hold {'on' if w.guard_hold else 'off'} v {v:.2f}")
    if self._changed("banner", banner, "none"):
      out.banner.append(f"{fmt(t)} banner {banner} v {v:.2f}")
    if self._changed("sign_hold", w.sign_hold, False):
      out.guard.append(f"{fmt(t)} sign hold {'on' if w.sign_hold else 'off'} v {v:.2f}")
    even_on = boost.even_stop.accel < 0.0
    sign_m = w.map_ahead.stop_sign_ahead_m()
    lot = sign_m is not None and w.map_ahead.ahead_parking_lot
    if self._changed("map_sign", (sign_m is not None, lot), (False, False)):
      out.map_sign.append(f"{fmt(t)} map stop sign {sign_m:.0f} m{' parking lot' if lot else ''} v {v:.2f}" if sign_m is not None else
                          f"{fmt(t)} map stop sign off v {v:.2f}")
    if self._changed("even_stop", even_on, False):
      out.even_stop.append(f"{fmt(t)} even stop on {boost.map_m:.0f} m accel {boost.even_stop.accel:.2f} v {v:.2f}" if even_on
                           else f"{fmt(t)} even stop off v {v:.2f}")

    if self._changed("early_stop", p.early_stop, False):
      out.early_stop.append(f"{fmt(t)} fires v {v:.2f}" if p.early_stop else
                            f"{fmt(t)} {'releases' if sm['carControl'].longActive else 'long off'} v {v:.2f}")

    key = (round(p.output_a_target * 2) / 2 + 0., p.output_should_stop)
    if self._changed("planner", key):
      out.planner.append(f"{fmt(t)} a {key[0]:+.1f}{' stop' if key[1] else ''} {self.sources[int(p.mpc.source)]} v {v:.2f}")
    out.plan.append((t, v, p.output_a_target))

    r = p.resolver
    from_map = r.source == self.map_source
    key = (_mph(r.speed_limit), from_map, _mph(r.speed_limit_in_force))
    if self._changed("vote", key):
      src = "none" if r.speed_limit <= 0. else "map" if from_map else "car"
      extra = f" in_force {key[2]}" if key[2] != key[0] else ""
      out.vote.append(f"{fmt(t)} limit {key[0]} {src}{extra} at {_mph(v)} mph")


def simulate(name: str, profile=None, as_engaged: bool = False) -> Output:
  """as_engaged: the planner sees carControl.longActive on throughout (the guard channel on a drive openpilot long never drove)."""
  from opendbc.car.hyundai.tests.gv70 import car_params
  from openpilot.common.params import Params
  from openpilot.common.prefix import OpenpilotPrefix
  from openpilot.selfdrive.test.longitudinal_maneuvers.harness import gv70_planner
  from openpilot.sunnypilot.selfdrive.car.speed_limit_follow import SpeedLimitFollowAlert
  from openpilot.sunnypilot.selfdrive.controls.lib.map_signals import MapSignals
  from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit import speed_limit_assist, speed_limit_resolver
  from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE
  from openpilot.sunnypilot.selfdrive.selfdrived.events import main_not_accepted_alert, speed_limit_follow_alert
  from openpilot.sunnypilot.selfdrive.selfdrived.main_not_accepted import MainNotAccepted
  profile = profile or DEFAULT_PROFILE
  out = Output()
  clock = SimpleNamespace(now=0.)
  clock.monotonic = lambda: clock.now
  with OpenpilotPrefix(), mock.patch.object(speed_limit_resolver, "time", clock), mock.patch.object(speed_limit_assist, "time", clock):
    params = Params()
    for k, v in PARAMS.items():
      params.put(k, v, block=True)
    if name.startswith(SCCV):  # the driver's Smart Cruise Control Vision (on since 2026-11-27); off for the older fixtures' pins
      params.put_bool("SmartCruiseControlVision", True, block=True)
    card = Card(name, params, profile)
    main_check, main_alert_prev = MainNotAccepted(*car_params()), False
    signals = _signals(signals_path()) if map_replayed(name) else MapSignals("")
    planner, lines = None, _PlannerLines()
    latest: dict = {}
    t_of: dict = {}
    valid_of: dict = {}
    updated: set = set()  # since the last planner frame
    follow_prev = set_prev = None
    # alert texts are rendered as selfdrived does: with the carState of its first step after the plan carrying the event was published
    # (route ab 1:15.6: event at the 75.577 model frame, plan out at 75.595, rendered at 75.605 with cruise already shown off)
    pending_alerts: list[str] = []
    plan_out = False
    c = fixtures.clip(name)
    light = None if c is None else _Light(c)
    camera_signs = {"speedLimitCurveSign": False} if fixtures.index().get(name, {}).get("can") else {}
    for (t, w, msg), ok in zip(fixtures.events(name), fixtures.valid(name), strict=True):
      if w == "trafficLightSP" and light is not None:
        continue  # the replayed traffic_lightd's instead
      if w == "can" and camera_signs:
        for f in msg:
          if f.address == CAMERA_SIGNS_ADDR and f.src == 2:
            sign = recorded.decode(CAMERA_SIGNS_ADDR, bytes(f.dat), ("ISLA_AddtnlSign",))["ISLA_AddtnlSign"]
            camera_signs["speedLimitCurveSign"] = sign in ISLA_SIGN_CURVES
      latest[w], t_of[w], valid_of[w] = msg, t, ok
      updated.add(w)
      if w == "longitudinalPlanSP" and pending_alerts:
        plan_out = True
      if w == "carState":
        main_alert_on = main_check.update(msg)
        if main_alert_on and not main_alert_prev:  # held per step: its rising edge (the one prompt sound)
          a = main_not_accepted_alert(None, msg, None, False, 0, None)
          out.main_alert.append(f"{fmt(t)} {a.alert_text_1}: {a.alert_text_2}")
        main_alert_prev = main_alert_on
        if "carStateSP" in latest and "carControl" in latest:
          # the planner's published limit; before its first frame, the logged plan's
          resolver = _resolver_msg(planner) if planner is not None else latest.get("longitudinalPlanSP", None)
          resolver = resolver.speedLimit.resolver if hasattr(resolver, "speedLimit") else resolver
          if resolver is not None:
            card.step(msg, latest["carStateSP"], latest["carControl"].enabled, resolver)
            f = card.follow
            state = (f.follow, f.offset_in_use if f.follow else 0, round(card.vch.v_cruise_kph / CV.MPH_TO_KPH) if f.follow else 0,
                     _mph(resolver.speedLimitLast) if f.follow else 0)
            if state != follow_prev and (follow_prev is not None or f.follow):
              out.follow.append(f"{fmt(t)} follow off" if not f.follow else f"{fmt(t)} follow {state[1]:+d} set {state[2]} limit {state[3]}")
            follow_prev = state
            v_set = round(card.vch.v_cruise_kph / CV.MPH_TO_KPH) if card.vch.v_cruise_initialized else None
            engaged = latest["carControl"].enabled
            if (v_set, engaged) != set_prev:
              out.set_speed.append(f"{fmt(t)} set {'none' if v_set is None else v_set} {'engaged' if engaged else 'off'}")
              set_prev = (v_set, engaged)
        if pending_alerts and plan_out:
          cs_now = _Override(msg, vCruise=card.vch.v_cruise_kph, vCruiseCluster=card.vch.v_cruise_cluster_kph)
          sm_now = {"carStateSP": _Override(latest["carStateSP"], speedLimitFollowOffset=card.out.speedLimitFollowOffset),
                    "longitudinalPlanSP": SimpleNamespace(speedLimit=SimpleNamespace(resolver=_resolver_msg(planner)))}
          for _ in pending_alerts:
            out.follow_alert.append(f"{fmt(t)} {speed_limit_follow_alert(None, cs_now, sm_now, False, 0, None).alert_text_1}")
          pending_alerts, plan_out = [], False

      elif w == "modelV2":
        if any(k not in latest for k in NEED):
          continue
        cs = latest["carState"]
        if planner is None:
          planner = gv70_planner(profile, init_v=cs.vEgo, init_a=cs.aEgo, signals=signals)
          # its follow alert from the card's state on the first model frame (no warm-start alert)
          active = card.out.speedLimitFollow and latest["carControl"].enabled
          planner.follow_alert = SpeedLimitFollowAlert(active, round(card.out.speedLimitFollowOffset),
                                                       card.out.speedLimitFollowClass if active else "none", card.out.speedLimitFollowFeedback)
        if light is not None:
          wfg = SimpleNamespace()
          planner.wait_for_green.fill(wfg)
          tl_sm = {"longitudinalPlanSP": SimpleNamespace(waitForGreen=wfg), "modelV2": msg, "extrinsicsCalibration": latest["extrinsicsCalibration"]
                   if "extrinsicsCalibration" in latest else _default("extrinsicsCalibration"), "radarState": latest["radarState"]}
          for m in light.step(t, cs.vEgo, tl_sm, out.light):
            latest["trafficLightSP"], t_of["trafficLightSP"], valid_of["trafficLightSP"] = m.trafficLightSP, t, m.valid
            updated.add("trafficLightSP")
        sm = _SubMaster(latest, t, t_of, valid_of, updated)
        updated.clear()
        sm["carStateSP"] = _Override(latest["carStateSP"], speedLimitFollow=card.out.speedLimitFollow,
                                     speedLimitFollowOffset=card.out.speedLimitFollowOffset, speedLimitFollowClass=card.out.speedLimitFollowClass,
                                     speedLimitFollowFeedback=card.out.speedLimitFollowFeedback, **camera_signs)
        if as_engaged:
          sm["carControl"] = _Override(latest["carControl"], longActive=True)
        clock.now = t
        in_force = planner.resolver.speed_limit_in_force
        planner.sla.update_buttons(sm["selfdriveStateSP"].buttonsReleaseToggle)
        planner.update(sm)
        assert planner.wait_for_green is not None, f"{name} {fmt(t)}: wait_for_green raised (see the logged exception)"
        lines.step(t, sm, planner, in_force, card, out, pending_alerts)
  return out


@functools.lru_cache(maxsize=2)
def _sim(name: str, as_engaged: bool) -> Output:
  """simulate, cached for the replays of one fixture: call it positionally (a keyword is another cache key)."""
  return simulate(name, as_engaged=as_engaged)


def manual(name: str) -> bool:
  """openpilot long never active in the window: the driver drove it."""
  return not any(w == "carControl" and m.longActive for _, w, m in fixtures.events(name))


def guard(name: str) -> list[str]:
  """The start-on-red guard's hold and the stop-sign hold (wait_for_green.guard_hold, sign_hold): "m:ss.ss guard|sign hold on|off v <vEgo>".
  On a drive openpilot long never drove (manual), as if engaged (carControl.longActive on), so its stops at mapped reds and stop signs show
  what the holds would do."""
  return list(_sim(name, manual(name)).guard)


def banner(name: str) -> list[str]:
  """The hold's banner, "m:ss.ss banner <waitForGreenHold|crossTrafficHold|none> v <vEgo>", and its prompt: as engaged on a manual drive, like
  guard."""
  return list(_sim(name, manual(name)).banner)


def plan(name: str) -> list[tuple[float, float, float]]:
  """The replayed planner's (t, vEgo, aTarget) per frame (open loop, simulate)."""
  return _sim(name, False).plan


def fault(name: str) -> list[str]:
  """The recorded accFaulted / canError / canBusMissing selfdrived would still raise with the shutdown filter
  (helpers.ShutdownFaultFilter), stepped per carState on the latest onroadEvents and pandaStates: a line per change of the kept faults,
  "m:ss <fault,...|none> gear <gear> v <vEgo>"."""
  from openpilot.cereal import log
  from openpilot.sunnypilot.selfdrive.selfdrived.shutdown_faults import ShutdownFaultFilter
  names = _names(log.OnroadEvent.EventName)
  f = ShutdownFaultFilter()
  out, prev, recorded, pandas = [], (), [], []
  for t, w, msg in fixtures.events(name):
    if w == "onroadEvents":
      recorded = [e.name.raw for e in msg]
    elif w == "pandaStates":
      pandas = msg
    elif w == "carState":
      ev = SimpleNamespace(names=list(recorded))
      ev.remove = ev.names.remove
      f.update(ev, msg.gearShifter, pandas)
      kept = tuple(sorted(names[e] for e in ev.names if e in f.FAULTS))
      if kept != prev:
        out.append(f"{fmt(t)} {','.join(kept) or 'none'} gear {msg.gearShifter} v {msg.vEgo:.2f}")
        prev = kept
  return out


def mads(name: str) -> list[str]:
  """MADS (sunnypilot/mads) stepped per carState in selfdrived's order on the GV70's car params and the drive's MADS params, with the
  events MADS reacts to at a stop and at shutdown: CarEvents then CarSpecificEventsSP on them (both skipped while carState is invalid, as
  selfdrived does), canError / canBusMissing through the Park mute and the shutdown filter, and locationdTemporaryError from the latest
  deviceMotion. Not modelled: commIssue, the other locationd / paramsd events and selfdrived's own soft-disable timer arming
  while openpilot is engaged (MADS arms it only when disengaged). carControl and selfdrived's engagement are
  the recorded ones (the engagement one cycle late: selfdriveState is published after the step). Starts in the recorded MADS state.
  A line per change: "m:ss.ss <state> gear <gear> canValid <0|1> ign <0|1>" (ign 1 before the first pandaStates)."""
  from opendbc.car.hyundai.tests.gv70 import car_params
  from opendbc.car.structs import car
  from openpilot.cereal import custom, log
  from openpilot.common.params import Params
  from openpilot.common.prefix import OpenpilotPrefix
  from openpilot.selfdrive.car.car_events import CarEvents
  from openpilot.sunnypilot.selfdrive.car.car_specific import CarSpecificEventsSP
  from openpilot.selfdrive.selfdrived.events import Events
  from openpilot.sunnypilot.selfdrive.selfdrived.shutdown_faults import ShutdownFaultFilter, ignition_off
  from openpilot.sunnypilot.mads.mads import ModularAssistiveDrivingSystem
  from openpilot.sunnypilot.selfdrive.selfdrived.events import EventsSP
  EventName = log.OnroadEvent.EventName
  states = _names(custom.ModularAssistiveDrivingSystem.ModularAssistiveDrivingSystemState)
  init = fixtures.init_params(name)
  cp, cp_sp = car_params()
  out, prev = [], None
  with OpenpilotPrefix():
    params = Params()
    for k in ("Mads", "MadsMainCruiseAllowed", "MadsSteeringMode", "MadsUnifiedEngagementMode", "DisengageOnAccelerator"):
      if k in init:
        params.put(k, params.cpp2python(k, init[k]), block=True)
    sd = SimpleNamespace(CP=cp, CP_SP=cp_sp, params=params, events=Events(), events_sp=EventsSP(), enabled=False, initialized=True,
                         CS_prev=None, sm={"pandaStates": []},
                         state_machine=SimpleNamespace(current_alert_types=[], soft_disable_timer=0))
    m = ModularAssistiveDrivingSystem(sd)
    car_events, car_events_sp, faults = CarEvents(cp, cp_sp), CarSpecificEventsSP(cp, cp_sp), ShutdownFaultFilter()
    motion, cc, started = None, _default("carControl"), False
    for t, w, msg in fixtures.events(name):
      if w == "pandaStates":
        sd.sm["pandaStates"] = msg
      elif w == "deviceMotion":
        motion = msg
      elif w == "carControl":
        cc = msg
      elif w == "selfdriveState":
        sd.enabled = msg.enabled
      elif w == "selfdriveStateSP" and not started:
        m.state_machine.state, m.enabled, m.active = msg.mads.state.raw, msg.mads.enabled, msg.mads.active
        started = True
      elif w == "carState" and started:
        if sd.CS_prev is None:
          sd.CS_prev = msg
        sd.events.clear()
        sd.events_sp.clear()
        sd.state_machine.current_alert_types = []
        if msg.canValid:
          sd.events.add_from_msg(car_events.update(msg, sd.CS_prev, cc).to_msg())
          sd.events_sp.add_from_msg(car_events_sp.update(msg, sd.events).to_msg())
        if msg.canTimeout:
          sd.events.add(EventName.canBusMissing)
        elif not msg.canValid:
          sd.events.add(EventName.canError)
        if motion is not None and not motion.inputsOK:
          sd.events.add(EventName.locationdTemporaryError)
        if msg.gearShifter == car.CarState.GearShifter.park and m.enabled:
          sd.events.remove(EventName.canBusMissing)
        faults.update(sd.events, msg.gearShifter, sd.sm["pandaStates"])
        sd.state_machine.soft_disable_timer = max(0, sd.state_machine.soft_disable_timer - 1)
        m.update(msg)
        sd.CS_prev = msg
        line = f"{states[m.state_machine.state]} gear {msg.gearShifter} canValid {int(msg.canValid)} ign {int(not ignition_off(sd.sm['pandaStates']))}"
        if line != prev:
          out.append(f"{fmt(t)} {line}")
          prev = line
  return out


def long_main(name: str) -> list[str]:
  """The car-side long MAIN on the fixture's CAN (opendbc's recorded.long_main through the current CarInterface): the car's long bit, the
  engine's limiter, the camera's main, the main openpilot shows the car (show_main) and our short MAIN runs. Needs a fixture with CAN."""
  return recorded.long_main(name)


FCA_SIGNALS = ("FCA_ICON", "FCA_ALT_ICON", "ALERTS_1", "SOUNDS_1")  # the camera's forward-collision warning in its CCNC 0x161


def fca(name: str) -> list[str]:
  """The car's forward-collision warning through the current CarInterface on the fixture's CAN, open loop (the recorded CAN to update, the
  recorded carControl to apply, as opendbc's recorded.trace): openpilot's 0x161 replaces the camera's, so it must carry the camera's warning.
  A line per change, at each 0x161 we send: "m:ss.ss camera FCA_ICON a FCA_ALT_ICON b ALERTS_1 c SOUNDS_1 d, ours same|<ours>"."""
  from opendbc.car import CanData
  from opendbc.car.hyundai.tests import gv70
  msgs = recorded.messages(name)
  base = recorded.t0(name)
  CI = recorded.make_interface(name)[2]
  out, prev, cam, cc_sp, started = [], None, None, None, False
  for m in msgs:
    w = m.which()
    if w == "can":
      frames = [CanData(f.address, bytes(f.dat), f.src) for f in m.can if f.src <= 2]
      for f in frames:
        if f.address == 0x161 and f.src == 2:
          cam = recorded.decode(0x161, f.dat, FCA_SIGNALS)
      CI.update([(m.logMonoTime, frames)])
      started = True
    elif w == "carControlSP":
      cc_sp = m.carControlSP
    elif w == "carControl" and started and cam is not None:
      _, sends = CI.apply(gv70.fill_carcontrol(m.carControl).as_reader(), gv70.fill_carcontrol_sp(cc_sp), m.logMonoTime)
      ours = [recorded.decode(a, d, FCA_SIGNALS) for a, d, _ in sends if a == 0x161]
      if not ours:
        continue
      line = "camera " + " ".join(f"{k} {cam[k]}" for k in FCA_SIGNALS) + ", ours " + \
             ("same" if ours[0] == cam else " ".join(f"{k} {ours[0][k]}" for k in FCA_SIGNALS))
      if line != prev:
        out.append(f"{fmt((m.logMonoTime - base) / 1e9)} {line}")
        prev = line
  return out


def _channel(channel: str):
  def replay(name: str) -> list[str]:
    return list(getattr(_sim(name, False), channel))
  replay.__name__ = channel
  return replay


# a channel per Output field; planner: a line per change of the planner's aTarget (to 0.5 m/s^2) or shouldStop:
# "m:ss.ss a <aTarget> [stop] <source> v <vEgo>"
REPLAYS = {f.name: _channel(f.name) for f in dataclasses.fields(Output) if f.name != "plan"}
REPLAYS |= {"guard": guard, "banner": banner, "plannerd": REPLAYS["planner"], "long_main": long_main, "fault": fault, "mads": mads,
            "fca": fca}

VOTE = ("offramp_", "navsnap_", "navdrop_", "bigdrop_", "sl_", "school_", "schoolramp_", "schoolturn_", "overspeed_", "curve_b2_", "limit_")
FOLLOW = ("mainlong_ab_", "mainlong_b2_", "mainlong_b3_", "mainlong_b5_", "sloffset_", "overspeed_", "school_ab_", "offramp_", "bigdrop_",
          "sl_b3_")
STOPS = ("crawl_", "earlystop_", "relaunch_", "cue_", "launch", "gasrelease_", "softstop_", "late_", "stop", "red", "slowgain_", "fcw_")
CUES = ("cue_", "nocue_", "curvymiss_", "stopsign_", "crawl_ae_", "late_", "stop", "red", "flashred_")
E2E = ("leaddep_", "lead_depart_", "earlystop_", "crawl_", "relaunch_", "greenchime_")
SCCV = ("sccv_",)


def applicable(name: str) -> list[str]:
  out = []
  if name.startswith(VOTE):
    out += ["vote", "over_speed"]
  if name.startswith(FOLLOW):
    out += ["follow", "follow_alert"]
  if name.startswith("cruisebtn_"):
    out += ["follow", "follow_alert", "set_speed"]
  if name.startswith(("cruisebtn_",) + FOLLOW[:4]):  # with a long MAIN in carState
    out.append("main_alert")
  if name.startswith("fault_"):
    out.append("fault")
  if name.startswith("fca_"):
    out.append("fca")
  if name.startswith(("shutdown_", "steerfault_")):
    out.append("mads")
  if name.startswith(E2E):
    out.append("e2e")
  if name.startswith(STOPS) and not name.startswith(("stopsign_",)):
    out += ["early_stop", "planner"]
  if name.startswith(SCCV):
    out.append("planner")
  if name.startswith(CUES):
    out += ["red_cue", "stop_cue"]
  # by the services the fixture logged, not its name (map_sign only on the mapss_ fixtures); env-dependent: the map channels (and the stop
  # cue's map half) need $GV70_SIGNALS
  if map_replayed(name):
    out += [r for r in ("stop_cue",) + MAP_CHANNELS if r not in ("light", "banner", "map_sign") and r not in out]
    if name.startswith("wfg_"):
      out.append("banner")
    if fixtures.has_clip(name):
      out.append("light")
    if name.startswith("mapss_"):
      out.append("map_sign")
  return out
