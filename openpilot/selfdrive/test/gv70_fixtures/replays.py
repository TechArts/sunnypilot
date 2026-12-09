"""Replays of the GV70 fixtures through the current planner-side and card-side helpers, open loop: the recorded car, model, radar and map
messages go in, in log order; what the helpers decide comes out as compact event lines "m:ss.ss event detail" (fixtures.fmt).

One pass per fixture (simulate) drives, like the device does:
- card, per carState (100 Hz): VCruiseHelper + SpeedLimitFollow on the recorded buttons, cruise state and carControl.enabled, with the limit
  of the vote below (channels follow, and set_speed: the set speed and engagement). A follow already running at the fixture's first frame is
  warm-started from the recorded carStateSP, its saved offset for that limit's class from the recorded offset, the other class from the
  drive's initData params.
- selfdrived, per carState: MainNotAccepted on the recorded buttons and cruise state, its alert text as main_not_accepted_alert renders it
  (channel main_alert).
- planner, per modelV2 (20 Hz): E2EAlertsHelper (lead-depart / green), RedLightAlertHelper, StopCueHelper, OverSpeedAlertHelper (on the
  limit in force from the previous frame, as LongitudinalPlannerSP.update runs before update_targets), the speed-limit follow events and
  their alert text, then SpeedLimitVote on the dash / nav / OSM (valid and at most LIMIT_MAX_MAP_DATA_AGE old) / school sign, with OSM's
  limit ahead at mapd's distance less the travel since it was published.
- early stop, per longitudinalPlan: early_stop() on the recorded vEgo, aTarget, modelV2 and lead, latched while carControl.longActive.
- wait-for-green shadow, per modelV2, on fixtures with gpsLocationSP and $GV70_SIGNALS (the signals npz): WaitForGreen on the map lookup,
  radarTracks and trafficLightSP after the red-light helper (its stop-sign distance feeds the stop cue's map half), then AccelBoost's map
  hold on signal_ahead_m(): channels wfg (would hold, cross alarm), guard (the start-on-red guard's hold, wait_for_green.guard_hold),
  map_hold, yellow (yellowWouldBrake).
- traffic_lightd, per modelV2, on fixtures with clip.npz: TrafficLightD.step on the clip's frames (the plan's waitForGreen of the frame
  before opens the approach window); its trafficLightSP replaces the logged one, and its state changes are the light channel.
Params are a stub: the alerts on, SpeedLimitOverSpeedAlert 10, imperial; the profile is DEFAULT_PROFILE (the repo's defaults, not the
driver's saved profile), so a default change shows in the pins.

A separate pass (planner_frames) runs the whole LongitudinalPlanner per modelV2 on the recorded inputs (the "planner" channel: its aTarget,
shouldStop and source), with default Params and without the map lookup; "plannerd" is the same pass as plannerd builds it, with the
wait-for-green lookup on $GV70_SIGNALS, so the map hold and holds built on the lookup act on its plan. It replaces the old-log
replay_planner_gv70.py (archived in the notes' tools/analysis/oneoff/): its windows (stop, red, launch1-3) and study_launch_gv70.py's
logged launches are fixtures."""
import contextlib
import dataclasses
import functools
import os
from collections import defaultdict
from types import SimpleNamespace
from unittest import mock

import numpy as np

from openpilot.common.constants import CV
from openpilot.selfdrive.test.gv70_fixtures import fixtures
from openpilot.selfdrive.test.gv70_fixtures.fixtures import fmt

PARAMS = {"GreenLightAlert": True, "LeadDepartAlert": True, "RedLightAlert": True, "SpeedLimitOverSpeedAlert": 10, "IsMetric": False,
          "SpeedLimitFollowOffsetStreet": 5, "SpeedLimitFollowOffsetFreeway": 15, "SpeedLimitMode": 2, "CustomAccIncrementsEnabled": False}


class FakeParams:
  def __init__(self, values: dict):
    self.values = values

  def get(self, key, return_default=False, block=False):
    return self.values.get(key)

  def get_bool(self, key, block=False):
    return bool(self.values.get(key, False))

  def put(self, key, value, block=False):
    self.values[key] = value

  def put_bool(self, key, value, block=False):
    self.values[key] = bool(value)


class Events:
  def __init__(self):
    self.names: list[str] = []

  def add(self, name):
    from openpilot.cereal import custom
    self.names.append(_EVENT_NAMES.setdefault(0, {v: k for k, v in custom.OnroadEventSP.EventName.schema.enumerants.items()})[name])

  def clear(self):
    self.names = []


_EVENT_NAMES: dict = {}


class _Override:
  """A recorded message with some fields replaced by the replay's own values."""

  def __init__(self, msg, **fields):
    self._msg, self._fields = msg, fields

  def __getattr__(self, k):
    return self._fields[k] if k in self._fields else getattr(self._msg, k)


@contextlib.contextmanager
def _patched_params(values):
  from openpilot.sunnypilot.selfdrive.car import cruise_ext
  from openpilot.sunnypilot.selfdrive.controls.lib import e2e_alerts_helper, over_speed_alert, red_light_alert
  with contextlib.ExitStack() as stack:
    for mod in (cruise_ext, e2e_alerts_helper, over_speed_alert, red_light_alert):
      stack.enter_context(mock.patch.object(mod, "Params", lambda: FakeParams(values)))
    yield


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

  def __init__(self, name: str, params: FakeParams, profile):
    from opendbc.car.hyundai.tests.gv70 import car_params
    from openpilot.selfdrive.car.cruise import VCruiseHelper
    from openpilot.sunnypilot.selfdrive.car.speed_limit_follow import SpeedLimitFollow
    cp, cp_sp = car_params()
    init = fixtures.init_params(name)
    for key, default in (("SpeedLimitFollowOffsetStreet", 5), ("SpeedLimitFollowOffsetFreeway", 15), ("CustomAccShortPressIncrement", 1),
                         ("CustomAccLongPressIncrement", 5)):
      params.values[key] = _int_param(init.get(key), default)
    params.values["CustomAccIncrementsEnabled"] = init.get("CustomAccIncrementsEnabled") == b"1"  # the drive's RES+/SET- step
    self.initial_speed = _int_param(init.get("InitialCruiseSpeedKph"), 0)
    self.vch = VCruiseHelper(cp, cp_sp)
    self.follow = SpeedLimitFollow(cp, cp_sp, params, profile)
    self.cs_prev = None
    self.enabled_prev = False
    self.saw_main_press = False
    self.out = SimpleNamespace(speedLimitFollow=False, speedLimitFollowOffset=0., speedLimitFollowClass="none", speedLimitFollowFeedback=0)

  def _adopt(self, cs, cs_sp, resolver):
    from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.common import freeway_min
    f = self.follow
    f.follow = f.resume_follow = f.main_long_used = True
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


class Planner:
  """The vote as SpeedLimitResolver._resolve_by_vote feeds it, with the resolver's last-limit state."""

  def __init__(self, profile):
    from openpilot.common.realtime import DT_MDL
    from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.vote import SpeedLimitVote
    self.vote = SpeedLimitVote(DT_MDL, profile.speed_limit)
    self.result = None
    self.speed_limit_last = 0.
    self.resolver = SimpleNamespace(speedLimitLast=0., speedLimitLastValid=False)
    self.in_force = 0.

  def step(self, t, cs, cs_sp, map_msg, t_map, t_gps):
    from openpilot.sunnypilot.selfdrive.controls.lib.speed_limit.speed_limit_resolver import vote_inputs
    osm, ahead, ahead_dist = vote_inputs(map_msg, max(t - t_map, t - t_gps), t - t_map, cs.vEgo)
    self.result = r = self.vote.update(cs_sp.speedLimit, cs_sp.navSpeedLimit, osm, cs_sp.speedLimitSchoolSign, cs.vEgo, False,
                                       ahead=ahead, ahead_dist=ahead_dist)
    self.in_force = r.in_force
    if r.limit > 0.:
      self.speed_limit_last = r.limit
    self.resolver = SimpleNamespace(speedLimitLast=self.speed_limit_last, speedLimitLastValid=self.speed_limit_last > 0.)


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
  map_hold: list = dataclasses.field(default_factory=list)
  yellow: list = dataclasses.field(default_factory=list)
  light: list = dataclasses.field(default_factory=list)
  set_speed: list = dataclasses.field(default_factory=list)
  main_alert: list = dataclasses.field(default_factory=list)


SIGNALS_ENV = "GV70_SIGNALS"
MAP_CHANNELS = ("wfg", "guard", "map_hold", "yellow", "light", "plannerd")  # empty or skipped without $GV70_SIGNALS (light: its approach half reads the map)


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
  """Why a replay's output can't be compared on this fixture in this environment: the map channels (and the stop cue on a fixture with
  gpsLocationSP, whose map half they feed) without $GV70_SIGNALS, light without the fixture's clip, long_main without its CAN; None when it
  can."""
  if replay == "light" and not fixtures.has_clip(name):
    return f"no {fixtures.CLIP}"
  if replay == "long_main" and not fixtures.index().get(name, {}).get("can"):
    return "no CAN in the fixture"
  if signals_path() is None and (replay in MAP_CHANNELS or (replay == "stop_cue" and "gpsLocationSP" in fixtures.services(name))):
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
  (ns in the replay's time base), alive (received within 10 periods), valid (the message's flag) and updated (since the last frame)."""

  def __init__(self, latest: dict, t: float, t_of: dict, valid_of: dict, updated: set):
    from openpilot.cereal.services import SERVICE_LIST
    super().__init__(latest)
    self.logMonoTime = defaultdict(int, {s: int(ts * 1e9) for s, ts in t_of.items()})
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


_TL_NAMES: dict = {}


def _tl_state(x) -> str:
  """A TrafficLightSP.State, as an int (the module constants) or an enum read off a message, by name."""
  if not _TL_NAMES:
    from openpilot.cereal import custom
    _TL_NAMES.update({v: k for k, v in custom.TrafficLightSP.State.schema.enumerants.items()})
  return _TL_NAMES[x] if isinstance(x, int) else str(x)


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
    from openpilot.sunnypilot.selfdrive.traffic_light.traffic_lightd import approach_of
    if not self.cam.covers(t):
      return []
    self.cam.now = t
    self.d.step(v_ego, t, approach_of(sm))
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


class _Shadow:
  """The wait-for-green shadow as plannerd runs it (LongitudinalPlannerSP.update, then LongitudinalPlanner.update's AccelBoost for the map
  hold) and its channels: would hold / cross alarm (wfg), the map hold (map_hold), yellowWouldBrake (yellow)."""

  def __init__(self, path: str, openpilot_longitudinal: bool):
    from openpilot.selfdrive.controls.lib.accel_boost import AccelBoost
    from openpilot.sunnypilot.selfdrive.controls.lib.wait_for_green import WaitForGreen
    self.wfg = WaitForGreen(_signals(path))
    self.boost = AccelBoost()
    self.openpilot_longitudinal = openpilot_longitudinal
    self.prev = (False, False, False, (False, "none"), False)

  def plan_step(self, sm, stop_dist: float | None) -> float | None:
    """wait_for_green.update after the red-light helper; returns the stop-sign cue's sign_m."""
    self.wfg.update(sm, stop_dist)
    return self.wfg.stop_sign_ahead_m()

  def hold_step(self, sm) -> None:
    from openpilot.selfdrive.car.cruise import V_CRUISE_MAX, V_CRUISE_UNSET
    from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
    cs, ctl = sm["carState"], sm["controlsState"]
    long_off = ctl.longControlState == LongCtrlState.off
    if (long_off if self.openpilot_longitudinal else not sm["selfdriveState"].enabled) or cs.vCruise == V_CRUISE_UNSET:
      self.boost.reset()
    v_cruise = 0. if ctl.forceDecel else min(cs.vCruise, V_CRUISE_MAX) * CV.KPH_TO_MS
    # the curve offset only gates the gain, not the hold
    self.boost.update(sm, sm["modelV2"].action.desiredAcceleration, 0., v_cruise, self.wfg.signal_ahead_m(),
                      self.wfg.light_ahead())
    self.wfg.map_hold = self.boost.hold

  def lines(self, t: float, cs, out: Output) -> None:
    w, v = self.wfg, cs.vEgo
    yellow = (w.yellow_would_brake, _tl_state(w.yellow_state) if w.yellow_would_brake else "none")
    hold, alarm, map_hold, yellow_prev, guard = self.prev
    if w.would_hold != hold:
      out.wfg.append(f"{fmt(t)} would hold on light {_tl_state(w.light_state)} crossing {min(w.crossing_age(), 99.):.1f} s" if w.would_hold
                     else f"{fmt(t)} would hold off v {v:.2f}")
    if w.would_alarm != alarm:
      out.wfg.append(f"{fmt(t)} cross alarm {'on' if w.would_alarm else 'off'} v {v:.2f} a {cs.aEgo:.2f}")
    if self.boost.hold != map_hold:
      out.map_hold.append(f"{fmt(t)} map hold on {self.boost.map_m:.0f} m v {v:.2f}" if self.boost.hold else f"{fmt(t)} map hold off v {v:.2f}")
    if yellow != yellow_prev:
      out.yellow.append(f"{fmt(t)} yellow brake on {yellow[1]} {w.ahead_distance:.0f} m accel {w.yellow_accel:.2f} v {v:.2f}" if yellow[0]
                        else f"{fmt(t)} yellow brake off v {v:.2f}")
    if w.guard_hold != guard:
      out.guard.append(f"{fmt(t)} guard hold {'on' if w.guard_hold else 'off'} v {v:.2f}")
    self.prev = (w.would_hold, w.would_alarm, self.boost.hold, yellow, w.guard_hold)

  def plan_sp(self):
    """The waitForGreen traffic_lightd reads off the published longitudinalPlanSP."""
    g = SimpleNamespace()
    self.wfg.fill(g)
    return g


def simulate(name: str, profile=None) -> Output:
  from openpilot.selfdrive.controls.lib.longitudinal_planner import early_stop
  from openpilot.sunnypilot.selfdrive.controls.lib.e2e_alerts_helper import E2EAlertsHelper
  from openpilot.cereal import custom
  from openpilot.sunnypilot.selfdrive.car.speed_limit_follow import SpeedLimitFollowAlert
  from openpilot.sunnypilot.selfdrive.controls.lib.over_speed_alert import OverSpeedAlertHelper
  from openpilot.sunnypilot.selfdrive.controls.lib.red_light_alert import RedLightAlertHelper
  from openpilot.sunnypilot.selfdrive.controls.lib.stop_cue import StopCueHelper
  from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE
  from openpilot.sunnypilot.selfdrive.selfdrived.events import main_not_accepted_alert, speed_limit_follow_alert
  from openpilot.sunnypilot.selfdrive.selfdrived.main_not_accepted import MainNotAccepted
  from opendbc.car.hyundai.tests.gv70 import car_params
  profile = profile or DEFAULT_PROFILE
  values = dict(PARAMS)
  out = Output()
  with _patched_params(values):
    params = FakeParams(values)
    e2e = E2EAlertsHelper(SimpleNamespace(carFingerprint="GENESIS_GV70_2ND_GEN"), profile.green_light)
    red = RedLightAlertHelper(True, profile.red_light)
    main_check, main_alert_prev = MainNotAccepted(*car_params()), False
    stop = StopCueHelper(True, profile)
    over = OverSpeedAlertHelper(profile.over_speed, profile.speed_limit)
    card = Card(name, params, profile)
    planner = Planner(profile)
    follow_alert = None  # the planner's follow alert, started from the card's state on the first model frame (no warm-start alert)
    latest: dict = {}
    t_of: dict = {}
    vote_prev = follow_prev = set_prev = None
    latched = False
    # alert texts are rendered as selfdrived does: with the carState of its first step after the plan carrying the event was published
    # (route ab 1:15.6: event at the 75.577 model frame, plan out at 75.595, rendered at 75.605 with cruise already shown off)
    pending_alerts: list[str] = []
    plan_out = False
    cp = fixtures.head(name, "carParams")
    path = signals_path() if map_replayed(name) else None
    shadow = None if path is None else _Shadow(path, cp is None or cp.openpilotLongitudinalControl)
    c = fixtures.clip(name)
    light = None if c is None else _Light(c)
    valid_of: dict = {}
    updated: set = set()  # since the last planner frame
    for (t, w, msg), ok in zip(fixtures.events(name), fixtures.valid(name), strict=True):
      if w == "trafficLightSP" and light is not None:
        continue  # the replayed traffic_lightd's instead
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
          resolver = planner.resolver if planner.result is not None else latest.get("longitudinalPlanSP", None)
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
                    "longitudinalPlanSP": SimpleNamespace(speedLimit=SimpleNamespace(resolver=planner.resolver))}
          for _ in pending_alerts:
            out.follow_alert.append(f"{fmt(t)} {speed_limit_follow_alert(None, cs_now, sm_now, False, 0, None).alert_text_1}")
          pending_alerts, plan_out = [], False

      elif w == "longitudinalPlan":
        cc, cs, model, radar = (latest.get(k) for k in ("carControl", "carState", "modelV2", "radarState"))
        if None in (cc, cs, model, radar):
          continue
        was = latched
        latched = cc.longActive and early_stop(cs.vEgo, msg.aTarget, model, radar.leadOne, latched)
        if latched != was:
          if latched:
            out.early_stop.append(f"{fmt(t)} fires v {cs.vEgo:.2f}")
          else:
            out.early_stop.append(f"{fmt(t)} {'releases' if cc.longActive else 'long off'} v {cs.vEgo:.2f}")

      elif w == "modelV2":
        need = ("carState", "carControl", "radarState", "carStateSP")
        if any(k not in latest for k in need):
          continue
        cs, cs_sp = latest["carState"], latest["carStateSP"]
        cs_sp_now = _Override(cs_sp, speedLimitFollow=card.out.speedLimitFollow, speedLimitFollowOffset=card.out.speedLimitFollowOffset,
                              speedLimitFollowClass=card.out.speedLimitFollowClass, speedLimitFollowFeedback=card.out.speedLimitFollowFeedback)
        lp_sp = SimpleNamespace(speedLimit=SimpleNamespace(resolver=planner.resolver))
        if light is not None:
          plan = SimpleNamespace(waitForGreen=shadow.plan_sp() if shadow is not None else _default("longitudinalPlanSP").waitForGreen)
          tl_sm = {"longitudinalPlanSP": plan, "modelV2": msg, "extrinsicsCalibration": latest["extrinsicsCalibration"]
                   if "extrinsicsCalibration" in latest else _default("extrinsicsCalibration")}
          for m in light.step(t, cs.vEgo, tl_sm, out.light):
            latest["trafficLightSP"], t_of["trafficLightSP"], valid_of["trafficLightSP"] = m.trafficLightSP, t, m.valid
            updated.add("trafficLightSP")
        sm = _SubMaster(latest, t, t_of, valid_of, updated)
        updated.clear()
        sm["carStateSP"], sm["longitudinalPlanSP"] = cs_sp_now, lp_sp
        ev = Events()
        e2e.update(sm, ev)
        red.update(sm, ev)
        sign_m = None if shadow is None else shadow.plan_step(sm, red.stop_dist)
        stop.update(sm, ev, red.stop_ahead, red.enabled, sign_m)
        over.update(sm, planner.in_force, ev, planner.speed_limit_last)
        if follow_alert is None:
          active = card.out.speedLimitFollow and sm["carControl"].enabled
          follow_alert = SpeedLimitFollowAlert(active, round(card.out.speedLimitFollowOffset),
                                               card.out.speedLimitFollowClass if active else "none", card.out.speedLimitFollowFeedback)
        if follow_alert.update(sm["carStateSP"], sm["carControl"].enabled):
          ev.add(custom.OnroadEventSP.EventName.speedLimitFollowActive)
        lead = sm["radarState"].leadOne
        for n in ev.names:
          if n == "e2eChime":
            kind = "green" if e2e.green_light_alert else "lead_depart"
            out.e2e.append(f"{fmt(t)} {kind} chime vLead {lead.vLead:.2f} dRel {lead.dRel:.1f}" if lead.present else f"{fmt(t)} {kind} chime")
          elif n == "redLightAlert":
            out.red_cue.append(f"{fmt(t)} red cue {_mph(cs.vEgo)} mph a {cs.aEgo:.2f}")
          elif n == "stopSignAlert":
            mapped = f" map {sign_m:.0f} m" if sign_m is not None and stop.camera_marked else ""
            out.stop_cue.append(f"{fmt(t)} stop sign cue {_mph(cs.vEgo)} mph{mapped}")
          elif n == "brakeNowAlert":
            out.stop_cue.append(f"{fmt(t)} BRAKE! cue {_mph(cs.vEgo)} mph accel {msg.action.desiredAcceleration:.2f}")
          elif n == "overSpeedAlert":
            follow = f" follow {card.out.speedLimitFollowOffset:+.0f}" if card.out.speedLimitFollow else ""
            out.over_speed.append(f"{fmt(t)} over-speed chime {_mph(cs.vEgo)} mph in {_mph(planner.in_force)}{follow}")
          elif n == "speedLimitFollowActive":
            pending_alerts.append("follow")

        if shadow is not None:
          shadow.hold_step(sm)
          shadow.lines(t, cs, out)

        gps_service = "gpsLocationExternal" if "gpsLocationExternal" in latest else "gpsLocation"
        if "liveMapDataSP" not in latest or gps_service not in latest:
          continue
        planner.step(t, cs, cs_sp, latest["liveMapDataSP"], t_of["liveMapDataSP"], t_of[gps_service])
        r = planner.result
        key = (_mph(r.limit), r.from_map, _mph(r.in_force))
        if key != vote_prev:
          src = "none" if r.limit <= 0. else "map" if r.from_map else "car"
          extra = f" in_force {key[2]}" if key[2] != key[0] else ""
          out.vote.append(f"{fmt(t)} limit {key[0]} {src}{extra} at {_mph(cs.vEgo)} mph")
          vote_prev = key
  return out


_SIM_CACHE: dict = {}


def _sim(name: str) -> Output:
  if name not in _SIM_CACHE:
    _SIM_CACHE.clear()
    _SIM_CACHE[name] = simulate(name)
  return _SIM_CACHE[name]


def planner_frames(name: str, profile=None, with_map: bool = False):
  """The full LongitudinalPlanner (the GV70 as card detects it, the profile, default Params) on the recorded inputs, open loop: per modelV2
  frame with every input seen, (t, carState, planner) after its update. Services a fixture lacks are default messages.
  with_map: as plannerd builds it, with the wait-for-green map lookup on $GV70_SIGNALS (so the map hold and anything else built on the
  lookup act on the plan), fed the recorded gpsLocationSP, radarTracks and trafficLightSP with their log times, liveness and updates."""
  from openpilot.common.prefix import OpenpilotPrefix
  from openpilot.selfdrive.test.longitudinal_maneuvers.harness import PLANNER_SERVICES, gv70_planner, planner_sm
  from openpilot.sunnypilot.selfdrive.controls.lib.wait_for_green import WaitForGreen
  from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE
  need = ("carState", "carControl", "controlsState", "radarState", "selfdriveState", "carStateSP")
  services = PLANNER_SERVICES + (_SHADOW_SERVICES if with_map else ())
  with OpenpilotPrefix():
    planner = None
    latest: dict = {}
    t_of: dict = {}
    valid_of: dict = {}
    updated: set = set()  # since the last model frame
    for (t, w, msg), ok in zip(fixtures.events(name), fixtures.valid(name), strict=True):
      latest[w], t_of[w], valid_of[w] = msg, t, ok
      updated.add(w)
      if w != "modelV2" or any(k not in latest for k in need):
        continue
      cs = latest["carState"]
      if planner is None:
        planner = gv70_planner(profile or DEFAULT_PROFILE, init_v=cs.vEgo, init_a=cs.aEgo)
        if with_map:
          planner.wait_for_green = WaitForGreen(_signals(signals_path()), config=(profile or DEFAULT_PROFILE).wait_for_green)
      if with_map:
        real = _SubMaster(latest, t, t_of, valid_of, updated)
        sm = planner_sm(real.logMonoTime, **{k: latest[k] for k in services if k in latest})
        for s in _SHADOW_SERVICES:
          sm.alive[s], sm.valid[s], sm.updated[s] = real.alive[s], real.valid[s], real.updated[s]
      else:
        sm = planner_sm(**{k: latest[k] for k in services if k in latest})
      updated.clear()
      planner.update(sm)
      yield t, cs, planner


_SHADOW_SERVICES = ("gpsLocationSP", "radarTracks", "trafficLightSP")  # what plannerd subscribes for the wait-for-green lookup


def _planner_lines(frames) -> list[str]:
  from openpilot.cereal import log
  names = {v: k for k, v in log.LongitudinalPlan.LongitudinalPlanSource.schema.enumerants.items()}
  out, prev = [], None
  for t, cs, p in frames:
    key = (round(p.output_a_target * 2) / 2 + 0., p.output_should_stop)
    if key != prev:
      out.append(f"{fmt(t)} a {key[0]:+.1f}{' stop' if key[1] else ''} {names[int(p.mpc.source)]} v {cs.vEgo:.2f}")
      prev = key
  return out


def planner(name: str) -> list[str]:
  """A line per change of the planner's aTarget (to 0.5 m/s^2) or shouldStop: "m:ss.ss a <aTarget> [stop] <source> v <vEgo>"."""
  return _planner_lines(planner_frames(name))


def plannerd(name: str) -> list[str]:
  """The planner channel with the map lookup plannerd runs (planner_frames with_map): the map hold, and any hold built on the
  wait-for-green lookup, show in its aTarget / shouldStop. A map channel (needs $GV70_SIGNALS)."""
  return _planner_lines(planner_frames(name, with_map=True))


def fault(name: str) -> list[str]:
  """The recorded accFaulted / canError / canBusMissing selfdrived would still raise with the shutdown filter
  (helpers.ShutdownFaultFilter), stepped per carState on the latest onroadEvents and pandaStates: a line per change of the kept faults,
  "m:ss <fault,...|none> gear <gear> v <vEgo>"."""
  from openpilot.cereal import log
  from openpilot.selfdrive.selfdrived.helpers import ShutdownFaultFilter
  names = {v: k for k, v in log.OnroadEvent.EventName.schema.enumerants.items()}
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


def long_main(name: str) -> list[str]:
  """The car-side long MAIN on the fixture's CAN (opendbc's recorded.long_main through the current CarInterface): the car's long bit, the
  engine's limiter, the camera's main, the main openpilot shows the car (show_main) and our short MAIN runs. Needs a fixture with CAN."""
  from opendbc.sunnypilot.car.hyundai.tests import recorded
  return recorded.long_main(name)


def _channel(channel: str):
  def replay(name: str) -> list[str]:
    return list(getattr(_sim(name), channel))
  replay.__name__ = channel
  return replay


REPLAYS = {
  "vote": _channel("vote"),
  "over_speed": _channel("over_speed"),
  "e2e": _channel("e2e"),
  "red_cue": _channel("red_cue"),
  "stop_cue": _channel("stop_cue"),
  "follow": _channel("follow"),
  "set_speed": _channel("set_speed"),
  "main_alert": _channel("main_alert"),
  "follow_alert": _channel("follow_alert"),
  "early_stop": _channel("early_stop"),
  "wfg": _channel("wfg"),
  "guard": _channel("guard"),
  "map_hold": _channel("map_hold"),
  "yellow": _channel("yellow"),
  "light": _channel("light"),
  "planner": planner,
  "long_main": long_main,
  "plannerd": plannerd,
  "fault": fault,
}

VOTE = ("offramp_", "navsnap_", "navdrop_", "bigdrop_", "sl_b3_", "school_", "schoolramp_", "overspeed_", "curve_b2_")
FOLLOW = ("mainlong_ab_", "mainlong_b2_", "mainlong_b3_", "mainlong_b5_", "sloffset_", "overspeed_", "school_ab_", "offramp_", "bigdrop_",
          "sl_b3_")
STOPS = ("crawl_", "earlystop_", "relaunch_", "cue_", "launch", "gasrelease_", "softstop_", "late_", "stop", "red", "slowgain_")
CUES = ("cue_", "nocue_", "curvymiss_", "stopsign_", "crawl_ae_", "late_", "stop", "red")
E2E = ("leaddep_", "earlystop_", "crawl_", "relaunch_")


def applicable(name: str) -> list[str]:
  out = []
  if name.startswith(VOTE) or name in ("sl_93_winnetka", "sl_84_ca138"):
    out += ["vote", "over_speed"]
  if name.startswith(FOLLOW):
    out += ["follow", "follow_alert"]
  if name.startswith("cruisebtn_"):
    out += ["follow", "follow_alert", "set_speed"]
  if name.startswith(("cruisebtn_", "mainlong_ab_", "mainlong_b2_", "mainlong_b3_", "mainlong_b5_")):  # with a long MAIN in carState
    out.append("main_alert")
  if name.startswith("fault_"):
    out.append("fault")
  if name.startswith(E2E):
    out.append("e2e")
  if name.startswith(STOPS) and not name.startswith(("stopsign_",)):
    out += ["early_stop", "planner"]
  if name.startswith(CUES) or name in ("stop", "red"):
    out += ["red_cue", "stop_cue"]
  # by the services the fixture logged, not its name; env-dependent: the map channels (and the stop cue's map half) need $GV70_SIGNALS
  if map_replayed(name):
    out += [r for r in ("stop_cue", "wfg", "guard", "map_hold", "yellow") if r not in out]
    if fixtures.has_clip(name):
      out.append("light")
  return out
