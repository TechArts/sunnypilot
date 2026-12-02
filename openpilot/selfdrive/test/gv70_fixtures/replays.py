"""Replays of the GV70 fixtures through the current planner-side and card-side helpers, open loop: the recorded car, model, radar and map
messages go in, in log order; what the helpers decide comes out as compact event lines "m:ss.ss event detail" (fixtures.fmt).

One pass per fixture (simulate) drives, like the device does:
- card, per carState (100 Hz): VCruiseHelper + SpeedLimitFollow on the recorded buttons, cruise state and carControl.enabled, with the limit
  of the vote below. A follow already running at the fixture's first frame is warm-started from the recorded carStateSP, its saved offset
  for that limit's class from the recorded offset, the other class from the drive's initData params.
- planner, per modelV2 (20 Hz): E2EAlertsHelper (lead-depart / green), RedLightAlertHelper, StopCueHelper, OverSpeedAlertHelper (on the
  limit in force from the previous frame, as LongitudinalPlannerSP.update runs before update_targets), the speed-limit follow events and
  their alert text, then SpeedLimitVote on the dash / nav / OSM (valid and at most LIMIT_MAX_MAP_DATA_AGE old) / school sign, with OSM's
  limit ahead at mapd's distance less the travel since it was published.
- early stop, per longitudinalPlan: early_stop() on the recorded vEgo, aTarget, modelV2 and lead, latched while carControl.longActive.
Params are a stub: the alerts on, SpeedLimitOverSpeedAlert 10, imperial; the profile is DEFAULT_PROFILE (the repo's defaults, not the
driver's saved profile), so a default change shows in the pins.

A separate pass (planner_frames) runs the whole LongitudinalPlanner per modelV2 on the recorded inputs (the "planner" channel: its aTarget,
shouldStop and source), with default Params. It replaces the old-log replay_planner_gv70.py (archived in the notes'
tools/analysis/oneoff/): its windows (stop, red, launch1-3) and study_launch_gv70.py's logged launches are fixtures."""
import contextlib
import dataclasses
from types import SimpleNamespace
from unittest import mock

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
  """card.py's set-speed path: VCruiseHelper.update_v_cruise / initialize_v_cruise, then SpeedLimitFollow.update / publish.
  Until the replay has seen a MAIN press of its own, a recorded follow is adopted (the long MAIN that started it came before the window):
  following, its saved offset for the limit's class from the recorded offset (builds before the low-limit cap published the saved one)."""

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
    f.offsets[limit_u >= freeway_min(f.speed_limit_cfg, False)] = round(cs_sp.speedLimitFollowOffset)

  def step(self, cs, cs_sp, enabled, resolver):
    from openpilot.sunnypilot.selfdrive.car.speed_limit_follow import ButtonType
    if self.cs_prev is None:
      self.vch.v_cruise_kph, self.vch.v_cruise_cluster_kph = cs.vCruise, cs.vCruiseCluster
      self.vch.enabled_prev = self.enabled_prev = enabled
    self.saw_main_press |= any(getattr(b.type, "raw", b.type) == ButtonType.mainCruise and b.pressed for b in cs.buttonEvents)
    if not self.saw_main_press and cs_sp.speedLimitFollow and enabled and not self.follow.follow:
      self._adopt(cs, cs_sp, resolver)
    self.vch.update_v_cruise(cs, enabled, False)
    if enabled and not self.enabled_prev:
      self.vch.initialize_v_cruise(self.cs_prev, self.initial_speed, False)
    self.follow.update(cs, cs_sp, enabled, resolver, self.vch, False)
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


def simulate(name: str, profile=None) -> Output:
  from openpilot.selfdrive.controls.lib.longitudinal_planner import early_stop
  from openpilot.sunnypilot.selfdrive.controls.lib.e2e_alerts_helper import E2EAlertsHelper
  from openpilot.cereal import custom
  from openpilot.sunnypilot.selfdrive.car.speed_limit_follow import SpeedLimitFollowAlert
  from openpilot.sunnypilot.selfdrive.controls.lib.over_speed_alert import OverSpeedAlertHelper
  from openpilot.sunnypilot.selfdrive.controls.lib.red_light_alert import RedLightAlertHelper
  from openpilot.sunnypilot.selfdrive.controls.lib.stop_cue import StopCueHelper
  from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE
  from openpilot.sunnypilot.selfdrive.selfdrived.events import speed_limit_follow_alert
  profile = profile or DEFAULT_PROFILE
  values = dict(PARAMS)
  out = Output()
  with _patched_params(values):
    params = FakeParams(values)
    e2e = E2EAlertsHelper(SimpleNamespace(carFingerprint="GENESIS_GV70_2ND_GEN"), profile.green_light)
    red = RedLightAlertHelper(True, profile.red_light)
    stop = StopCueHelper(True, profile)
    over = OverSpeedAlertHelper(profile.over_speed, profile.speed_limit)
    card = Card(name, params, profile)
    planner = Planner(profile)
    follow_alert = None  # the planner's follow alert, started from the card's state on the first model frame (no warm-start alert)
    latest: dict = {}
    t_of: dict = {}
    vote_prev = follow_prev = None
    latched = False
    # alert texts are rendered as selfdrived does: with the carState of its first step after the plan carrying the event was published
    # (route ab 1:15.6: event at the 75.577 model frame, plan out at 75.595, rendered at 75.605 with cruise already shown off)
    pending_alerts: list[str] = []
    plan_out = False
    for t, w, msg in fixtures.events(name):
      latest[w], t_of[w] = msg, t
      if w == "longitudinalPlanSP" and pending_alerts:
        plan_out = True
      if w == "carState":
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
        sm = {"carState": cs, "modelV2": msg, "radarState": latest["radarState"], "carControl": latest["carControl"], "carStateSP": cs_sp_now,
              "longitudinalPlanSP": lp_sp}
        ev = Events()
        e2e.update(sm, ev)
        red.update(sm, ev)
        stop.update(sm, ev, red.stop_ahead, red.enabled)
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
            out.stop_cue.append(f"{fmt(t)} stop sign cue {_mph(cs.vEgo)} mph")
          elif n == "brakeNowAlert":
            out.stop_cue.append(f"{fmt(t)} BRAKE! cue {_mph(cs.vEgo)} mph accel {msg.action.desiredAcceleration:.2f}")
          elif n == "overSpeedAlert":
            follow = f" follow {card.out.speedLimitFollowOffset:+.0f}" if card.out.speedLimitFollow else ""
            out.over_speed.append(f"{fmt(t)} over-speed chime {_mph(cs.vEgo)} mph in {_mph(planner.in_force)}{follow}")
          elif n == "speedLimitFollowActive":
            pending_alerts.append("follow")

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


def planner_frames(name: str, profile=None):
  """The full LongitudinalPlanner (the GV70 as card detects it, the profile, default Params) on the recorded inputs, open loop: per modelV2
  frame with every input seen, (t, carState, planner) after its update. Services a fixture lacks are default messages."""
  from openpilot.common.prefix import OpenpilotPrefix
  from openpilot.selfdrive.test.longitudinal_maneuvers.harness import PLANNER_SERVICES, gv70_planner, planner_sm
  from openpilot.sunnypilot.selfdrive.driver_profile import DEFAULT_PROFILE
  need = ("carState", "carControl", "controlsState", "radarState", "selfdriveState", "carStateSP")
  with OpenpilotPrefix():
    planner = None
    latest: dict = {}
    for t, w, msg in fixtures.events(name):
      latest[w] = msg
      if w != "modelV2" or any(k not in latest for k in need):
        continue
      cs = latest["carState"]
      if planner is None:
        planner = gv70_planner(profile or DEFAULT_PROFILE, init_v=cs.vEgo, init_a=cs.aEgo)
      planner.update(planner_sm(**{k: latest[k] for k in PLANNER_SERVICES if k in latest}))
      yield t, cs, planner


def planner(name: str) -> list[str]:
  """A line per change of the planner's aTarget (to 0.5 m/s^2) or shouldStop: "m:ss.ss a <aTarget> [stop] <source> v <vEgo>"."""
  from openpilot.cereal import log
  names = {v: k for k, v in log.LongitudinalPlan.LongitudinalPlanSource.schema.enumerants.items()}
  out, prev = [], None
  for t, cs, p in planner_frames(name):
    key = (round(p.output_a_target * 2) / 2 + 0., p.output_should_stop)
    if key != prev:
      out.append(f"{fmt(t)} a {key[0]:+.1f}{' stop' if key[1] else ''} {names[int(p.mpc.source)]} v {cs.vEgo:.2f}")
      prev = key
  return out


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
  "follow_alert": _channel("follow_alert"),
  "early_stop": _channel("early_stop"),
  "planner": planner,
}

VOTE = ("offramp_", "navsnap_", "navdrop_", "bigdrop_", "sl_b3_", "school_", "schoolramp_", "overspeed_", "curve_b2_")
FOLLOW = ("mainlong_ab_", "mainlong_b2_", "mainlong_b3_", "mainlong_b5_", "sloffset_", "overspeed_", "school_ab_", "offramp_", "bigdrop_",
          "sl_b3_")
STOPS = ("crawl_", "earlystop_", "relaunch_", "cue_", "launch", "gasrelease_", "softstop_", "late_", "stop", "red")
CUES = ("cue_", "nocue_", "curvymiss_", "stopsign_", "crawl_ae_", "late_", "stop", "red")
E2E = ("leaddep_", "earlystop_", "crawl_", "relaunch_")


def applicable(name: str) -> list[str]:
  out = []
  if name.startswith(VOTE) or name in ("sl_93_winnetka", "sl_84_ca138"):
    out += ["vote", "over_speed"]
  if name.startswith(FOLLOW):
    out += ["follow", "follow_alert"]
  if name.startswith(E2E):
    out.append("e2e")
  if name.startswith(STOPS) and not name.startswith(("stopsign_",)):
    out += ["early_stop", "planner"]
  if name.startswith(CUES) or name in ("stop", "red"):
    out += ["red_cue", "stop_cue"]
  return out
