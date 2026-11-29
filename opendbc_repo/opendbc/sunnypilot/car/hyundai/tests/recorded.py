"""Replays of recorded GV70 drive windows ("fixtures") through the CURRENT CarInterface (CarState update + CarController apply), open loop.

The fixtures live outside the repo (they hold GPS tracks): the root comes from env GV70_FIXTURES only; without it (or without openpilot's
LogReader) the tests skip. Layout: <root>/index.json ({name: {route, segs, can, ...}}) and <root>/<name>/<route>--<seg>/rlog.zst.

Time base: t = (logMonoTime - first carState logMonoTime of segment 0) / 1e9, printed m:ss.ss.

The recorded CAN (src <= 2) goes to CI.update at every recorded `can` event (as card does), the recorded carControl / carControlSP to
CI.apply at every recorded carControl. The plant is open loop: what the replay shows is what the current code would have parsed and sent for
the same car and camera behaviour.

Each replay returns compact lines "m:ss.ss event detail", only edges and changes. recorded_expected.json pins them (test_recorded_can.py).
"""
import hashlib
import json
import os
from dataclasses import dataclass, field

from opendbc.car.hyundai.tests import gv70
from opendbc.car.hyundai.tests.gv70 import DBC_NAME

ENV = "GV70_FIXTURES"
EXPECTED_PATH = os.path.join(os.path.dirname(os.path.abspath(__file__)), "recorded_expected.json")
SCC_CONTROL = 0x1A0  # the camera's cruise state (MainMode_ACC: its cruise main)
RUN_GAP = 0.045  # s: our short MAIN goes out on even frames only (and old builds' carControl jitters); frames this close are one run
PRESS_RUN_WINDOW = 1.0  # s after a long MAIN's release: a short MAIN run later than this is not this press's
NAV_MATCH = 1e-3  # m/s
NAV_WARMUP = 1.0  # s: HU_Navi_ISLW_PE is not yet received at the window start (the logged value is the old run's)

# fixtures with can: true that the current code cannot replay, with the reason
UNREPLAYABLE: dict[str, str] = {}

_MESSAGES: dict[str, list] = {}
_TRACES: dict[tuple, "Trace"] = {}


def root() -> str | None:
  path = os.environ.get(ENV)
  return os.path.expanduser(path) if path else None


def index() -> dict:
  r = root()
  if r is None:
    return {}
  with open(os.path.join(r, "index.json")) as f:
    return json.load(f)


def fixture_dir(name: str) -> str:
  r = root()
  if r is None:
    raise ValueError(f"{ENV} not set")
  return os.path.join(r, name)


def check_sha256(name: str, entry: dict) -> None:
  """The index's sha256 of each segment file (make_fixtures.py), so a changed fixture cannot silently move the pinned outputs."""
  for rel, want in entry.get("sha256", {}).items():
    with open(os.path.join(fixture_dir(name), rel), "rb") as f:
      got = hashlib.sha256(f.read()).hexdigest()
    if got != want:
      raise ValueError(f"fixture {name}: {rel} sha256 {got[:12]} != index {want[:12]}")


def messages(name):
  """LogReader events of all segment files of the fixture, in segment order (cached per process)."""
  if name not in _MESSAGES:
    from openpilot.tools.lib.logreader import LogReader
    entry = index()[name]
    check_sha256(name, entry)
    out = []
    for seg in sorted(entry["segs"]):
      path = os.path.join(fixture_dir(name), f"{entry['route']}--{seg}", "rlog.zst")
      out.extend(LogReader(path))
    _MESSAGES[name] = out
  return _MESSAGES[name]


def t0(name) -> int:
  entry = index()[name]
  first = sorted(entry["segs"])[0]
  if first != 0:
    raise ValueError(f"{name}: no segment 0")
  return next(m.logMonoTime for m in messages(name) if m.which() == "carState")


def fmt(t: float) -> str:
  """Route time as m:ss.ss (rounded first, so 59.996 s is 1:00.00)."""
  m, s = divmod(t, 60.0)
  if round(s, 2) >= 60.0:
    m, s = m + 1, 0.0
  return f"{int(m)}:{s:05.2f}"


def skip_reason() -> str | None:
  """Why the recorded tests cannot run here (None: they can)."""
  if root() is None:
    return "GV70_FIXTURES not set"
  try:
    import openpilot.tools.lib.logreader  # noqa: F401
  except ImportError:
    return "openpilot LogReader not importable"
  return None


def applicable(name) -> list[str]:
  entry = index().get(name, {})
  if not entry.get("can") or name in UNREPLAYABLE:
    return []
  if name.startswith("mainlong_"):
    return ["long_main", "buttons"]
  if name.startswith("distbtn_"):
    return ["distance_popup", "buttons"]
  if name.startswith(("lanesafety_", "sloffset_")):
    return ["buttons"]
  if name in ("sl_93_winnetka", "sl_84_ca138"):
    return ["nav_limit"]
  return []


# --- decoding ----------------------------------------------------------------------------------------------------------------------------

_SIGS: dict[int, dict] = {}


def decode(addr: int, dat: bytes, names) -> dict[str, int]:
  """Raw values of little-endian DBC signals (all the ones used here are)."""
  if addr not in _SIGS:
    from opendbc.can.dbc import DBC
    _SIGS[addr] = DBC(DBC_NAME).addr_to_msg[addr].sigs
  sigs = _SIGS[addr]
  raw = int.from_bytes(dat, "little")
  out = {}
  for n in names:
    s = sigs[n]
    assert s.is_little_endian
    out[n] = (raw >> s.start_bit) & ((1 << s.size) - 1)
  return out


# --- the replay --------------------------------------------------------------------------------------------------------------------------

@dataclass
class CanStep:
  """CarState after one recorded can event."""
  t: float
  long_main: bool  # NORMAL_CRUISE_MAIN_BTN in the car's CRUISE_BUTTONS
  camera_main: bool  # CS.main_cruise_enabled
  limiter_request: bool
  limiter_on: bool
  button_events: list  # [(type name, pressed)]
  nav: float  # CS_SP.navSpeedLimit, m/s


@dataclass
class ApplyStep:
  """CarController output at one recorded carControl."""
  t: float
  short_main: bool | None  # ADAPTIVE_CRUISE_MAIN_BTN of our 0x1CF on bus 2 (None: none sent this frame)
  popup: tuple | None  # (ALERTS_3, DISTANCE) of our 0x161 (None: none sent)
  camera_alerts_3: int  # the camera's own 0x161 ALERTS_3 this frame
  bars: int  # carControl.hudControl.leadDistanceBars
  show_main: bool


@dataclass
class Trace:
  cp: object = None
  cp_sp: object = None
  can: list[CanStep] = field(default_factory=list)
  apply: list[ApplyStep] = field(default_factory=list)
  logged_buttons: list = field(default_factory=list)  # [(t, type name, pressed)] from carState.buttonEvents
  logged_long_main: list = field(default_factory=list)  # [(t, mainCruiseLong)] from carStateSP
  nav_pairs: list = field(default_factory=list)  # [(t, parsed, logged)] at every logged carStateSP


def make_interface(name):
  """(CP, CP_SP, CarInterface) of the current code for the fixture's recorded fingerprint and params."""
  msgs = messages(name)
  params = {}
  rec_long = True
  for m in msgs:
    w = m.which()
    if w == "initData":
      params = {e.key: bytes(e.value).decode(errors="replace") for e in m.initData.params.entries}
    elif w == "carParams":
      rec_long = bool(m.carParams.openpilotLongitudinalControl)
      break
  can_events = ((m.logMonoTime, [(f.address, f.src, f.dat) for f in m.can]) for m in msgs if m.which() == "can")
  return gv70.make_interface(params, gv70.fingerprint(can_events), rec_long)


def _camera_main_on(frame):
  """The camera's SCC_CONTROL frame with MainMode_ACC set (checksum recomputed)."""
  from opendbc.can.dbc import DBC
  from opendbc.can.packer import set_value
  from opendbc.car import CanData
  sigs = DBC(DBC_NAME).addr_to_msg[SCC_CONTROL].sigs
  dat = bytearray(frame.dat)
  set_value(dat, sigs["MainMode_ACC"], 1)
  ck = sigs["CHECKSUM"]
  set_value(dat, ck, ck.calc_checksum(SCC_CONTROL, ck, dat))
  return CanData(frame.address, bytes(dat), frame.src)


def trace(name, camera_main_from: float | None = None) -> Trace:
  """The fixture replayed once through the current code (cached per process). camera_main_from: from this time on the camera's main
  (SCC_CONTROL MainMode_ACC on bus 2) is forced on, an answer the recorded camera did not give (late-answer case)."""
  key = (name, camera_main_from)
  if key in _TRACES:
    return _TRACES[key]
  from opendbc.car import CanData
  msgs = messages(name)
  base = t0(name)
  cp, cp_sp, CI = make_interface(name)
  CS, CC = CI.CS, CI.CC
  tr = Trace(cp, cp_sp)
  cc_sp, nav = None, 0.0
  for m in msgs:
    w = m.which()
    t = (m.logMonoTime - base) / 1e9
    if w == "can":
      frames = [CanData(f.address, bytes(f.dat), f.src) for f in m.can if f.src <= 2]
      if camera_main_from is not None and t >= camera_main_from:
        frames = [_camera_main_on(f) if f.address == SCC_CONTROL and f.src == 2 else f for f in frames]
      out, out_sp = CI.update([(m.logMonoTime, frames)])
      nav = out_sp.navSpeedLimit
      tr.can.append(CanStep(t, bool(CS.cruise_buttons_msg.get("NORMAL_CRUISE_MAIN_BTN", 0)), bool(CS.main_cruise_enabled),
                            bool(CS.speed_limiter_request), bool(CS.speed_limiter_on),
                            [(str(be.type), bool(be.pressed)) for be in out.buttonEvents], nav))
    elif w == "carControlSP":
      cc_sp = m.carControlSP
    elif w == "carControl" and tr.can:
      cc = gv70.fill_carcontrol(m.carControl)
      _, sends = CI.apply(cc.as_reader(), gv70.fill_carcontrol_sp(cc_sp), m.logMonoTime)
      short_main = popup = None
      for addr, dat, bus in sends:
        if addr == 0x1CF and bus == CC.CAN.CAM:
          short_main = bool(decode(addr, dat, ["ADAPTIVE_CRUISE_MAIN_BTN"])["ADAPTIVE_CRUISE_MAIN_BTN"])
        elif addr == 0x161:
          v = decode(addr, dat, ["ALERTS_3", "DISTANCE"])
          popup = (v["ALERTS_3"], v["DISTANCE"])
      tr.apply.append(ApplyStep(t, short_main, popup, int(CS.msg_161.get("ALERTS_3", 0)), int(cc.hudControl.leadDistanceBars),
                                bool(CC.long_main.show_main)))
    elif w == "carState":
      for be in m.carState.buttonEvents:
        tr.logged_buttons.append((t, str(be.type), bool(be.pressed)))
    elif w == "carStateSP":
      tr.logged_long_main.append((t, bool(m.carStateSP.mainCruiseLong)))
      if tr.can:
        tr.nav_pairs.append((t, nav, float(m.carStateSP.navSpeedLimit)))
  _TRACES[key] = tr
  return tr


# --- structured results (used by the lines and by the named tests) -----------------------------------------------------------------------

def edges(steps, key):
  """[(t, value)] at every change of key(step), first step included (its value is the state at the window start)."""
  out, prev = [], object()
  for s in steps:
    v = key(s)
    if v != prev:
      out.append((s.t, v))
      prev = v
  return out


def presses(events):
  """[(type, t_down, t_up or None)] from [(t, type, pressed)]."""
  out, down = [], {}
  for t, typ, pressed in events:
    if pressed:
      down[typ] = t
    elif typ in down:
      out.append((typ, down.pop(typ), t))
  out.extend((typ, t, None) for typ, t in down.items())
  return sorted(out, key=lambda p: p[1])


def long_main_presses(tr):
  """[(t_down, t_up)] of the car's long MAIN (NORMAL_CRUISE_MAIN_BTN) as the current CarState decodes it."""
  ev = [(t, "mainLong", v) for t, v in edges(tr.can, lambda s: s.long_main)[1:]]
  return [(a, b) for _, a, b in presses(ev)]


def short_main_runs(tr):
  """[(t_start, t_end, frames)] of our sent short MAIN (0x1CF bus 2, ADAPTIVE_CRUISE_MAIN_BTN=1)."""
  runs = []
  for s in tr.apply:
    if s.short_main:
      if runs and s.t - runs[-1][1] <= RUN_GAP:
        runs[-1][1], runs[-1][2] = s.t, runs[-1][2] + 1
      else:
        runs.append([s.t, s.t, 1])
  return [tuple(r) for r in runs]


def limiter_first_off(tr, t_from, t_to):
  """Time of the limiter's first off frame (request and on both off) after it was seen in [t_from, t_to), None if never seen."""
  seen = False
  for s in tr.can:
    if s.t < t_from:
      continue
    if s.t >= t_to:
      break
    lim = s.limiter_request or s.limiter_on
    if lim:
      seen = True
    elif seen:
      return s.t
  return None


def camera_main_rise(tr, t_from, t_to):
  prev = None
  for s in tr.can:
    if s.t >= t_to:
      break
    if s.t >= t_from and prev is False and s.camera_main:
      return s.t
    prev = s.camera_main
  return None


# --- replays -----------------------------------------------------------------------------------------------------------------------------

def _bool_edges(steps, key):
  """Changes of a flag; the window start only when the flag is already set there."""
  e = edges(steps, key)
  return e[1:] if e and not e[0][1] else e


def long_main(name) -> list[str]:
  tr = trace(name)
  lines = []
  for order, (steps, key, label, on, off) in enumerate([
    (tr.can, lambda s: s.long_main, "long_main", "down", "up"),
    (tr.can, lambda s: s.limiter_request, "limiter_request", "on", "off"),
    (tr.can, lambda s: s.limiter_on, "limiter_on", "on", "off"),
    (tr.can, lambda s: s.camera_main, "camera_main", "on", "off"),
    (tr.apply, lambda s: s.show_main, "show_main", "on", "off"),
  ]):
    lines.extend((t, order, f"{label} {on if v else off}") for t, v in _bool_edges(steps, key))
  for press, runs in press_runs(tr):
    for k, (a, b, n) in enumerate(runs):
      kind = "copy" if press is None else "first" if k == 0 else "retry" if k == 1 else f"extra{k}"
      lines.append((a, 5, f"short_main {kind} {fmt(a)}-{fmt(b)} ({n} frames)"))
  return [f"{fmt(t)} {s}" for t, _, s in sorted(lines, key=lambda x: (x[0], x[1]))]


def press_runs(tr):
  """[(long MAIN (t_down, t_up) or None, [short MAIN runs])]: our sent short MAIN runs grouped by the long MAIN press they belong to. None
  groups the runs outside any press (the controller copying the driver's own short MAIN)."""
  groups = [((a, b), []) for a, b in long_main_presses(tr)]
  loose = []
  for run in short_main_runs(tr):
    owner = next((g for (a, b), g in reversed(groups) if a <= run[0] and (b is None or run[0] <= b + PRESS_RUN_WINDOW)), None)
    (owner if owner is not None else loose).append(run)
  return groups + ([(None, loose)] if loose else [])


def distance_popup(name) -> list[str]:
  tr = trace(name)
  lines, prev = [], None
  for s in tr.apply:
    if s.popup is None or s.popup == prev:
      continue
    prev = s.popup
    lines.append(f"{fmt(s.t)} popup ALERTS_3={s.popup[0]} DISTANCE={s.popup[1]} bars={s.bars} camera_ALERTS_3={s.camera_alerts_3}")
  return lines


def _hold(a, b):
  return "held" if b is None else f"{b - a:.2f} s"


def button_pairs(tr):
  """[(type, (t_down, t_up) decoded now, (type, t_down, t_up) logged or None)]: each press decoded by the current CarState from the recorded
  CAN, with the logged press that overlaps it (same type preferred: openpilot remaps some, e.g. the pause key's cancel to resumeCruise).
  Long MAIN (NORMAL_CRUISE_MAIN_BTN, carStateSP.mainCruiseLong) as type mainLong."""
  now = presses([(s.t, typ, p) for s in tr.can for typ, p in s.button_events])
  now += [("mainLong", a, b) for a, b in long_main_presses(tr)]
  logged = presses(tr.logged_buttons)
  logged += [("mainLong", a, b) for _, a, b in presses([(t, "mainLong", v) for t, v in edges_list(tr.logged_long_main)[1:]])]
  out = []
  for typ, a, b in sorted(now, key=lambda p: p[1]):
    overlapping = [p for p in logged if p[1] <= (b if b is not None else a) + 0.05 and (p[2] is None or p[2] >= a - 0.05)
                   and (p[0] == "mainLong") == (typ == "mainLong")]
    match = next((p for p in overlapping if p[0] == typ), overlapping[0] if overlapping else None)
    out.append((typ, (a, b), match))
  return out


def edges_list(pairs):
  out, prev = [], object()
  for t, v in pairs:
    if v != prev:
      out.append((t, v))
      prev = v
  return out


def buttons(name) -> list[str]:
  lines = []
  for typ, (a, b), match in button_pairs(trace(name)):
    if match is None:
      logged = "none"
    else:
      logged = (f"{match[0]} " if match[0] != typ else "") + _hold(match[1], match[2])
    lines.append(f"{fmt(a)} {typ} {_hold(a, b)} logged {logged}")
  return lines


def nav_limit(name) -> list[str]:
  from opendbc.car.common.conversions import Conversions as CV
  tr = trace(name)
  lines, prev = [], None
  for s in tr.can:
    mph = round(s.nav * CV.MS_TO_MPH)
    if mph != prev and (prev is not None or mph):
      lines.append(f"{fmt(s.t)} nav {mph} mph")
    prev = mph
  pairs = nav_compared(tr)
  bad = sum(abs(p - lg) > NAV_MATCH for _, p, lg in pairs)
  lines.append(f"{fmt(pairs[-1][0]) if pairs else '0:00.00'} nav vs logged: {bad} of {len(pairs)} frames differ (after {NAV_WARMUP:.0f} s warm-up)")
  return lines


def nav_compared(tr):
  """The (t, parsed, logged) navSpeedLimit pairs after the warm-up."""
  return [p for p in tr.nav_pairs if tr.can and p[0] >= tr.can[0].t + NAV_WARMUP]


REPLAYS = {"long_main": long_main, "distance_popup": distance_popup, "buttons": buttons, "nav_limit": nav_limit}


def replay_all(names=None) -> dict:
  names = sorted(index()) if names is None else names
  return {n: {r: REPLAYS[r](n) for r in applicable(n)} for n in names if applicable(n)}


def load_expected() -> dict:
  with open(EXPECTED_PATH) as f:
    return json.load(f)


def write_expected(results) -> None:
  with open(EXPECTED_PATH, "w") as f:
    json.dump(results, f, sort_keys=True, indent=1)
    f.write("\n")
