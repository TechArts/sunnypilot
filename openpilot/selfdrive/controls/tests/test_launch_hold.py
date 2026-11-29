import openpilot.cereal.messaging as messaging
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LAUNCH_CONFIRM_TIME, launch_hold, model_agrees_to_go
from openpilot.selfdrive.controls.tests.test_early_stop import T, _planner, _step, lead

# the model outputs at the two logged launches toward a red (bf 28:41.7 Pop v2, 66 3:36.6 old build) and at a green (bf 27:27.9)
RED_BF = {'gas': 0.16, 'brake': 0.56, 'ahead': 0.6}
RED_66 = {'gas': 0.69, 'brake': 0.13, 'ahead': 0.2}
GREEN = {'gas': 0.68, 'brake': 0.09, 'ahead': 5.0}


def model(go=True, gas=0.0, brake=0.9, ahead=0.0, predictions=True):
  """modelV2 at a standstill: a plan to pull away (go) or to stay stopped, with the driver prediction and the lead hypothesis's speed."""
  m = messaging.new_message('modelV2').modelV2
  accel = 0.8 if go else 0.0
  m.position.x = [float(p) for p in accel * T ** 2 / 2]
  m.velocity.x = [float(p) for p in accel * T]
  m.acceleration.x = [accel] * len(T)
  m.action.desiredAcceleration = accel
  m.action.shouldStop = not go
  if predictions:
    pred = m.meta.disengagePredictions
    pred.gasPressProbs = [gas] * 6
    pred.brakePressProbs = [brake] * 6
    leads = m.init('leadsV3', 3)
    for ld in leads:
      ld.prob = 0.1
      ld.x = [30.0] * 6
      ld.v = [float(ahead)] * 6
  return m


class TestLaunchHoldRule:
  def test_logged_reds_hold(self):
    assert launch_hold(0.0, model(**RED_BF), lead())
    assert launch_hold(0.0, model(**RED_66), lead())  # the driver prediction agreed here; the traffic ahead did not move

  def test_green_goes(self):
    assert not launch_hold(0.0, model(**GREEN), lead())

  def test_each_signal_alone_is_not_enough(self):
    assert launch_hold(0.0, model(gas=0.68, brake=0.09, ahead=1.9), lead())
    assert launch_hold(0.0, model(gas=0.39, brake=0.09, ahead=5.0), lead())
    assert launch_hold(0.0, model(gas=0.68, brake=0.31, ahead=5.0), lead())

  def test_lead_pulling_away_is_a_go(self):
    assert not launch_hold(0.0, model(**RED_BF), lead(True, 0.5, 6.0))
    assert launch_hold(0.0, model(**RED_BF), lead(True, 0.4, 6.0))    # still creeping
    assert launch_hold(0.0, model(**RED_BF), lead(True, 2.0, 20.0))   # beyond the gate: a car that cleared the intersection

  def test_only_from_a_standstill(self):
    assert launch_hold(0.29, model(**RED_BF), lead())
    assert not launch_hold(0.3, model(**RED_BF), lead())

  def test_model_without_outputs_keeps_the_plan(self):
    assert model_agrees_to_go(model(predictions=False))
    assert not launch_hold(0.0, model(predictions=False), lead())


CONFIRM_FRAMES = round(LAUNCH_CONFIRM_TIME / DT_MDL)


def _held_stop(car='gv70'):
  planner = _planner(car)
  assert _step(planner, 0.0, model(go=False), a_ego=0.0)
  return planner


def _frames_until_go(planner, m, ld=None, limit=40):
  """Model frames of the same scene until the planner lets the car start (None: still held after limit)."""
  for i in range(1, limit + 1):
    if not _step(planner, 0.0, m, ld, a_ego=0.0):
      return i
  return None


class TestLaunchHoldPlanner:
  def test_gv70_holds_a_red_until_the_model_agrees(self):
    planner = _held_stop()
    for _ in range(20):                                     # 1 s of the plan saying go on a red: stays stopped, no accel asked
      assert _step(planner, 0.0, model(**RED_BF), a_ego=0.0)
      assert planner.launch_hold
      assert planner.output_a_target <= 0.0
    assert _frames_until_go(planner, model(**GREEN)) == 1
    assert not planner.launch_hold

  def test_radar_lead_pulling_away_releases_after_confirm(self):
    planner = _held_stop()
    assert _frames_until_go(planner, model(**RED_BF), lead(True, 1.0, 8.0)) == CONFIRM_FRAMES

  def test_one_noisy_radar_frame_does_not_release(self):
    planner = _held_stop()
    assert _step(planner, 0.0, model(**RED_BF), lead(True, 0.0, 15.0), a_ego=0.0)
    assert _step(planner, 0.0, model(**RED_BF), lead(True, 0.6, 14.9), a_ego=0.0)  # one frame of a stationary target "moving"
    assert _frames_until_go(planner, model(**RED_BF), lead(True, 0.0, 15.0)) is None

  def test_released_start_is_not_held_again(self):
    planner = _held_stop()
    assert _frames_until_go(planner, model(**GREEN)) == 1
    assert not _step(planner, 0.2, model(**RED_BF), a_ego=0.5)  # predictions dip as the car pulls away: the hold only extends a stop

  def test_long_control_off_drops_it(self):
    planner = _planner('gv70')
    assert _step(planner, 0.0, model(go=False), a_ego=0.0)
    assert _step(planner, 0.0, model(**RED_BF), a_ego=0.0)
    _step(planner, 0.0, model(**RED_BF), a_ego=0.0, long_control_state=LongCtrlState.off)
    assert not planner.launch_hold

  def test_other_cars_keep_upstream(self):
    planner = _planner('honda')
    assert _step(planner, 0.0, model(go=False), a_ego=0.0)
    assert not _step(planner, 0.0, model(**RED_BF), a_ego=0.0)
    assert not planner.launch_hold

