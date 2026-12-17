from types import SimpleNamespace
from unittest import mock

from opendbc.car.hyundai.tests.gv70 import car_params
from openpilot.common.params import Params
from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.car.card_ext import CarExt


def car_control(enabled=False, lat_active=False, mads_active=False):
  return SimpleNamespace(enabled=enabled, latActive=lat_active), SimpleNamespace(mads=SimpleNamespace(active=mads_active))


class TestCarExt(OpenpilotTestCase):
  def setUp(self):
    self.ext = CarExt(*car_params(), Params())
    self.pause = self.ext.pause_resume = mock.Mock()
    self.genesis = self.ext.genesis_mode = mock.Mock(update=mock.Mock(return_value=False))
    self.follow = self.ext.speed_limit_follow = mock.Mock()

  def buttons(self, fault=False, **cc):
    CS, CS_SP = object(), SimpleNamespace(customButton=True)
    cc, cc_sp = car_control(**cc)
    panda = SimpleNamespace(heartbeatLost=fault, safetyRxChecksInvalid=False)
    self.ext.buttons(CS, CS_SP, {'carControl': cc, 'carControlSP': cc_sp, 'pandaStates': [panda]})
    return CS

  def test_the_pause_key_and_the_genesis_button_reach_their_handlers(self):
    CS = self.buttons(enabled=True, fault=True)
    self.pause.update.assert_called_once_with(CS, True, True)
    self.genesis.update.assert_called_once_with(True, CS, True)

  def test_genesis_mode_counts_mads_steering_as_engaged(self):
    for cc, engaged in (({}, False), ({'lat_active': True}, True), ({'mads_active': True}, True)):
      self.genesis.update.reset_mock()
      CS = self.buttons(**cc)
      self.genesis.update.assert_called_once_with(True, CS, engaged)
    self.pause.update.assert_called_with(CS, False, False)

  def test_set_speed_steps_then_publishes(self):
    args = (object(), object(), True, False, object(), 30.0, object(), object(), True)
    self.ext.set_speed(*args)
    assert self.follow.mock_calls == [mock.call.card_step(*args), mock.call.publish(args[1])]
