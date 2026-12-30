import unittest

from openpilot.selfdrive.ui.sunnypilot.alert_bookmark import publish_alert_bookmark
from openpilot.sunnypilot.selfdrive.controls.lib.tests.test_cluster_alert_request import FakeSM


class FakePM:
  def __init__(self):
    self.sent = []

  def send(self, service, msg):
    self.sent.append(service)


class TestAlertBookmark(unittest.TestCase):
  def test_an_alert_sends_one_user_bookmark_and_no_alert_sends_none(self):
    for sm, sent in ((FakeSM(red=True), ['userBookmark']), (FakeSM(), [])):
      pm = FakePM()
      publish_alert_bookmark(sm, pm)
      assert pm.sent == sent
