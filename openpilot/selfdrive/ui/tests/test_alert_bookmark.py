import unittest

from openpilot.selfdrive.ui.sunnypilot.alert_bookmark import publish_alert_bookmark
from openpilot.sunnypilot.selfdrive.controls.lib.tests.test_cluster_alert_request import FakeSM


class FakePM:
  def __init__(self):
    self.sent = []

  def send(self, service, msg):
    self.sent.append(service)


class TestAlertBookmark(unittest.TestCase):
  def test_each_alert_sends_user_bookmark_through_the_given_publisher(self):
    for kw in ({'red': True}, {'green': True}, {'lead_depart': True}):
      pm = FakePM()
      assert publish_alert_bookmark(FakeSM(**kw), pm)
      assert pm.sent == ['userBookmark']

  def test_no_alert_no_bookmark(self):
    pm = FakePM()
    assert not publish_alert_bookmark(FakeSM(), pm)
    assert pm.sent == []

  def test_alert_on_a_stale_message_is_not_bookmarked_twice(self):
    pm = FakePM()
    assert not publish_alert_bookmark(FakeSM(updated=False, red=True), pm)
    assert pm.sent == []
