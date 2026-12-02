class FakeParser:
  """Stands in for a CANParser with one message: send(*values) sets its signals (in the order given here) and stamps the first one's receive time,
  one period after the last."""
  def __init__(self, msg, period_ns, **signals):
    self.msg, self.period_ns, self.names = msg, period_ns, list(signals)
    self.vl = {msg: dict(signals)}
    self.ts_nanos = {msg: {self.names[0]: 0}}
    self._t = 0

  def send(self, *values):
    self._t += self.period_ns
    self.vl[self.msg] = dict(zip(self.names, values, strict=True))
    self.ts_nanos[self.msg][self.names[0]] = self._t
