from openpilot.common.test import OpenpilotTestCase
from openpilot.sunnypilot.selfdrive.controls.lib.flashing_red import FlashingRed

READ_S = 0.2  # traffic_lightd's READ_HZ

# 17a 12:59.6-13:01.4 as logged (t s, m to the mapped line, windowRed): a signal in flash mode, picture checked (~0.5 s lit, ~0.6 s dark)
LOGGED_17A = [(779.6, 29.0, 3), (779.8, 27.0, 3), (780.0, 24.0, 1), (780.2, 22.0, 1), (780.4, 19.0, 1), (780.6, 17.0, 4), (780.8, 14.0, 3),
              (781.0, 12.0, 1), (781.2, 9.0, 1), (781.4, 6.0, 1)]


def run(reads, amber=0, green=0):
  """reads: (t, distance, red); returns the times flashing was on."""
  f = FlashingRed()
  return [t for t, d, r in reads if f.update(t, d, r, amber, green)]


def blink(lit=3, dark=1, lit_n=3, dark_n=3, cycles=3, d0=60.0, v=12.0, t0=0.0):
  reads, t = [], t0
  for _ in range(cycles):
    for r in [lit] * lit_n + [dark] * dark_n:
      reads.append((t, d0 - v * (t - t0), r))
      t += READ_S
  return reads


class TestFlashingRed(OpenpilotTestCase):
  def test_the_logged_flash(self):
    on = run(LOGGED_17A)
    assert on and on[0] == 780.6  # lit, dark, lit again: 17 m to the line
    assert on[-1] == 781.4

  def test_a_synthetic_flash_at_1_hz(self):
    on = run(blink())
    assert on and abs(on[0] - 6 * READ_S) < 1e-6  # the second lit phase

  def test_a_steady_red_with_a_head_missed_now_and_then(self):
    reads = [(n * READ_S, 60.0 - n, r) for n, r in enumerate([2, 2, 1, 1, 2, 2, 1, 1, 2, 2, 1, 1] * 2)]
    assert run(reads) == []
    reads = [(n * READ_S, 60.0 - n, r) for n, r in enumerate([4, 4, 3, 2, 3, 4, 3, 3, 4, 2, 3, 4] * 2)]
    assert run(reads) == []

  def test_a_red_that_turns_green(self):
    # lit, dark, then the green comes on beside a red lamp the window still takes: not lit again
    f, on = FlashingRed(), []
    for i, (t, d, r) in enumerate(blink(cycles=2)):
      on.append(f.update(t, d, r, 0, 2 if i >= 6 else 0))
    assert not any(on)

  def test_a_yellow_or_a_green_in_the_window_is_no_flash(self):
    assert run(blink(), amber=3) == []
    assert run(blink(), green=1) == []

  def test_stopped_in_a_queue(self):
    # traffic_lightd reads the stop, not the approach window (approachDistance -1): brake lamps flickering ahead are not a flash
    assert run([(t, -1.0, r) for t, _, r in blink()]) == []

  def test_a_slow_blink_or_a_single_glimpse(self):
    assert run(blink(lit_n=8, dark_n=8)) == []  # 1.6 s phases
    assert run([(n * READ_S, 60.0, r) for n, r in enumerate([0, 3, 3, 0, 0, 0, 0, 0, 0, 0])]) == []

  def test_far_reads_do_not_count(self):
    assert run(blink(d0=180.0, v=0.0)) == []

  def test_it_holds_until_the_flashing_stops(self):
    reads = blink() + [(3.6 + n * READ_S, 20.0, 1) for n in range(12)]
    on = run(reads)
    assert on and on[-1] < 3.6 + 1.6

  def test_a_new_light_starts_over(self):
    f = FlashingRed()
    for t, d, r in blink():
      f.update(t, d, r, 0, 0)
    assert f.flashing
    f.update(4.0, 150.0, 3, 0, 0)
    assert not f.flashing
