import numpy as np

from openpilot.sunnypilot.selfdrive.pedestrian import person_detect as pdet


def raw_with(cell: int, tx: float, ty: float, tw: float, th: float, obj: float, person: float) -> np.ndarray:
  raw = np.zeros((1, len(pdet.grid()[0]), 85), np.float32)
  raw[0, cell, :6] = (tx, ty, tw, th, obj, person)
  return raw


class TestDecode:
  def test_box_in_full_res_px(self):
    # the first stride-8 cell; centre (0.5 + 0) * 8 = 4, size exp(0) * 8 = 8 in the tile
    boxes = pdet.decode(raw_with(0, 0.5, 0.5, 0.0, 0.0, 0.9, 0.9), origin=(100, 50), full_scale=2.0)
    assert len(boxes) == 1
    b = boxes[0]
    assert (b.x0, b.y0, b.x1, b.y1) == ((104 - 4) * 2, (54 - 4) * 2, (104 + 4) * 2, (54 + 4) * 2)
    assert abs(b.score - 0.81) < 1e-6

  def test_other_classes_and_low_scores_dropped(self):
    raw = raw_with(5, 0.5, 0.5, 0.0, 0.0, 0.9, 0.2)
    raw[0, 5, 5 + 2] = 0.99  # a car
    assert pdet.decode(raw, (0, 0)) == []


class TestTiles:
  def test_three_tiles_cover_the_width_at_the_horizon(self):
    origins = pdet.tile_origins(964, 604, 302.0, 3)
    assert origins[0][0] == 0 and origins[-1][0] + pdet.INPUT == 964
    assert all(y == 302 - pdet.INPUT // 2 for _, y in origins)

  def test_tile_past_the_edge_is_pad(self):
    frame = np.zeros((604, 964, 3), np.uint8)
    x = pdet.tile_input(frame, (900, 400))
    assert x.shape == (1, 3, pdet.INPUT, pdet.INPUT)
    assert x[0, 0, 0, 0] == 0.0 and x[0, 0, -1, -1] == pdet.PAD


class TestNms:
  def test_same_person_from_two_tiles_and_upper_body_merge(self):
    full = pdet.Box(100, 100, 160, 300, 0.8)
    twin = pdet.Box(102, 98, 162, 302, 0.6)
    upper = pdet.Box(105, 100, 155, 190, 0.5)
    other = pdet.Box(400, 100, 460, 300, 0.7)
    assert pdet.nms([upper, twin, full, other]) == [full, other]


class TestNight:
  def test_dark_frames_only(self):
    assert pdet.night_lut(np.full((604, 964, 3), 30, np.uint8)) is pdet.NIGHT_LUT
    assert pdet.night_lut(np.full((604, 964, 3), 120, np.uint8)) is None
    assert pdet.NIGHT_LUT[64] > 64
