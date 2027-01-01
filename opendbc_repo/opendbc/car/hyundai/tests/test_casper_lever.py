from types import SimpleNamespace

import pytest

from opendbc.car import structs
from opendbc.car.hyundai.carstate import CASPER_LATCH_FRAMES, CarState


def _state(limit=60):
  cs = CarState.__new__(CarState)
  cs.op_params = SimpleNamespace(get_int=lambda name: {"CasperLeverTurn": limit}[name])
  cs.casper_lever_enabled = False
  cs.casper_lever_frame = cs.casper_lever_held = cs.casper_lever_side = 0
  return cs


def _run(cs, frames, left=False, right=False):
  for _ in range(frames):
    ret = structs.CarState()
    cs._update_casper_lever(ret, left, right)
  return ret.blinkerLever


@pytest.mark.parametrize("side", [{"left": True}, {"right": True}])
def test_short_press_and_latch(side):
  cs = _state()
  assert _run(cs, 50) == 0
  assert _run(cs, 45, **side) == 1                     # the longest recorded short press
  assert _run(cs, 1) == 0
  assert _run(cs, CASPER_LATCH_FRAMES, **side) == 1
  assert _run(cs, 1, **side) == 2
  assert _run(cs, 1) == 0


def test_other_side_starts_over_and_both_sides_are_ignored():
  cs = _state()
  assert _run(cs, 100, left=True) == 2
  assert _run(cs, 1, right=True) == 1
  assert _run(cs, 100, left=True, right=True) == 0


def test_off_reports_no_lever():
  assert _run(_state(0), 200, left=True) == 0
