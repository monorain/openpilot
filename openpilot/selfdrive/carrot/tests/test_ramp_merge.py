import pytest

from openpilot.cereal import log
from openpilot.selfdrive.carrot.ramp_merge import DECIDE_FRAMES, LEAD_FRAMES, RampMerge

S = log.LaneChangeState
OFF, PRE, STARTING, FINISHING = S.off, S.preLaneChange, S.laneChangeStarting, S.laneChangeFinishing


def run(merge, frames, state=OFF, lead=0, limit=30, motorway=80):
  for _ in range(frames):
    result = merge.update(motorway, limit, state, lead)
  return result


def change_lane(merge, lead, **kwargs):
  assert run(merge, 60, STARTING, lead, **kwargs) == 0
  assert run(merge, 30, FINISHING, lead, **kwargs) == 0


@pytest.mark.parametrize("after", [OFF, PRE])  # the blinker may still be on
def test_merge_behind_fast_traffic_uses_the_motorway_limit(after):
  merge = RampMerge()
  change_lane(merge, 59)
  assert run(merge, 1, after, 59) == 80
  assert run(merge, 700) == 80  # kept without a lead, until the navigation switches
  assert run(merge, 1, limit=0) == 80
  assert run(merge, 1, limit=80) == 0
  assert run(merge, 100, lead=70) == 0


@pytest.mark.parametrize("lead", [0, 15, 49])
def test_slow_or_no_traffic_is_not_a_merge(lead):
  merge = RampMerge()
  change_lane(merge, lead)
  assert run(merge, 200, lead=lead) == 0


def test_lane_change_must_finish():
  merge = RampMerge()
  run(merge, 60, STARTING, 59)
  assert run(merge, 200, OFF, 59) == 0  # cancelled, as on the recorded exit


def test_fast_traffic_alone_is_not_a_merge():
  assert run(RampMerge(), 400, OFF, 90) == 0


def test_lead_must_be_fast_for_a_second_soon_after_the_lane_change():
  merge = RampMerge()
  change_lane(merge, 0)
  assert run(merge, LEAD_FRAMES - 1, lead=59) == 0
  assert run(merge, 1, lead=40) == 0
  assert run(merge, LEAD_FRAMES, lead=59) == 80
  merge = RampMerge()
  change_lane(merge, 0)
  run(merge, DECIDE_FRAMES)
  assert run(merge, 400, lead=59) == 0


@pytest.mark.parametrize("event", [{"motorway": 0}, {"limit": 40}])
def test_new_route_or_limit_ends_it(event):
  merge = RampMerge()
  change_lane(merge, 59)
  assert run(merge, 1, lead=59) == 80
  assert run(merge, 1, lead=59, **event) == 0
  assert run(merge, 400, lead=90) == 0


@pytest.mark.parametrize("motorway, expected", [(0, 30), (-1, 0)])
def test_without_a_reported_limit_only_leaving_goes_back_to_the_ramp_limit(motorway, expected):
  merge = RampMerge()
  change_lane(merge, 59)
  assert run(merge, 1, lead=59) == 80
  assert run(merge, 1, limit=0, motorway=motorway) == expected
  assert run(merge, 1, limit=0, motorway=motorway) == 0


def test_unknown_ramp_limit_is_not_used():
  merge = RampMerge()
  change_lane(merge, 90, limit=0)
  assert run(merge, 200, lead=90, limit=0) == 0


@pytest.mark.parametrize("v_ego, percent, expected", [
  (50, 100, 80), (50, 50, 65), (50, 10, 53), (49.7, 50, 65), (90, 50, 80), (80, 50, 80),
  (20, 50, 50), (20, 10, 0),  # 26 is below the ramp's 30: nothing to gain
])
def test_percent_of_the_way_to_the_motorway_limit(v_ego, percent, expected):
  merge = RampMerge()
  change_lane(merge, 59)
  assert merge.update(80, 30, OFF, 59, v_ego, percent) == expected
  for speed in (60, 70, 85, 30):  # it does not creep up or down with the car
    assert merge.update(80, 30, OFF, 0, speed, percent) == expected
  assert merge.update(80, 80, OFF, 0, 60, percent) == 0


def approach(merge, distance, v_ego=59, start=250, limit=40, motorway=80, percent=50):
  return merge.update(motorway, limit, OFF, 0, v_ego, percent, distance, start)


def test_speeds_up_within_the_start_distance():
  merge = RampMerge()
  assert [approach(merge, d) for d in (470, 251)] == [0, 0]
  assert approach(merge, 250) == 70  # halfway between 59 and 80
  assert [approach(merge, d, v) for d, v in ((200, 64), (1, 76), (0, 77))] == [70, 70, 70]  # kept, also if a curve appears
  assert approach(merge, 0, limit=80) == 0


@pytest.mark.parametrize("distance, start", [(0, 250), (0, 0), (1, 0), (100, 0)])  # unknown, or switched off
def test_no_early_speed_up(distance, start):
  assert approach(RampMerge(), distance, start=start) == 0


def test_leaving_for_another_road_ends_the_early_speed_up():
  merge = RampMerge()
  assert approach(merge, 200) == 70
  assert approach(merge, 0, motorway=0) == 0
  assert approach(merge, 200) == 70
  assert approach(merge, 0, motorway=0, limit=0) == 40
  assert approach(merge, 0, motorway=0, limit=0) == 0
