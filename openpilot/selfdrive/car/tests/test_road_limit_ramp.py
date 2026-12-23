import pytest

from openpilot.common.constants import CV
from openpilot.selfdrive.car.cruise import ROAD_LIMIT_RAMP_DECEL, VCruiseCarrot

STEP_FRAMES = 1 / (ROAD_LIMIT_RAMP_DECEL * CV.MS_TO_KPH * 0.01)


def make_helper(limit=60, v_ego=70, adjust=.5, offset=12, enabled=True):
  helper = VCruiseCarrot.__new__(VCruiseCarrot)
  helper._add_log = lambda log: None
  helper._pause_auto_speed_up = False
  helper.applyModelSpeed = 0.
  helper.autoSpeedUptoRoadSpeedLimit, helper.autoRoadSpeedAdjust = 1., adjust
  helper.autoRoadSpeedLimitOffset, helper.autoNaviSpeedSafetyFactor = offset, 1.08
  helper.v_lead_kph, helper.d_rel = 0, 0
  helper.v_ego_kph_set, helper.enabled_last = v_ego, enabled
  helper.nRoadLimitSpeed_last = helper.nRoadLimitSpeed = limit
  return helper


def run(helper, speed, frames):
  speeds = []
  for _ in range(frames):
    speed = helper._auto_speed_up(speed)
    speeds.append(speed)
  return speeds


@pytest.mark.parametrize("start, limit, v_ego, adjust, offset, final", [
  (72, 50, 72, .5, 12, 61),     # owner's settings: halfway to the new limit
  (100, 60, 100, .5, 12, 80),   # example in the docs
  (100, 60, 100, 1., 12, 60),
  (100, 50, 100, -.01, 12, 62), # -1: limit + offset
  (100, 50, 100, -.01, -1, 54), # -1 with a negative offset: limit * camera factor
  (85, 40, 85, .5, 12, 62.5),
])
def test_lower_limit_walks_down_one_kph_at_a_time_to_the_old_target(start, limit, v_ego, adjust, offset, final):
  helper = make_helper(limit=80, v_ego=v_ego, adjust=adjust, offset=offset)
  assert run(helper, start, 5) == [start] * 5
  helper.nRoadLimitSpeed = limit
  speeds = run(helper, start, 3000)
  drops = [a - b for a, b in zip([start] + speeds, speeds)]
  assert min(drops) >= 0 and max(drops) <= 1 + 1e-6
  assert speeds[-1] == pytest.approx(final)
  frames = next(i for i, v in enumerate(speeds) if v == pytest.approx(final))
  assert frames == pytest.approx((start - final) * STEP_FRAMES, abs=STEP_FRAMES + 2)


def test_ramp_starts_at_the_current_speed():
  helper = make_helper(v_ego=67)
  helper.nRoadLimitSpeed = 50
  assert run(helper, 72, 1) == [67]


def test_already_slower_than_the_target_changes_at_once():
  helper = make_helper(v_ego=55)
  helper.nRoadLimitSpeed = 50
  assert run(helper, 72, 3) == [61] * 3


def test_no_ramp_without_cruise_and_disengaging_finishes_it():
  helper = make_helper(v_ego=72, enabled=False)
  helper.nRoadLimitSpeed = 50
  assert run(helper, 72, 2) == [61] * 2
  helper = make_helper(v_ego=72)
  helper.nRoadLimitSpeed = 50
  speed = run(helper, 72, 100)[-1]
  assert 61 < speed < 72
  helper.enabled_last = False
  assert run(helper, speed, 2) == [61] * 2


@pytest.mark.parametrize("driver_kph", [80, 65, 40])
def test_driver_speed_wins_during_the_ramp(driver_kph):
  helper = make_helper(v_ego=72)
  helper.nRoadLimitSpeed = 50
  run(helper, 72, 100)
  assert run(helper, driver_kph, 500) == [driver_kph] * 500


def test_limit_rising_again_stops_the_ramp():
  helper = make_helper(v_ego=72)
  helper.nRoadLimitSpeed = 50
  speed = run(helper, 72, 100)[-1]
  helper.nRoadLimitSpeed = 60
  assert run(helper, speed, 500) == [speed] * 500


def test_second_drop_ends_where_two_jumps_would_have():
  helper = make_helper(v_ego=72)
  helper.nRoadLimitSpeed = 50
  speed = run(helper, 72, 100)[-1]
  helper.nRoadLimitSpeed = 40
  speeds = run(helper, speed, 3000)
  assert speeds[-1] == pytest.approx(50.5)  # 72 -> 61 -> 50.5
  assert max(a - b for a, b in zip([speed] + speeds, speeds)) <= 1 + 1e-6


def test_lost_navigation_finishes_the_ramp():
  helper = make_helper(v_ego=72)
  helper.nRoadLimitSpeed = 50
  speed = run(helper, 72, 100)[-1]
  helper.nRoadLimitSpeed = 0
  assert run(helper, speed, 3000)[-1] == pytest.approx(61)


@pytest.mark.parametrize("adjust, limit, expected", [(0., 50, 72), (.5, 80, 72), (-.01, 80, 92)])
def test_other_changes_are_unchanged(adjust, limit, expected):
  helper = make_helper(v_ego=72, adjust=adjust)
  helper.nRoadLimitSpeed = limit
  assert run(helper, 72, 3) == [expected] * 3


def make_casper(limit, live, initialized=True, casper=True):
  helper = make_helper(limit=limit, v_ego=50)
  helper._live_limit_only = casper
  helper._speed_up_limit = limit if live else 0
  helper._cruise_speed_initialized = initialized
  return helper


@pytest.mark.parametrize("live, casper, expected", [
  (True, True, 80), (False, True, 60),   # a remembered 80 does not raise the set speed behind a lead
  (False, False, 80),                    # other cars: unchanged
])
def test_only_a_reported_limit_raises_behind_a_lead(live, casper, expected):
  helper = make_casper(80, live, casper=casper)
  helper.v_lead_kph, helper.d_rel = 90, 30
  assert run(helper, 60, 10)[-1] == expected


@pytest.mark.parametrize("live, casper, initialized, speed, expected", [
  (True, True, True, 60, 92),    # reported 80 + offset 12, as configured
  (False, True, True, 60, 60),   # remembered 80: never above the driver's set speed
  (False, True, True, 110, 92),  # remembered limit still caps, as before
  (False, True, False, 20, 0),   # 0 = resume at the current speed before the first set speed
  (False, False, True, 60, 92),  # other cars: unchanged
])
def test_resume_speed_without_a_reported_limit(live, casper, initialized, speed, expected):
  helper = make_casper(80, live, initialized, casper)
  helper._auto_speed_up(speed)
  assert helper._v_cruise_kph_at_brake == expected


@pytest.mark.parametrize("live", [True, False])
def test_lower_limit_still_ramps_on_casper(live):
  helper = make_casper(80, live)
  helper.v_ego_kph_set = 72
  helper.nRoadLimitSpeed = 50
  assert run(helper, 72, 1) == [72]
  assert run(helper, 72, 1000)[-1] == pytest.approx(61)


def change_limit(helper, limit, reported=True):
  helper.nRoadLimitSpeed = limit
  helper._speed_up_limit = limit if reported else 0


@pytest.mark.parametrize("frames", [100, 3000])  # during the ramp, and after it
@pytest.mark.parametrize("casper, limits, expected", [
  (True, [40, 80], 85),          # motorway entry ramp: back to the driver's own speed
  (True, [40, 60], None),        # exit to a slower road: stays down
  (True, [40, 60, 80], 85),
  (False, [40, 80], None),       # other cars: unchanged
])
def test_limit_back_up_restores_the_drivers_speed(frames, casper, limits, expected):
  helper = make_casper(80, True, casper=casper)
  helper.v_ego_kph_set = 85
  speed = run(helper, 85, 1)[-1]
  for limit in limits:
    lowered = speed
    change_limit(helper, limit)
    speed = run(helper, speed, frames)[-1]
  assert speed == pytest.approx(expected or lowered)


@pytest.mark.parametrize("event", ["button", "cruise off", "limit not reported"])
def test_restore_is_forgotten(event):
  helper = make_casper(80, True)
  helper.v_ego_kph_set = 85
  change_limit(helper, 40)
  speed = run(helper, 85, 3000)[-1]
  if event == "button":
    speed = run(helper, 70, 1)[-1]
  elif event == "cruise off":
    helper.enabled_last = False
    speed = run(helper, speed, 1)[-1]
    helper.enabled_last = True
  change_limit(helper, 80, reported=event != "limit not reported")
  assert run(helper, speed, 100)[-1] == speed
