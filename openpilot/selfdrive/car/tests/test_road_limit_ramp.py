from types import SimpleNamespace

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


def feed(helper, speed, limit, sign, live=False, frames=3000, stock=True, limit_in_use=None):
  # What update_v_cruise does each cycle: the car's report, the limit carrot_serv passed on, then the set speed.
  CS = SimpleNamespace(speedLimit=limit if stock else 0, speedLimitFromSign=sign and stock)
  helper._road_limit_live = live
  helper.nRoadLimitSpeed = limit if limit_in_use is None else limit_in_use
  for _ in range(frames):
    helper._update_limit_source(CS)
    helper._speed_up_limit = helper._live_road_limit(CS)
    speed = helper._auto_speed_up(speed)
    helper.v_ego_kph_set = min(helper.v_ego_kph_set, speed)
  return speed


def make_sign(set_kph, limit=60, adjust=-.01, offset=15):
  helper = make_casper(limit, True)
  helper.autoRoadSpeedAdjust, helper.autoRoadSpeedLimitOffset, helper.v_ego_kph_set = adjust, offset, set_kph
  return helper


@pytest.mark.parametrize("adjust, lowered", [(-.01, 65), (.5, 62.5), (1., 50)])
def test_sign_lowers_gradually_like_navigation(adjust, lowered):
  helper = make_sign(75, adjust=adjust)
  assert feed(helper, 75, 50, sign=True, frames=1) == 75
  assert feed(helper, 75, 50, sign=True) == pytest.approx(lowered)


@pytest.mark.parametrize("adjust", [-.01, .5, 1.])
@pytest.mark.parametrize("lead", [0, 90])
def test_sign_never_raises_the_drivers_speed(adjust, lead):
  helper = make_sign(55, limit=30, adjust=adjust)
  helper.v_lead_kph, helper.d_rel = lead, 30
  speed = 55
  for sign_kph in (50, 80, 110, 80):
    speed = feed(helper, speed, sign_kph, sign=True, frames=300)
    assert speed == 55
    speed = feed(helper, speed, sign_kph, sign=True, frames=300, stock=False)  # the camera dropped it, the limit is remembered
    assert speed == 55
  assert helper._v_cruise_kph_at_brake <= 55


@pytest.mark.parametrize("adjust", [-.01, .5, 1.])
def test_higher_sign_gives_back_only_what_signs_took(adjust):
  helper = make_sign(75, adjust=adjust)
  speed = feed(helper, 75, 40, sign=True)
  lowered = speed
  assert speed < 75
  assert feed(helper, speed, 50, sign=True) == lowered   # still below the earlier limit
  assert feed(helper, speed, 110, sign=True) == 75


def test_button_after_a_sign_is_final():
  helper = make_sign(75)
  assert feed(helper, 75, 40, sign=True) == 55
  assert feed(helper, 70, 40, sign=True) == 70   # RES up to 70
  assert feed(helper, 70, 80, sign=True) == 70


def test_navigation_after_a_sign_works_as_before():
  helper = make_sign(75)
  speed = feed(helper, 75, 50, sign=True)
  # The car already reports the navigation's 80 while carrot_serv still passes on the sign's 50, then catches up.
  assert feed(helper, speed, 80, sign=False, frames=5, limit_in_use=50) == 65
  assert feed(helper, speed, 80, sign=False) == 95
  # Same delay the other way: the sign is reported first, the limit in use is still the navigation's.
  assert feed(helper, 95, 50, sign=True, frames=5, limit_in_use=80) == 95
  assert feed(helper, 95, 50, sign=True) == 65


@pytest.mark.parametrize("set_kph", [62, 75])  # below limit + offset by the driver's choice, and at it
def test_same_navigation_limit_after_a_sign_changes_nothing(set_kph):
  helper = make_sign(set_kph)
  speed = feed(helper, set_kph, 50, sign=True)
  assert speed == min(set_kph, 65)
  assert feed(helper, speed, 60, sign=False) == set_kph


def test_navigation_confirming_a_higher_sign_raises_as_before():
  helper = make_sign(55, limit=40)
  assert feed(helper, 55, 60, sign=True) == 55
  assert feed(helper, 55, 60, sign=False) == 75


@pytest.mark.parametrize("driver_kph", [50, 90])
def test_navigation_confirming_a_sign_keeps_the_drivers_choice(driver_kph):
  helper = make_sign(75, limit=80)
  assert feed(helper, 75, 60, sign=True) == 75
  assert feed(helper, driver_kph, 60, sign=True) == driver_kph
  assert feed(helper, driver_kph, 60, sign=False) == driver_kph


def test_delay_between_two_signs_raises_nothing():
  helper = make_sign(45, limit=30)
  assert feed(helper, 45, 50, sign=True) == 45
  assert feed(helper, 45, 60, sign=True, frames=5, limit_in_use=50) == 45  # the next sign is reported, not yet passed on
  assert feed(helper, 45, 60, sign=True) == 45
  assert feed(helper, 45, 0, sign=False, limit_in_use=60) == 45
  assert feed(helper, 45, 60, sign=False) == 75


def test_navigation_app_limit_is_not_mistaken_for_a_sign():
  helper = make_sign(75)
  speed = feed(helper, 75, 50, sign=True)
  assert feed(helper, speed, 80, sign=False, stock=False, live=True) == 95


def merge(helper, speed, stock, limit_in_use, frames=300):
  CS = SimpleNamespace(speedLimit=stock, speedLimitFromSign=False, vehicleNaviMergeSpeed=80)
  helper._road_limit_live, helper.nRoadLimitSpeed = False, limit_in_use
  for _ in range(frames):
    helper._update_limit_source(CS)
    helper._speed_up_limit = helper._live_road_limit(CS)
    speed = helper._auto_speed_up(speed)
  return speed


@pytest.mark.parametrize("adjust, before, ramp, after", [(-.01, 95, 45, 95), (.5, 85, 57.5, 85)])
def test_merge_limit_works_like_the_navigation_limit(adjust, before, ramp, after):
  helper = make_sign(before, limit=80, adjust=adjust)
  helper._sign_limit = 80  # an earlier 80 sign must not turn the motorway limit into a sign limit
  assert merge(helper, before, 30, 30, frames=3000) == pytest.approx(ramp)
  assert merge(helper, ramp, 30, 80) == pytest.approx(after)
  assert merge(helper, 70, 30, 80) == 70  # the driver's later choice stays
  assert merge(helper, 70, 80, 80) == 70  # also when the navigation switches


def test_ramp_limit_in_use_is_not_a_merge():
  helper = make_sign(45, limit=30)
  assert merge(helper, 45, 30, 30) == 45
  assert helper._speed_up_limit == 30
  merge(helper, 45, 0, 80, frames=1)  # nothing reported now: an old 80 is not live
  assert helper._speed_up_limit == 0


def test_partial_merge_limit_raises_in_two_steps():
  helper = make_sign(45, limit=30)
  helper._sign_limit = 65  # an earlier sign with the same value must not turn it into a sign limit
  assert merge(helper, 45, 30, 65) == 80  # limit + offset
  assert merge(helper, 80, 80, 80) == 95


def test_partial_merge_limit_does_not_lower_the_drivers_speed():
  helper = make_sign(90, limit=30)
  assert merge(helper, 90, 30, 65, frames=3000) == 90


def test_partial_merge_limit_follows_a_close_lead_up_to_the_limit():
  helper = make_sign(51, limit=30)
  helper.v_lead_kph, helper.d_rel = 90, 20
  assert merge(helper, 51, 30, 65) == 65


@pytest.mark.parametrize("adjust", [-.01, .5, 1.])
def test_kept_sign_raises_neither_the_set_speed_nor_resume(adjust):
  # The stock navigation jumps to 80 and the car keeps reporting the sign's 50, also around a camera warning for 80.
  helper = make_sign(62, limit=60, adjust=adjust, offset=12)
  helper.v_lead_kph, helper.d_rel = 90, 30
  speed = feed(helper, 62, 50, sign=True)
  assert speed <= 62
  assert feed(helper, speed, 80, sign=True, limit_in_use=50) == speed
  assert feed(helper, speed, 50, sign=True) == speed
  assert helper._v_cruise_kph_at_brake <= 62


def test_navigation_raises_once_the_kept_sign_ends():
  helper = make_sign(62, limit=60, offset=12)
  speed = feed(helper, 62, 50, sign=True)
  assert feed(helper, speed, 80, sign=False) == 92


def test_held_section_limit_leaves_the_set_speed_alone():
  # A section enforcement the navigation lost in a tunnel: the car reports its limit as a cap, marked like a sign.
  helper = make_sign(92, limit=80, offset=12)
  assert feed(helper, 92, 80, sign=False) == 92
  assert feed(helper, 92, 80, sign=True) == 92
  assert feed(helper, 85, 80, sign=True) == 85  # set lower by the driver
  assert feed(helper, 85, 80, sign=False, stock=False) == 85
  assert feed(helper, 85, 80, sign=False) == 85  # the navigation is back with the same limit
