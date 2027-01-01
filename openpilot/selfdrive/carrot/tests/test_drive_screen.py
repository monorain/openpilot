from types import SimpleNamespace as NS

import pytest

from openpilot.selfdrive.carrot import drive_screen as ds
from openpilot.selfdrive.carrot.deceleration_source import DECELERATION_SOURCE_LABELS

MAN = NS(xSpdDist=320, xDistToTurn=150)
CAR = NS(speedLimitDistance=210.0, speedBumpDistance=80.0, tollgateDistance=400.0, vehicleNaviCurveDistance=95.0)


def car(soft=0, brake=False, standstill=True):
  return NS(softHoldActive=soft, brakeHoldActive=brake, standstill=standstill)


def test_every_slowdown_label_has_korean_text():
  missing = set(DECELERATION_SOURCE_LABELS.values()) - ds.REASONS.keys()
  assert not missing
  assert ds.reason_text("apply") == "감속"


@pytest.mark.parametrize("source,expected", (
  ("cam", 320), ("section", 320), ("bump", 320), ("police", 320), ("atc", 150), ("hda", 210), ("hda_bump", 80),
  ("hda_toll", 400), ("hda_curve", 95), ("hda_ramp", 95), ("road", 0), ("vturn", 0), ("atc2", 0), ("", 0), (None, 0),
))
def test_distance_belongs_to_the_winning_source(source, expected):
  assert ds.reason_distance(source, MAN, CAR) == expected


def test_passed_camera_has_no_distance():
  assert ds.reason_distance("cam", NS(xSpdDist=-30, xDistToTurn=0), CAR) == 0


@pytest.mark.parametrize("metres,metric,text", (
  (0, True, "감속 중"), (80, True, "80m"), (999, True, "999m"), (4300, True, "4.3km"), (100, False, "328ft"), (1609.344, False, "1.0mi"),
))
def test_distance_text(metres, metric, text):
  assert ds.distance_text(metres, metric) == text


def test_hold_status():
  assert ds.hold_status(car(), True) == ("정차 유지", False)
  assert ds.hold_status(car(), False) is None
  assert ds.hold_status(car(standstill=False), True) is None
  assert ds.hold_status(car(soft=2), True) == ("소프트홀드", True)
  # not holding yet
  assert ds.hold_status(car(soft=1), False) == ("소프트홀드 준비", False)
  assert ds.hold_status(car(soft=2), False) == ("소프트홀드 준비", False)
  assert ds.hold_status(car(soft=2, brake=True), True) == ("오토홀드", True)


def test_path_colour_does_not_flicker_and_ignores_the_stop_hold():
  assert not ds.is_slowing(False, -0.4, 20)
  assert ds.is_slowing(False, -0.6, 20)
  assert ds.is_slowing(True, -0.3, 20)
  assert not ds.is_slowing(True, -0.1, 20)
  assert not ds.is_slowing(True, -2.0, 0.0)


def test_blindspot_band_keeps_its_line_through_a_weak_moment():
  assert not ds.follow_lane_line(False, 0.4)
  assert ds.follow_lane_line(False, 0.6)
  assert ds.follow_lane_line(True, 0.4)
  assert not ds.follow_lane_line(True, 0.2)
