from types import SimpleNamespace
from unittest.mock import patch

import pytest

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.desire_lib.casper_lever import PUSH_S
from openpilot.selfdrive.controls.lib.desire_lib.constants import TurnDirection

LCS = log.LaneChangeState
TAP, LATCH = 1, 2
PUSH_FRAMES = round(PUSH_S / DT_MDL)


class Drive:
  """A left signal on a road with a free lane on the left: without the feature a lane change starts at once."""

  def __init__(self, limit=60, fingerprint='HYUNDAI_CASPER'):
    with patch('openpilot.selfdrive.controls.lib.desire_helper.Params'), \
         patch('openpilot.selfdrive.controls.lib.desire_helper.CommandReader') as reader, \
         patch('openpilot.selfdrive.controls.lib.desire_helper.read_json', return_value={}):
      reader.return_value.read.return_value = None
      self.helper = h = DesireHelper(fingerprint=fingerprint)
    h.casperLeverTurn = limit * CV.KPH_TO_MS
    h._update_params_periodic = lambda: None
    h._process_sides = lambda car, model, radar: None
    h._check_desire_state = lambda model, car, maneuver: None
    h.laneChangeNeedTorque = h.laneChangeBsd = h.laneLineCheck = 0
    for side in (h.left, h.right):
      side.lane_available = side.lane_change_available_geom = side.lane_change_available = True
      side.edge_available = side.side_object_detected = side.lane_line_info_edge_detect = False
      side.lane_change_available_released = side.lane_available_trigger = side.lane_appeared = False
      side.dist_to_edge_far = 2.0
      side.bsd_hold_counter = side.lane_line_info_mod = 0
      side.lane_exist_count.counter = 10
    self.atc = ""

  def run(self, frames=1, v=50.0, lever=LATCH, lamp=True, torque=0.0, brake=False):
    h = self.helper
    for _ in range(frames):
      car = SimpleNamespace(canValid=True, leftBlinker=lamp, rightBlinker=False, vEgo=v * CV.KPH_TO_MS, aEgo=0.0, trailerConnected=False,
                            steeringTorque=torque, steeringPressed=abs(torque) > 150, blinkerLever=lever, turnSignalDriverValid=False,
                            turnSignalDriverDirection=0, leftBlinkerStalkCount=0, rightBlinkerStalkCount=0, brakePressed=brake)
      man = SimpleNamespace(atcType=self.atc, carrotCmdIndex=0, carrotCmd="", carrotArg="")
      with patch('openpilot.selfdrive.controls.lib.desire_helper.read_json', return_value={}):
        h.update(car, SimpleNamespace(), True, 0.5, man, SimpleNamespace())
    return h

  @property
  def changing(self):
    return self.helper.lane_change_state == LCS.laneChangeStarting

  @property
  def turning(self):
    return self.helper.turn_direction == TurnDirection.turnLeft


def straight(limit=60, **kw):
  d = Drive(limit, **kw)
  d.run(20, lever=0, lamp=False)
  return d


@pytest.mark.parametrize("limit,fingerprint,v", [(0, 'HYUNDAI_CASPER', 50), (60, 'HYUNDAI_TUCSON_4TH_GEN', 50), (60, 'HYUNDAI_CASPER', 70)])
def test_off_other_cars_and_signals_above_the_limit_keep_the_lane_change(limit, fingerprint, v):
  d = straight(limit, fingerprint=fingerprint)
  d.run(3, v=v, lever=LATCH)
  assert d.changing


def test_short_press_changes_lane_once_the_lever_is_released():
  d = straight()
  d.run(6, lever=TAP)
  assert d.helper.lane_change_state == LCS.preLaneChange
  d.run(1, lever=0)
  assert d.changing


def test_latch_below_40_is_a_turn_and_a_push_does_not_change_that():
  d = straight()
  d.run(10, v=35, lever=TAP)
  d.run(20, v=35, torque=200)
  assert d.turning and not d.changing


def test_turn_request_is_repeated_once_when_the_road_shows_the_turn():
  d = straight()
  d.run(20, v=35)
  assert d.helper.desire == log.Desire.turnLeft
  d.helper.left.dist_to_edge_far, d.helper.left.lane_available = 6.0, False
  seen = [d.run(1, v=25).desire for _ in range(40)]
  assert seen.count(log.Desire.none) == 1 and seen[-1] == log.Desire.turnLeft and d.turning


def test_latch_from_40_waits_and_becomes_a_turn_while_slowing():
  d = straight()
  d.run(10, lever=TAP)
  d.run(200, v=45)
  assert d.helper.lane_change_state == LCS.preLaneChange
  d.run(2, v=39)
  assert d.turning


def test_push_toward_the_signal_starts_the_waiting_lane_change():
  d = straight()
  d.run(20)
  d.run(PUSH_FRAMES - 1, torque=200)
  assert not d.changing
  d.run(1, torque=200)
  assert d.changing


@pytest.mark.parametrize("push", [{"torque": 200, "brake": True}, {"torque": 120}, {"torque": -200}])
def test_braking_light_or_opposite_push_does_not(push):
  d = straight()
  d.run(20)
  d.run(40, **push)
  assert not d.changing


@pytest.mark.parametrize("block", ["lane_change_available", "bsd"])
def test_push_never_overrules_a_blocked_side(block):
  d = straight()
  d.helper.left.lane_change_available = False
  if block == "bsd":
    d.helper.left.bsd_hold_counter = 10
  d.run(20)
  d.run(40, torque=200)
  assert not d.changing


def test_speeding_up_past_the_limit_while_waiting_starts_nothing():
  d = straight()
  d.run(20)
  d.run(100, v=75)
  assert not d.changing


def test_released_latch_and_finished_turn_start_no_lane_change():
  waiting = straight()
  waiting.run(20)
  waiting.run(20, lever=0)               # the lamp outlives the lever
  assert not waiting.changing
  waiting.run(3, lever=TAP)              # a new press is a new request
  waiting.run(1, lever=0)
  assert waiting.changing
  turned = straight()
  turned.run(40, v=35)
  turned.run(20, v=50, torque=200)       # out of the turn, hands on the wheel, lever still latched
  turned.run(20, v=50, lever=0, torque=200)
  assert not turned.changing
  turned.run(20, v=50, lever=0, lamp=False)
  turned.run(3, v=50, lever=TAP)
  turned.run(2, v=50, lever=0)
  assert turned.changing


def test_navigation_fork_keeps_its_own_rules():
  d = straight()
  d.atc = "fork left"
  d.run(20, v=50)
  assert d.helper.casper_lever.turn is False and d.changing
