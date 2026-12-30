"""The radar's object list delays a lane change behind a close or slow car of the next lane (gasoline Casper)."""
import math
import time
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
from openpilot.selfdrive.controls.lib.desire_lib.front_gap import CLEAR_FRAMES, DrivenObjects, FrontGap, blocking_car, listed_objects, too_close

STARTING = log.LaneChangeState.laneChangeStarting
WAITING = log.LaneChangeState.preLaneChange
X = [192.0 * (i / 32) ** 2 for i in range(33)]  # as the model gives them


def model(bend=0.0, prob=0.9):
  """Four 3.4 m lanes' lines, y right-positive, bending to the right by bend * x^2."""
  def line(y):
    return SimpleNamespace(x=X, y=[y + bend * x * x for x in X])
  return SimpleNamespace(laneLines=[line(y) for y in (-5.1, -1.7, 1.7, 5.1)], laneLineProbs=[prob] * 4,
                         roadEdges=[line(-8.5), line(8.5)], position=line(0.0))


def car(d_rel, v_rel, y_rel=3.4, seen=50, track_id=40):
  """In the lane on the left by default (yRel left-positive)."""
  return SimpleNamespace(trackId=track_id, trackState=seen, dRel=d_rel, yRel=y_rel, vRel=v_rel)


@pytest.mark.parametrize("v_ego, distance, v_rel, blocks", [
  (11.4, 29.0, -6.7, True),     # recorded: 41 km/h behind 17 km/h
  (13.9, 3.0, -2.8, True),      # recorded: 50 km/h, 3 m behind 40 km/h
  (8.6, 22.0, -5.8, True),      # recorded: 31 km/h behind 10 km/h
  (20.6, 45.0, -7.8, False),    # recorded: 74 km/h, 45 m behind 46 km/h
  (13.9, 10.0, 0.5, False),
  (13.9, 5.0, 0.0, True),
  (30.0, 8.5, 0.0, True),       # the gap grows with speed
  (10.0, 6.0, 8.0, False),      # pulls away
  (10.0, 2.0, 8.0, True),       # beside us
  (16.7, 60.0, -16.7, True),
], ids=str)
def test_room_behind_the_car(v_ego, distance, v_rel, blocks):
  assert too_close(v_ego, distance, v_rel) is blocks


@pytest.mark.parametrize("bend", (-0.0015, 0.0, 0.0015))
@pytest.mark.parametrize("prob", (0.9, 0.1))
def test_only_the_lane_on_that_side_counts(bend, prob):
  shift = bend * (20.0 + 1.52) ** 2
  for lateral, left, right in ((3.4, True, False), (-3.4, False, True), (0.0, False, False), (1.2, False, False), (6.8, False, False), (-6.8, False, False)):
    cars = [car(20.0, -8.0, lateral - shift)]
    assert (blocking_car(15.0, cars, model(bend, prob), True) is not None) == left
    assert (blocking_car(15.0, cars, model(bend, prob), False) is not None) == right


def test_nearest_of_several_cars_is_reported():
  cars = [car(30.0, -10.0, track_id=1), car(4.0, 0.0, track_id=2), car(60.0, 0.0, track_id=3)]
  assert blocking_car(15.0, cars, model(), True).trackId == 2


def test_only_objects_seen_driving_are_cars():
  objects = DrivenObjects()
  assert not objects.update(15.0, [car(40.0, -15.0)])                       # a post
  assert not objects.update(15.0, [car(5.0, -12.0, track_id=41)])           # a post seen at an angle
  assert not objects.update(15.0, [car(40.0, -5.0, seen=3)])                # too new
  assert not objects.update(15.0, [car(40.0, -25.0)])                       # oncoming
  assert not objects.update(15.0, [car(90.0, -5.0)])
  assert not objects.update(15.0, [car(math.nan, -5.0), car(20.0, math.nan)])
  assert objects.update(15.0, [car(40.0, -12.0)])                           # 11 km/h, far enough to be sure
  assert objects.update(15.0, [car(5.0, -10.0, track_id=42)])


def test_car_that_stops_stays_a_car_until_its_slot_is_reused():
  objects = DrivenObjects()
  assert objects.update(15.0, [car(40.0, -5.0, seen=50)])
  assert objects.update(15.0, [car(35.0, -15.0, seen=51)])
  assert objects.update(15.0, [car(30.0, -15.0, seen=255)]) and objects.update(15.0, [car(29.0, -15.0, seen=255)])
  assert not objects.update(15.0, [car(28.0, -15.0, seen=2)])
  assert not objects.update(15.0, [car(27.0, -15.0, seen=6)])
  assert objects.update(15.0, [car(40.0, -5.0, seen=50)])
  objects.update(15.0, [])
  assert not objects.update(15.0, [car(35.0, -15.0, seen=52)])


@pytest.mark.parametrize("valid, age, used", [(True, 0.05, True), (True, 0.5, False), (False, 0.05, False), (True, 1e9, False)])
def test_only_a_current_list_is_used(valid, age, used):
  class SubMaster(dict):
    def update(self, timeout):
      assert timeout == 0
      self.valid, self.recv_time = {"liveTracks": valid}, {"liveTracks": time.monotonic() - age}

  points = [car(4.0, 0.0)]
  assert listed_objects(SubMaster(liveTracks=SimpleNamespace(displayPoints=points))) == (points if used else ())
  assert listed_objects(None) == ()


def test_single_radar_frames_neither_block_nor_release():
  gap = FrontGap()
  assert not gap.update(True) and not gap.update(False) and not gap.update(True)
  assert gap.update(True)
  assert all(gap.update(False) for _ in range(CLEAR_FRAMES - 1))
  assert not gap.update(False)


class Drive:
  def __init__(self, fingerprint="HYUNDAI_CASPER", bsd=0, need_torque=0):
    self.helper = DesireHelper(fingerprint=fingerprint)
    self.helper._update_params_periodic = lambda: None
    self.helper._check_desire_state = lambda *_args: None
    self.helper.laneChangeNeedTorque, self.helper.laneChangeBsd, self.helper.laneLineCheck = need_torque, bsd, 0
    self.helper.laneChangeDelay = 0.0

  def run(self, frames, points=(), blinker=None, torque=0.0, blindspot=False, atc=""):
    car_state = SimpleNamespace(
      canValid=True, vEgo=13.9, aEgo=0.0, leftBlinker=blinker == "left", rightBlinker=blinker == "right", trailerConnected=False,
      steeringTorque=torque, steeringPressed=torque != 0.0, leftLaneLine=0, rightLaneLine=0,
      leftBlindspot=blindspot, rightBlindspot=blindspot)
    none = SimpleNamespace(status=False)
    radar = SimpleNamespace(leadLeft=none, leadRight=none, leadsLeft=(), leadsRight=())
    carrot = SimpleNamespace(atcType=atc, carrotCmdIndex=0, carrotCmd="", carrotArg="")
    states = []
    for _ in range(frames):
      self.helper.update(car_state, model(), True, 0.1, carrot, radar, object_points=points)
      states.append(self.helper.lane_change_state)
    return states


CLOSE = car(4.0, 0.0)


def test_change_waits_until_the_lane_is_clear():
  drive = Drive()
  drive.run(30, (CLOSE,))
  assert set(drive.run(100, (CLOSE,), "left")) == {WAITING}
  assert not drive.helper.lane_change_available_left and drive.helper.lane_change_available_right
  states = drive.run(CLEAR_FRAMES + 3, (car(15.0, 2.0),), "left")
  assert states[0] == WAITING and states[-1] == STARTING


@pytest.mark.parametrize("points, blinker", [((), "left"), ((car(20.0, 0.0),), "left"), ((CLOSE,), "right"), ((car(4.0, -13.9),), "left")],
                         ids=("empty", "far", "other side", "post"))
def test_clear_lane_starts_as_before(points, blinker):
  drive = Drive()
  drive.run(30, points)
  assert STARTING in drive.run(3, points, blinker)


def test_steering_to_that_side_overrules_the_car_ahead():
  drive = Drive()
  drive.run(30, (CLOSE,))
  assert STARTING not in drive.run(10, (CLOSE,), "left", torque=-100.0)
  drive = Drive()
  drive.run(30, (CLOSE,))
  drive.run(10, (CLOSE,), "left")
  assert STARTING in drive.run(2, (CLOSE,), "left", torque=100.0)


@pytest.mark.parametrize("need_torque", (0, 1))
def test_strict_setting_blocks_steering_too(need_torque):
  drive = Drive(bsd=1, need_torque=need_torque)
  drive.run(30, (CLOSE,))
  assert STARTING not in drive.run(20, (CLOSE,), "left", torque=100.0)


def test_clear_front_does_not_release_the_blind_spot():
  drive = Drive()
  drive.run(30)
  assert STARTING not in drive.run(60, (), "left", blindspot=True)


def test_started_change_is_not_cancelled():
  drive = Drive()
  drive.run(30)
  drive.run(3, (), "left")
  assert set(drive.run(20, (CLOSE,), "left")) == {STARTING}


def test_navigation_change_waits_too_even_when_the_driver_steers():
  drive = Drive()
  drive.run(30, (CLOSE,))
  assert STARTING not in drive.run(60, (CLOSE,), atc="fork left", torque=100.0)


def test_lost_list_releases_the_change():
  drive = Drive()
  drive.run(30, (CLOSE,))
  drive.run(10, (CLOSE,), "left")
  assert STARTING in drive.run(CLEAR_FRAMES + 3, (), "left")


@pytest.mark.parametrize("fingerprint", ("", "HYUNDAI_SONATA", "TOYOTA_RAV4_TSS2"))
def test_other_cars_ignore_the_list(fingerprint):
  drive = Drive(fingerprint)
  assert drive.helper.driven_objects is None
  drive.run(30, (CLOSE,))
  assert STARTING in drive.run(3, (CLOSE,), "left")
