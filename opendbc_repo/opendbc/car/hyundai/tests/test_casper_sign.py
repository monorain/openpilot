import math
from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.hyundai import carstate, hyundaicanfd, interface
from opendbc.car.hyundai.casper_sign import NaviRaiseCheck
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR

NAVI_HU, LKAS12, SEGMENT = 0x544, 0x53E, 0x40A
# Recorded navigation road entries: the next road 1998 m ahead, a turn into another road, a motorway ramp.
SAME_ROAD = "ce07000531000000"
TURNED_OFF = "0000000521600000"
RAMP = "0000003a15200000"


def navi_hu(speed=0, camera=False):
  return bytes([speed, 0x50, 0xD0, 0x4C if camera else 0x2C, 0, 0, 0, 0])


def lkas12(speed, addinfo=0):
  return bytes([0, 0, speed, speed, 0x84 | addinfo, 0, 0, 0])


class Car:
  def __init__(self, monkeypatch, car=CAR.HYUNDAI_CASPER, enabled=True):
    self.values = {"HyundaiCameraSCC": 1, "VehicleSpeedCameraDistanceTime": 70, "RoadSignSpeedLimit": enabled, "ControlsReady": True}
    fingerprint = {bus: {} for bus in range(8)}
    fingerprint[0][NAVI_HU] = 8
    params = SimpleNamespace(get_int=lambda key: int(self.values.get(key, 0)), get_bool=lambda key: bool(self.values.get(key, False)),
                             get=lambda key: repr(fingerprint), put_bool=self.values.__setitem__)
    for module in (interface, carstate, hyundaicanfd):
      monkeypatch.setattr(module, "Params", lambda: params)
    cp = CarInterface.get_params(car, fingerprint, [], False, False, False)
    self.cs = carstate.CarState(cp)
    self.parsers = self.cs.get_can_parsers(cp)
    self.packer = CANPacker("hyundai_kia_generic")
    self.frame = 0
    self.drive(1)  # messages are registered on first use

  def drive(self, meters, sign=None, navi=0, camera=False, addinfo=0, road=None, yaw=0.0, blinker=False):
    for _ in range(round(meters * 2)):  # 0.5 m per 10 ms frame; the sign message comes at 10 Hz
      self.frame += 1
      self.cs.totalDistance += 0.5
      now = self.frame * 10_000_000
      car = [(NAVI_HU, navi_hu(navi, camera), 0), self.packer.make_can_msg("ESP12", 0, {"YAW_RATE": yaw}),
             self.packer.make_can_msg("CGW1", 0, {"CF_Gway_TurnSigRh": blinker})]
      if road:
        car.append((SEGMENT, bytes.fromhex(road), 0))
        road = None
      self.parsers[Bus.pt].update([(now, car)])
      messages = [(LKAS12, lkas12(sign, addinfo), 2)] if sign is not None and self.frame % 10 == 0 else []
      self.parsers[Bus.cam].update([(now, messages)])
      ret = self.cs.update(self.parsers)
    return ret.speedLimit, ret.speedLimitFromSign, ret.speedLimitDistance > 0

  def lead(self, kph):  # the test car stands still, so the relative speed is the lead's speed
    self.cs.scc11 = {"ACC_ObjStatus": kph is not None, "ACC_ObjRelSpd": (kph or 0) / 3.6}


NONE = (0, False, False)


def test_sign_counts_after_100_m_and_ends_when_the_camera_drops_it(monkeypatch):
  car = Car(monkeypatch)
  assert car.drive(95, sign=50) == NONE
  assert car.drive(15, sign=50) == (50, True, False)  # never a camera distance: no camera braking
  assert car.drive(300, sign=50) == (50, True, False)
  assert car.drive(10, sign=0) == NONE


def test_short_misread_is_never_used(monkeypatch):
  # Recorded: 50 for 80 m, then 60 (navigation confirmed 60 later).
  car = Car(monkeypatch)
  assert car.drive(80, sign=50) == NONE
  assert car.drive(90, sign=60) == NONE
  assert car.drive(20, sign=60) == (60, True, False)


def test_navigation_wins(monkeypatch):
  car = Car(monkeypatch)
  assert car.drive(120, sign=50) == (50, True, False)
  assert car.drive(10, sign=50, navi=60) == (60, False, False)
  assert car.drive(10, sign=50, navi=40) == (40, False, False)
  assert car.drive(10, sign=50, navi=60, camera=True) == (60, False, True)
  assert car.drive(10, sign=50) == (50, True, False)


@pytest.mark.parametrize("speed, addinfo", [(5, 0), (20, 0), (55, 0), (130, 0), (254, 0), (255, 0), (50, 1), (50, 3)])
def test_unusable_values_are_ignored(monkeypatch, speed, addinfo):
  assert Car(monkeypatch).drive(200, sign=speed, addinfo=addinfo) == NONE


def test_silent_camera_ends_the_sign_and_does_not_break_can(monkeypatch):
  car = Car(monkeypatch)
  assert car.drive(120, sign=50) == (50, True, False)
  assert car.drive(45) == (50, True, False)   # 0.9 s without the message
  assert car.drive(15) == NONE
  assert car.parsers[Bus.cam].can_valid
  assert car.drive(50, sign=50) == NONE       # confirmed from the start again
  assert car.drive(60, sign=50) == (50, True, False)


def test_setting_turns_it_off_while_driving(monkeypatch):
  car = Car(monkeypatch, enabled=False)
  assert car.drive(200, sign=50) == NONE
  car.values["RoadSignSpeedLimit"] = True
  assert car.drive(200, sign=50) == (50, True, False)
  car.values["RoadSignSpeedLimit"] = False
  assert car.drive(200, sign=50) == NONE


def test_other_cars_are_unchanged(monkeypatch):
  car = Car(monkeypatch, car=CAR.HYUNDAI_SONATA)
  assert car.cs.casper_sign is None
  assert car.drive(200, sign=50) == NONE


SIGN_40 = (40, True, False)
SIGN_60 = (60, True, False)


def test_sign_of_the_road_below_is_ignored(monkeypatch):
  # Recorded: 60, then 40 only 73 m later while driving straight on past an exit, no blinker.
  car = Car(monkeypatch)
  assert car.drive(300, sign=60, road=SAME_ROAD) == SIGN_60
  assert car.drive(120, sign=0) == NONE
  assert car.drive(73, sign=60) == NONE
  assert car.drive(300, sign=40) == NONE
  assert car.drive(50, sign=0) == NONE
  assert car.drive(110, sign=40) == SIGN_40  # a second sign on this road counts


@pytest.mark.parametrize("road", [TURNED_OFF, RAMP])
def test_same_signs_count_after_leaving_the_road(monkeypatch, road):
  car = Car(monkeypatch)
  car.drive(300, sign=60, road=SAME_ROAD)
  car.drive(73, sign=0)
  car.drive(73, sign=60)
  assert car.drive(110, sign=40, road=road) == SIGN_40
  assert car.drive(400, sign=40) == SIGN_40  # not withdrawn later


def test_navigation_may_notice_the_exit_late(monkeypatch):
  car = Car(monkeypatch)
  car.drive(73, sign=60, road=SAME_ROAD)
  assert car.drive(120, sign=40) == NONE
  assert car.drive(5, sign=40, road=TURNED_OFF) == SIGN_40


def test_turn_with_blinker_is_leaving_the_road(monkeypatch):
  car = Car(monkeypatch)
  car.drive(50, sign=60)
  car.drive(40, sign=60, yaw=-40, blinker=True)  # 0.8 s, 32 degrees
  assert car.drive(120, sign=40) == SIGN_40


@pytest.mark.parametrize("yaw, blinker", [(40, False), (10, True)])
def test_bend_and_lane_change_stay_on_the_road(monkeypatch, yaw, blinker):
  car = Car(monkeypatch)
  car.drive(50, sign=60)
  car.drive(40, sign=60, yaw=yaw, blinker=blinker)
  assert car.drive(120, sign=40) == NONE


@pytest.mark.parametrize("sign, lead, used", [(40, 71, False), (40, 60, False), (40, 59, True), (40, None, True), (50, 90, True)])
def test_traffic_ahead_can_contradict_a_much_lower_sign(monkeypatch, sign, lead, used):
  car = Car(monkeypatch)
  assert car.drive(120, sign=60, road=SAME_ROAD) == SIGN_60
  car.drive(50, sign=0)
  car.lead(lead)
  assert car.drive(120, sign=sign) == ((sign, True, False) if used else NONE)


def test_traffic_is_compared_with_the_last_navigation_limit_too(monkeypatch):
  car = Car(monkeypatch)
  car.drive(20, navi=80, sign=0)
  car.lead(85)
  assert car.drive(120, sign=60) == NONE
  assert car.drive(5, sign=60, road=RAMP) == SIGN_60


def test_decision_does_not_flicker_with_the_lead(monkeypatch):
  car = Car(monkeypatch)
  car.drive(120, sign=60)
  car.drive(50, sign=0)
  car.lead(71)
  assert car.drive(120, sign=40) == NONE
  car.lead(20)  # traffic stops at a light: the misread sign must not come back
  assert car.drive(100, sign=40) == NONE
  car.drive(20, sign=0)
  assert car.drive(120, sign=40) == SIGN_40
  car.lead(71)
  assert car.drive(100, sign=40) == SIGN_40


def test_first_sign_needs_no_earlier_limit(monkeypatch):
  car = Car(monkeypatch)
  car.lead(90)
  assert car.drive(120, sign=40) == SIGN_40


SIGN_50 = (50, True, False)
NAVI_80 = (80, False, False)


def sign_50(monkeypatch):
  car = Car(monkeypatch)
  assert car.drive(120, sign=50, road=SAME_ROAD) == SIGN_50
  return car


def test_much_higher_navigation_limit_does_not_replace_the_sign(monkeypatch):
  # Recorded: sign 50, then the navigation sent the 80 of the motorway behind the wall and the camera repeated it as its reading.
  car = sign_50(monkeypatch)
  assert car.drive(5, sign=50, navi=80) == SIGN_50
  assert car.drive(500, sign=80, navi=80) == SIGN_50
  assert car.drive(45, sign=80, navi=80, road=TURNED_OFF) == SIGN_50
  assert car.drive(10, sign=80, navi=80) == NAVI_80


def test_repeated_value_does_not_become_a_sign_afterwards(monkeypatch):
  car = sign_50(monkeypatch)
  car.drive(300, sign=80, navi=80)
  assert car.drive(45, sign=80) == NONE        # the navigation stops: nothing is reported, the 80 is not a sign
  assert car.drive(200, sign=80) == NONE
  assert car.drive(120, sign=60) == SIGN_60    # another value is a real reading


@pytest.mark.parametrize("navi, kept", [(60, False), (69, False), (70, True), (100, True)])
def test_only_a_jump_of_20_is_doubted(monkeypatch, navi, kept):
  car = sign_50(monkeypatch)
  assert car.drive(5, sign=50, navi=navi) == (SIGN_50 if kept else (navi, False, False))


def test_believable_navigation_limit_ends_it(monkeypatch):
  car = sign_50(monkeypatch)
  assert car.drive(100, sign=80, navi=80) == SIGN_50
  assert car.drive(5, sign=80, navi=60) == (60, False, False)
  assert car.drive(5, sign=80, navi=80) == NAVI_80  # decided once: 60 to 80 is the navigation's own change


def test_sign_just_lost_still_counts_but_an_old_one_does_not(monkeypatch):
  car = sign_50(monkeypatch)
  car.drive(25, sign=0)
  assert car.drive(5, sign=0, navi=80) == SIGN_50
  car = sign_50(monkeypatch)
  car.drive(35, sign=0)
  assert car.drive(5, sign=0, navi=80) == NAVI_80


@pytest.mark.parametrize("road", [TURNED_OFF, RAMP])
def test_sign_of_the_road_just_left_is_not_kept(monkeypatch, road):
  car = sign_50(monkeypatch)
  car.drive(5, sign=50, road=road)
  assert car.drive(5, sign=50, navi=80) == NAVI_80


@pytest.mark.parametrize("turn", [dict(road=TURNED_OFF), dict(yaw=-40, blinker=True)])
def test_sign_read_soon_after_turning_off_is_kept(monkeypatch, turn):
  # Recorded: out of a side street, the sign 50 from 214 m after the turn, then 80 from the navigation.
  car = Car(monkeypatch)
  car.drive(40, sign=0, **turn)
  car.drive(20, sign=0)
  assert car.drive(120, sign=50) == SIGN_50
  assert car.drive(5, sign=50, navi=80) == SIGN_50  # within LEFT_ROAD_M of the turn
  assert car.drive(500, sign=80, navi=80) == SIGN_50  # the earlier turn does not end it
  assert car.drive(45, sign=80, navi=80, road=TURNED_OFF) == SIGN_50  # the next one does
  assert car.drive(10, sign=80, navi=80) == NAVI_80


def test_second_turn_soon_after_the_first_forgets_the_sign(monkeypatch):
  car = Car(monkeypatch)
  car.drive(20, sign=0, road=TURNED_OFF)
  assert car.drive(120, sign=50) == SIGN_50
  car.drive(5, sign=50, road=TURNED_OFF)
  assert car.drive(5, sign=50, navi=80) == NAVI_80


@pytest.mark.parametrize("after", [1, 300])  # also when the turn itself is out of the 200 m window
def test_turn_with_blinker_forgets_the_sign(monkeypatch, after):
  car = Car(monkeypatch)
  assert car.drive(130, sign=50) == SIGN_50
  car.drive(40, sign=50, yaw=-40, blinker=True)
  car.drive(after, sign=50)
  assert car.drive(5, sign=50, navi=80) == NAVI_80


def test_sign_on_a_ramp_does_not_hold_the_motorway_back(monkeypatch):
  car = Car(monkeypatch)
  car.drive(100, sign=0, road=RAMP)
  assert car.drive(250, sign=50) == SIGN_50
  assert car.drive(5, sign=50, navi=80) == NAVI_80


def test_unconfirmed_sign_does_not_hold_the_navigation_back(monkeypatch):
  car = Car(monkeypatch)
  car.drive(90, sign=50)
  assert car.drive(100, sign=50, navi=80) == NAVI_80


def test_new_sign_replaces_the_kept_one(monkeypatch):
  car = sign_50(monkeypatch)
  assert car.drive(100, sign=80, navi=80) == SIGN_50
  assert car.drive(120, sign=40, navi=80) == SIGN_40


def test_camera_warning_still_slows_and_does_not_end_it(monkeypatch):
  car = sign_50(monkeypatch)
  car.drive(100, sign=80, navi=80)
  assert car.drive(20, sign=80, navi=80, camera=True) == (80, True, True)  # the camera's own limit and distance
  assert car.drive(20, sign=80, navi=80) == SIGN_50


def test_kept_sign_follows_the_setting(monkeypatch):
  car = sign_50(monkeypatch)
  assert car.drive(50, sign=80, navi=80) == SIGN_50
  car.values["RoadSignSpeedLimit"] = False
  assert car.drive(200, sign=80, navi=80) == NAVI_80
  car.values["RoadSignSpeedLimit"] = True
  assert car.drive(200, sign=80, navi=80) == NAVI_80


@pytest.mark.parametrize("kph, seconds, kept", [(69, 60, 50), (70, 4.9, 50), (70, 5.1, 0), (90, 5.1, 0)])
def test_driving_at_the_navigation_limit_confirms_it(kph, seconds, kept):
  check, distance = NaviRaiseCheck(), 200.0
  assert check.update(distance, 50, 0.0, 50, 0, -math.inf, 50)[0] == 0
  assert check.update(distance, 80, distance, 0, 80, -math.inf, 50)[0] == 50
  for _ in range(round(seconds * 100)):
    distance += kph / 360
    result, _ = check.update(distance, 80, 200.0, 0, 80, -math.inf, kph)
  assert result == kept


def test_overtaking_briefly_does_not_confirm_it():
  check = NaviRaiseCheck()
  check.update(200.0, 50, 0.0, 50, 0, -math.inf, 50)
  for i in range(3000):
    kept, _ = check.update(200.0 + i / 6, 80, 200.0, 0, 80, -math.inf, 75 if i % 500 < 450 else 60)
  assert kept == 50


@pytest.mark.parametrize("sign, during", [(60, (60, True, False)), (80, (80, True, True)), (100, (80, True, True))])
def test_only_a_lower_sign_replaces_a_held_section_limit(monkeypatch, sign, during):
  car = Car(monkeypatch)
  car.drive(1, road="0000008a32000000")  # motorway, 80
  assert car.drive(800, navi=80, camera=True) == (80, False, True)
  assert car.drive(1, navi=80, camera=True, road="0000800000200000") == (80, False, True)  # the navigation lost the road
  assert car.drive(50, sign=sign) == (80, True, True)
  assert car.drive(100, sign=sign) == during
  assert car.drive(10, sign=0) == (80, True, True)
  assert car.drive(1, sign=0, road="0000004a35400000") == NONE
