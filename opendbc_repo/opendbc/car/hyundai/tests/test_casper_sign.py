from types import SimpleNamespace

import pytest

from opendbc.car import Bus
from opendbc.car.hyundai import carstate, hyundaicanfd, interface
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR

NAVI_HU, LKAS12 = 0x544, 0x53E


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
    self.frame = 0
    self.drive(1)  # messages are registered on first use

  def drive(self, meters, sign=None, navi=0, camera=False, addinfo=0):
    for _ in range(round(meters * 2)):  # 0.5 m per 10 ms frame; the sign message comes at 10 Hz
      self.frame += 1
      self.cs.totalDistance += 0.5
      now = self.frame * 10_000_000
      self.parsers[Bus.pt].update([(now, [(NAVI_HU, navi_hu(navi, camera), 0)])])
      messages = [(LKAS12, lkas12(sign, addinfo), 2)] if sign is not None and self.frame % 10 == 0 else []
      self.parsers[Bus.cam].update([(now, messages)])
      ret = self.cs.update(self.parsers)
    return ret.speedLimit, ret.speedLimitFromSign, ret.speedLimitDistance > 0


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
  assert car.drive(10, sign=50, navi=80) == (80, False, False)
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
