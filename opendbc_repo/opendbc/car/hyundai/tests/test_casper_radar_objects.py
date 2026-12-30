"""The gasoline Casper's radar object list on bus 1: read next to the SCC target, never as control points."""
import math

import pytest

import opendbc.car.hyundai.hyundaicanfd as hyundaicanfd
import opendbc.car.hyundai.radar_interface as radar_interface_module
from opendbc.car import structs
from opendbc.car.hyundai.radar_interface import RadarInterface
from opendbc.car.hyundai.values import CAR, HyundaiFlags

STEP_NS = 10_000_000
# Recorded 12-30, decoded by hand from the bit layout
OBJECTS = [
  (0x210, bytes.fromhex("aa4f2712231030facbe4fa253f194003" + "00" * 16), 1),
  (0x214, bytes.fromhex("9a91271224ff30030581038f000bc0fe00000001040210f0089106dd3a000000"), 1),
]


def scc11(distance=38.2, speed=0.5, status=1):
  value = status << 22 | 200 << 24 | round(distance * 10) << 33 | round((speed + 170) * 10) << 44
  return 0x420, value.to_bytes(8, "little"), 2


def make_interface(monkeypatch, mode=0, car=CAR.HYUNDAI_CASPER):
  class FakeParams:
    def get_int(self, key):
      return mode if key == "EnableRadarTracks" else 0

  monkeypatch.setattr(radar_interface_module, "Params", FakeParams)
  monkeypatch.setattr(hyundaicanfd, "Params", FakeParams)
  cp = structs.CarParams()
  cp.carFingerprint = car
  cp.flags = HyundaiFlags.CAMERA_SCC.value
  cp.safetyConfigs = [structs.CarParams.SafetyConfig()]
  return RadarInterface(cp)


class Feed:
  def __init__(self, interface):
    self.interface, self.now = interface, 1_000_000_000

  def run(self, frames, objects=OBJECTS):
    result = None
    for i in range(frames):
      self.now += STEP_NS
      result = self.interface.update([(self.now, [scc11()] + (list(objects) if i % 5 == 0 else []))]) or result
    return result


@pytest.mark.parametrize("mode", (-1, 0))
def test_objects_are_published_apart_from_the_control_points(monkeypatch, mode):
  interface = make_interface(monkeypatch, mode)
  interface.v_ego = 15.0
  result = Feed(interface).run(20)
  assert [str(p.radarSource) for p in result.points] == ["scc"] and result.points[0].dRel == pytest.approx(38.2)
  values = [(p.trackId, p.dRel, p.yRel, p.vRel, p.vLead, p.yvRel, p.trackState) for p in result.displayPoints]
  assert values == [
    pytest.approx((32, 61.35, -4.10, -2.19, 12.81, 0.25, 16), abs=1e-4),
    pytest.approx((40, 13.05, 2.80, 1.43, 16.43, 0.11, 255), abs=1e-4),
    pytest.approx((41, 13.20, 5.25, -13.15, 1.85, 0.0, 2), abs=1e-4),
  ]
  assert all(p.measured and str(p.radarSource) == "frontRadar" and math.isnan(p.aRel) for p in result.displayPoints)
  assert not result.errors.canError


def test_silent_list_expires_and_is_no_fault(monkeypatch):
  feed = Feed(make_interface(monkeypatch))
  assert feed.run(20).displayPoints
  result = feed.run(20, ())
  assert not result.displayPoints and len(result.points) == 1 and not result.errors.canError
  assert feed.run(10).displayPoints


def test_car_without_the_list_works_as_before(monkeypatch):
  result = Feed(make_interface(monkeypatch)).run(300, ())
  assert not result.displayPoints and len(result.points) == 1 and not result.errors.canError


def test_missing_definition_keeps_the_scc_target(monkeypatch):
  original = radar_interface_module.CANParser

  def parser(name, *args, **kwargs):
    if name == "hyundai_canfd_radar_generated":
      raise FileNotFoundError(name)
    return original(name, *args, **kwargs)

  monkeypatch.setattr(radar_interface_module, "CANParser", parser)
  result = Feed(make_interface(monkeypatch)).run(20)
  assert not result.displayPoints and len(result.points) == 1


@pytest.mark.parametrize("mode, car", [(-2, CAR.HYUNDAI_CASPER), (3, CAR.HYUNDAI_CASPER), (0, CAR.HYUNDAI_CASPER_EV), (0, CAR.HYUNDAI_SONATA)])
def test_only_the_casper_with_scc_modes_reads_it(mode, car):
  cp = structs.CarParams()
  cp.carFingerprint = car
  assert radar_interface_module.get_scc_object_can_parser(cp, mode) is None
