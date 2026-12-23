from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.hyundai import carstate, hyundaicanfd, interface
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, HyundaiExtFlags

NAVI_HU = 1348


def read_limit(monkeypatch, car, frames):
  values = {'HyundaiCameraSCC': 1}
  fingerprint = {bus: {} for bus in range(8)}
  fingerprint[0][NAVI_HU] = 8
  params = SimpleNamespace(get_int=lambda key: values.get(key, 0), get_bool=lambda key: key == 'ControlsReady',
                           get=lambda key: repr(fingerprint), put_bool=values.__setitem__)
  for module in (interface, carstate, hyundaicanfd):
    monkeypatch.setattr(module, 'Params', lambda: params)
  cp = CarInterface.get_params(car, fingerprint, [], False, False, False)
  assert cp.extFlags & HyundaiExtFlags.NAVI_CLUSTER
  cs = carstate.CarState(cp)
  parsers = cs.get_can_parsers(cp)
  packer = CANPacker('hyundai_kia_generic')
  out = []
  for i, (speed, general, camera) in enumerate(frames, 1):
    msg = packer.make_can_msg('Navi_HU', parsers[Bus.pt].bus, {
      'SpeedLim_Nav_Clu': speed, 'SpeedLim_Nav_General': general, 'SpeedLim_Nav_Cam': camera})
    for parser in parsers.values():
      parser.update([(i * 10_000_000, [msg])])
    ret = cs.update(parsers)
    out.append((ret.speedLimit, ret.speedLimitDistance > 0))
  return out


@pytest.mark.parametrize("car, road", [(CAR.HYUNDAI_CASPER, 80), (CAR.HYUNDAI_SONATA, 0)])
def test_road_limit_without_a_camera_never_brakes_for_a_camera(monkeypatch, car, road):
  frames = [(0, 1, 0), (80, 1, 0), (60, 0, 1), (80, 1, 0), (255, 1, 0), (80, 0, 0)]
  assert read_limit(monkeypatch, car, frames) == [
    (0, False), (road, False), (60, True), (road, False), (0, False), (0, False)]
