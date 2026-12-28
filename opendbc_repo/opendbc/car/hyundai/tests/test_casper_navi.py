from types import SimpleNamespace

import pytest

from opendbc.can import CANPacker
from opendbc.car import Bus
from opendbc.car.hyundai import carstate, hyundaicanfd, interface
from opendbc.car.hyundai.casper_navi import CasperNaviPreview
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR

SEGMENT, PREVIEW, NAVI_HU = 0x40A, 0x40C, 0x544
# Recorded on the car: road restarts at offset 0, then a fixed camera (60 km/h) 1174 m ahead.
RESTART = bytes.fromhex("0000000524600000")
FIXED_60 = bytes.fromhex("d00000009604001c")
ZONE_50 = bytes.fromhex("b3000000cb070004")  # mobile zone, 50 km/h, 1995 m
BUMP = bytes.fromhex("060000003600000c")
LIMIT_CHANGE = bytes.fromhex("d70000000000000c")


def profile(kind, speed, offset, counter=0):
  value = (speed // 5 + 1) << 4 | kind
  return (value | offset << 32 | 16 << 54 | counter << 59).to_bytes(8, "little")


def navi_hu(speed=0, camera=False):
  return bytes([speed, 0x50, 0xD0, 0x4C if camera else 0x0C, 0, 0, 0, 0])


class Car:
  def __init__(self, monkeypatch, car=CAR.HYUNDAI_CASPER, **settings):
    values = {"HyundaiCameraSCC": 1, "VehicleSpeedCameraDistanceTime": 70} | settings
    fingerprint = {bus: {} for bus in range(8)}
    fingerprint[0][NAVI_HU] = 8
    params = SimpleNamespace(get_int=lambda key: values.get(key, 0), get_bool=lambda key: key == "ControlsReady" or bool(values.get(key, 0)),
                             get=lambda key: repr(fingerprint), put_bool=values.__setitem__)
    for module in (interface, carstate, hyundaicanfd):
      monkeypatch.setattr(module, "Params", lambda: params)
    cp = CarInterface.get_params(car, fingerprint, [], False, False, False)
    self.cs = carstate.CarState(cp)
    self.parsers = self.cs.get_can_parsers(cp)
    self.packer = CANPacker("hyundai_kia_generic")
    self.frame = 0
    self.step()  # Navi_HU is registered on first use

  def step(self, *messages, move=0.0):
    self.frame += 1
    self.cs.totalDistance += move
    for parser in self.parsers.values():
      parser.update([(self.frame * 10_000_000, [(a, d, 0) for a, d in messages])])
    return self.cs.update(self.parsers)

  def drive(self, meters):
    for _ in range(round(meters * 2)):
      ret = self.step(move=0.5)
    return ret

  def send(self, address, data):
    for _ in range(3):  # the car sends every message three times, 40 ms apart
      ret = self.step((address, data))
      for _ in range(3):
        self.step()
    return ret


def zone(ret):
  return ret.vehicleNaviMobileZoneSpeed, round(ret.vehicleNaviMobileZoneDistance)


def test_recorded_messages_decode_to_the_known_cameras(monkeypatch):
  car = Car(monkeypatch)
  for data in (FIXED_60, ZONE_50, BUMP, LIMIT_CHANGE):
    car.send(PREVIEW, data)
  assert [(c["kind"], c["speed"], round(c["target"])) for c in car.cs.casper_navi.cameras] == [(0, 60, 1174), (3, 50, 1995)]


def test_mobile_zone_starts_at_the_lead_distance_and_ends_behind_it(monkeypatch):
  car = Car(monkeypatch)
  assert zone(car.send(PREVIEW, ZONE_50)) == (0, 0)
  assert zone(car.step(move=1640)) == (0, 0)  # 355 m left, starts at 50 x 7.0
  assert zone(car.step(move=10)) == (50, 345)
  assert zone(car.step(move=345)) == (50, 1)
  assert zone(car.step(move=25)) == (50, 1)
  ret = car.step(move=10)
  assert zone(ret) == (0, 0)
  assert (ret.speedLimit, ret.speedLimitDistance) == (0, 0)  # never reported as a road limit or stock warning


def test_new_road_ahead_drops_old_previews_but_not_the_ones_that_follow(monkeypatch):
  car = Car(monkeypatch)
  car.send(PREVIEW, ZONE_50)
  car.step((SEGMENT, RESTART))
  assert car.cs.casper_navi.cameras == []
  # As recorded: the last copy of the restart arrives after the first new preview.
  for message in ((SEGMENT, RESTART), (PREVIEW, FIXED_60), (SEGMENT, RESTART)):
    for _ in range(3):
      car.step()
    car.step(message)
  assert [c["speed"] for c in car.cs.casper_navi.cameras] == [60]
  car.send(SEGMENT, bytes.fromhex("2200000521000000"))  # an ordinary segment keeps them
  assert len(car.cs.casper_navi.cameras) == 1


def test_repeated_report_updates_one_camera(monkeypatch):
  car = Car(monkeypatch)
  car.send(PREVIEW, profile(3, 60, 1999))
  car.step(move=1942)
  car.send(PREVIEW, profile(3, 60, 65, 1))
  assert [round(c["target"]) for c in car.cs.casper_navi.cameras] == [2007]


def test_stock_warning_uses_the_real_distance_and_only_with_the_same_limit(monkeypatch):
  car = Car(monkeypatch)
  car.send(PREVIEW, FIXED_60)
  ret = car.step((NAVI_HU, navi_hu(60, True)), move=730)
  assert ret.speedLimitDistance == pytest.approx(444)  # estimate would be 420
  assert car.drive(443.5).speedLimitDistance == 1
  assert car.drive(20).speedLimitDistance == 1  # held until the stock warning ends
  assert car.step((NAVI_HU, navi_hu())).speedLimitDistance == 0

  car = Car(monkeypatch)
  car.send(PREVIEW, FIXED_60)
  assert car.step((NAVI_HU, navi_hu(50, True)), move=800).speedLimitDistance == pytest.approx(350)


def test_warning_is_never_extended_after_the_estimate_ran_out(monkeypatch):
  car = Car(monkeypatch)
  car.step((NAVI_HU, navi_hu(50, True)))
  assert car.drive(400).speedLimitDistance == 1
  assert car.send(PREVIEW, profile(0, 50, 300)).speedLimitDistance == 1


def test_a_mobile_zone_never_replaces_the_distance_of_a_stock_warning(monkeypatch):
  car = Car(monkeypatch)
  car.send(PREVIEW, profile(3, 50, 400))
  assert car.step((NAVI_HU, navi_hu(50, True))).speedLimitDistance == pytest.approx(350)


def test_lowest_mobile_limit_wins():
  preview = CasperNaviPreview()
  preview.cameras = [{"kind": 3, "speed": 80, "target": 100}, {"kind": 3, "speed": 60, "target": 300}]
  assert preview.mobile_zone(0, 7) == (60, 300)


def test_other_classic_can_cars_are_unchanged(monkeypatch):
  car = Car(monkeypatch, CAR.HYUNDAI_SONATA)
  assert zone(car.send(PREVIEW, profile(3, 50, 200))) == (0, 0)
  assert car.cs.casper_navi is None
  assert not {SEGMENT, PREVIEW} & car.parsers[Bus.pt].addresses


def test_missing_previews_do_not_make_can_invalid(monkeypatch):
  car = Car(monkeypatch)
  states = car.parsers[Bus.pt].message_states
  assert states[SEGMENT].ignore_alive and states[PREVIEW].ignore_alive


def test_recorded_ramp_counts_as_leaving_the_road_until_the_motorway(monkeypatch):
  car = Car(monkeypatch)
  car.send(SEGMENT, bytes.fromhex("ce07000531000000"))  # same road, next entry 1998 m ahead
  assert not car.cs.casper_navi.left_road(car.cs.totalDistance)
  for entry in ("0000803a15000100", "0000003a15200000", "0101003a25400000", "4f03008a32600000", "5405008a22000000"):
    car.send(SEGMENT, bytes.fromhex(entry))
  assert [(round(p), t, v) for p, t, v in car.cs.casper_navi.roads] == [(0, 5, 30), (257, 5, 30), (847, 2, 80), (1364, 2, 80)]
  for meters, left in ((299, True), (500, True), (45, True), (5, False), (500, False)):
    car.drive(meters)
    assert car.cs.casper_navi.left_road(car.cs.totalDistance) is left


def test_turn_into_another_road_counts_for_300_m(monkeypatch):
  car = Car(monkeypatch)
  assert not car.cs.casper_navi.left_road(car.cs.totalDistance)
  car.send(SEGMENT, RESTART)
  car.drive(299)
  assert car.cs.casper_navi.left_road(car.cs.totalDistance)
  car.drive(3)
  assert not car.cs.casper_navi.left_road(car.cs.totalDistance)


def test_leaving_the_road_drops_the_ramp_that_was_ahead(monkeypatch):
  car = Car(monkeypatch)
  for entry in ("9001003a25400000", "bc02003a25600000"):  # ramps 400 and 700 m ahead
    car.send(SEGMENT, bytes.fromhex(entry))
  car.drive(100)
  car.send(SEGMENT, RESTART)  # turned into an ordinary road before them
  car.drive(400)
  assert not car.cs.casper_navi.left_road(car.cs.totalDistance)


def test_recorded_ramp_reports_the_motorway_limit_until_just_past_its_start(monkeypatch):
  car = Car(monkeypatch)
  merge_speed = lambda: car.cs.casper_navi.merge_speed(car.cs.totalDistance)  # noqa: E731
  assert merge_speed() == 0
  for entry in ("0000803a15000100", "0000003a15200000", "0101003a25400000"):
    car.send(SEGMENT, bytes.fromhex(entry))
  assert merge_speed() == 0  # the motorway is not known yet
  car.send(SEGMENT, bytes.fromhex("4f03008a32600000"))
  for meters, speed in ((1, 80), (800, 80), (140, 80), (10, -1)):  # begins after 847 m
    car.drive(meters)
    assert merge_speed() == speed
  car.send(SEGMENT, RESTART)
  assert merge_speed() == 0


@pytest.mark.parametrize("entries", [
  ("0000003a15200000", "4f03008a31600000"),                      # leads to an ordinary road
  ("0000003a15200000", "0101003121400000", "4f03008a32600000"),  # an ordinary road in between
  ("0000008a15200000", "4f03008a32600000"),                      # the motorway limit is not higher
  ("0000000a15200000", "4f03008a32600000"),                      # unknown ramp limit
  ("0000003a15200000", "0a04008a32600000"),                      # still 1034 m away
  ("0000003111200000", "4f03008a32600000"),                      # not on a ramp
])
def test_no_motorway_limit_for_other_roads(monkeypatch, entries):
  car = Car(monkeypatch)
  for entry in entries:
    car.send(SEGMENT, bytes.fromhex(entry))
  assert car.cs.casper_navi.merge_speed(car.cs.totalDistance) == 0


def test_new_route_drops_the_motorway_ahead(monkeypatch):
  car = Car(monkeypatch)
  for entry in ("0000003a15200000", "4f03008a32600000"):
    car.send(SEGMENT, bytes.fromhex(entry))
  assert car.cs.casper_navi.merge_speed(car.cs.totalDistance) == 80
  car.send(SEGMENT, bytes.fromhex("0000003a15600000"))
  assert car.cs.casper_navi.merge_speed(car.cs.totalDistance) == 0


CURVES = 0x40B


def bend(offset, radius, counter=0, span=5, path=0, kind=1):
  """Curve point; radius as the navigation gives it, + left."""
  value = 511 if radius is None else 511 + round(radius / 3.8)
  return (offset | path << 13 | counter << 19 | span << 23 | value << 33 | kind << 53).to_bytes(8, "little")


def curve_car(monkeypatch, **settings):
  car = Car(monkeypatch, **({"VehicleNaviCurveControl": 1} | settings))
  car.send(SEGMENT, RESTART)
  return car


def curve(ret):
  return ret.vehicleNaviCurveAnyRoad, round(ret.vehicleNaviCurveDistance), round(1 / ret.vehicleNaviCurveCurvature) if ret.vehicleNaviCurveCurvature else 0


def test_recorded_curve_is_decoded(monkeypatch):
  # 14f 14:21: 1977 m ahead, code 557, driven with 145 m radius
  car = curve_car(monkeypatch)
  car.send(CURVES, bytes.fromhex("b90700055a042000"))
  assert curve(car.drive(1000)) == (False, 0, 0)  # further than the look-ahead
  ret = car.drive(477)
  assert curve(ret) == (True, 500, 157)
  assert ret.vehicleNaviCurveSpeed == pytest.approx(65, abs=1)
  assert ret.vehicleNaviCurveRouteState == 0 and not ret.vehicleNaviCurveRoadAllowed  # not a motorway


def test_curve_holds_through_its_end(monkeypatch):
  car = curve_car(monkeypatch)
  for i, (offset, radius) in enumerate([(300, 400), (310, 150), (320, 400), (330, None)]):
    car.send(CURVES, bend(offset, radius, i % 4))
  assert curve(car.drive(200)) == (True, 110, 133)
  assert curve(car.drive(112)) == (True, 0, 133)
  assert curve(car.drive(12)) == (True, 0, 359)
  assert curve(car.drive(12)) == (False, 0, 0)


def test_right_curve_and_nearer_gentler_curve(monkeypatch):
  car = curve_car(monkeypatch)
  car.send(CURVES, bend(100, 400))
  car.send(CURVES, bend(700, -60, 1))
  assert curve(car.drive(20)) == (True, 80, 359)  # the sharp one still leaves room
  assert curve(car.drive(300)) == (True, 380, -55)


@pytest.mark.parametrize("message", [bend(300, 100, path=1), bend(300, 100, kind=16), bend(300, None), bend(8191, 100), bend(30, 100)], ids=str)
def test_other_points_are_ignored(monkeypatch, message):
  car = curve_car(monkeypatch)
  car.send(CURVES, message)
  assert curve(car.drive(20)) == (False, 0, 0)


def test_restarted_path(monkeypatch):
  car = curve_car(monkeypatch)
  car.send(CURVES, bend(200, 100))
  car.drive(170)
  car.send(SEGMENT, RESTART)
  assert curve(car.drive(5)) == (False, 0, 0)        # not on the new path
  car.send(CURVES, bend(25, -100))                   # appears right at the car, other direction
  assert curve(car.drive(5)) == (False, 0, 0)
  car.send(CURVES, bend(20, 100, 1))                 # the curve that was announced long before
  assert curve(car.drive(5)) == (True, 15, 89)


def test_new_report_replaces_the_old_one(monkeypatch):
  car = curve_car(monkeypatch)
  car.send(CURVES, bend(300, 60))
  car.drive(100)
  car.send(CURVES, bend(201, 500, 1))
  assert curve(car.drive(20)) == (True, 181, 451)


def test_curves_are_off_by_default_and_for_other_cars(monkeypatch):
  for car in (curve_car(monkeypatch, VehicleNaviCurveControl=0), curve_car(monkeypatch, car=CAR.HYUNDAI_SONATA)):
    car.send(CURVES, bend(300, 60))
    ret = car.drive(100)
    assert curve(ret) == (False, 0, 0) and ret.vehicleNaviCurveSpeed == 0
  assert CURVES not in car.parsers[Bus.pt].addresses


def test_missing_curves_do_not_make_can_invalid(monkeypatch):
  assert Car(monkeypatch).parsers[Bus.pt].message_states[CURVES].ignore_alive


def ramp_car(monkeypatch):
  car = Car(monkeypatch)
  for entry in ("0000003a15200000", "4f03008a32600000"):  # 30 km/h ramp, 80 km/h motorway in 847 m
    car.send(SEGMENT, bytes.fromhex(entry))
  return car


def test_merge_distance_counts_down_to_the_motorway(monkeypatch):
  car = ramp_car(monkeypatch)
  assert car.step().vehicleNaviMergeDistance == 0  # no curves known
  car.send(CURVES, bend(500, 640))
  car.send(CURVES, bend(1500, None, 1))
  assert car.step().vehicleNaviMergeDistance == pytest.approx(847, abs=1)
  assert car.drive(600).vehicleNaviMergeDistance == pytest.approx(247, abs=1)


@pytest.mark.parametrize("radius, clear", [(210, False), (-210, False), (240, True), (None, True)])  # 0.9 x: 189 and 216 m
def test_merge_distance_waits_for_a_tight_curve(monkeypatch, radius, clear):
  car = ramp_car(monkeypatch)
  car.send(CURVES, bend(700, radius))
  car.send(CURVES, bend(1200, 60, 1))  # on the motorway: does not matter
  assert (car.drive(690).vehicleNaviMergeDistance > 0) == clear
  assert car.drive(25).vehicleNaviMergeDistance == pytest.approx(132, abs=1)  # passed


def test_merge_distance_ends_with_the_ramp(monkeypatch):
  car = ramp_car(monkeypatch)
  car.send(CURVES, bend(1500, None))
  assert car.drive(860).vehicleNaviMergeDistance == 1  # the limit may switch a little late
  ret = car.drive(100)
  assert (ret.vehicleNaviMergeSpeed, ret.vehicleNaviMergeDistance) == (-1, 0)
  car = ramp_car(monkeypatch)
  car.send(CURVES, bend(500, 640))
  car.send(SEGMENT, RESTART)
  assert car.step().vehicleNaviMergeDistance == 0


def bump(offset, counter=0, path_index=0, profile_type=16, value=6):
  return (value | offset << 32 | path_index << 48 | profile_type << 54 | counter << 59).to_bytes(8, "little")


def road(offset, road_type, limit=0):
  return (offset | limit // 10 << 28 | road_type << 32).to_bytes(8, "little")


def test_recorded_bump_is_held_until_it_is_passed(monkeypatch):
  car = Car(monkeypatch)
  assert car.step().speedBumpDistance == 0
  ret = car.send(PREVIEW, BUMP)  # announced 54 m ahead: the bump comes from 20 m before that and is passed 7 m after it
  assert (ret.speedBumpDistance, ret.speedBumpZone, ret.speedBumpAnyMode) == (61, 27, True)
  assert ret.speedLimit == ret.speedLimitDistance == ret.vehicleNaviMobileZoneSpeed == 0  # not a camera
  assert car.drive(60).speedBumpDistance == 1
  assert car.drive(1).speedBumpDistance == 0
  assert car.drive(30).speedBumpDistance == 0


def test_nearest_bump_first_and_only_within_300_m(monkeypatch):
  car = Car(monkeypatch)
  car.send(PREVIEW, bump(320, counter=1))
  assert car.send(PREVIEW, bump(294)).speedBumpDistance == 0
  assert car.drive(1).speedBumpDistance == 300
  assert car.drive(299.5).speedBumpDistance == 0.5
  assert car.drive(0.5).speedBumpDistance == 26  # recorded: 27 m between two bumps


def test_repeated_announcement_moves_the_bump(monkeypatch):
  car = Car(monkeypatch)
  car.send(PREVIEW, bump(100))
  assert car.send(PREVIEW, bump(95, counter=1)).speedBumpDistance == 102
  assert car.drive(102).speedBumpDistance == 0
  assert car.drive(5).speedBumpDistance == 0


def test_turning_off_forgets_the_bumps_ahead(monkeypatch):
  car = Car(monkeypatch)
  assert car.send(PREVIEW, bump(100)).speedBumpDistance == 107
  assert car.send(SEGMENT, RESTART).speedBumpDistance == 0
  assert car.send(PREVIEW, bump(60, counter=1)).speedBumpDistance == 67


@pytest.mark.parametrize("fields", [{"path_index": 1}, {"profile_type": 1}, {"value": 7}, {"value": 0x106}])
def test_other_messages_are_not_bumps(monkeypatch, fields):
  assert Car(monkeypatch).send(PREVIEW, bump(100, **fields)).speedBumpDistance == 0


@pytest.mark.parametrize("road_type, distance", [(1, 207), (4, 207), (2, 0)])
def test_bump_on_a_motorway_is_ignored(monkeypatch, road_type, distance):
  car = Car(monkeypatch)
  car.send(SEGMENT, road(0, 1))
  car.send(SEGMENT, road(150, road_type, 80))
  assert car.send(PREVIEW, bump(200)).speedBumpDistance == distance
  assert car.send(PREVIEW, bump(145, counter=1)).speedBumpDistance == 152  # before that road


def test_other_cars_get_no_bumps(monkeypatch):
  car = Car(monkeypatch, car=CAR.HYUNDAI_SONATA)
  ret = car.send(PREVIEW, bump(100))
  assert (ret.speedBumpDistance, ret.speedBumpZone, ret.speedBumpAnyMode) == (0, 0, False)


# Recorded in a tunnel, 1.5 km after the first camera of a section enforcement: no road, and 0.1 s later no warning.
ROAD_LOST = bytes.fromhex("0000800000200000")
WARNING_80 = bytes.fromhex("5050d04c00000000")
ROAD_80 = bytes.fromhex("5050d02c00000000")
NO_LIMIT = bytes.fromhex("0050d02c00000000")
RAMP_40 = bytes.fromhex("0000004a35400000")


def section_car(monkeypatch, warned=2070, **settings):
  car = Car(monkeypatch, **settings)
  car.send(SEGMENT, road(0, 2, 80))
  car.send(NAVI_HU, WARNING_80)
  assert car.drive(warned).speedLimit == 80
  return car


def limit(ret):
  return ret.speedLimit, ret.speedLimitDistance, ret.speedLimitFromSign


def buttons(car, value, cruise):
  scc = car.packer.make_can_msg("SCC12", 0, {"ACCMode": int(cruise)})
  tcs = car.packer.make_can_msg("TCS13", 0, {"ACC_REQ": int(cruise)})
  return car.step((scc[0], scc[1]), (tcs[0], tcs[1]), (0x4F1, car.packer.make_can_msg("CLU11", 0, {"CF_Clu_CruiseSwState": value})[1]))


def test_section_limit_is_held_while_the_navigation_lost_the_road(monkeypatch):
  car = section_car(monkeypatch)
  assert limit(car.step()) == (80, 1, False)
  for ret in (car.send(SEGMENT, ROAD_LOST), car.step((NAVI_HU, ROAD_80)), car.drive(5), car.send(NAVI_HU, NO_LIMIT), car.drive(3140)):
    assert ret.speedLimit == 80 and ret.speedLimitDistance == 1  # without a gap
  assert ret.speedLimitFromSign  # a cap: the road limit and the set speed stay
  assert limit(car.send(SEGMENT, RAMP_40)) == (0, 0, False)
  assert limit(car.send(NAVI_HU, bytes.fromhex("2853d02c00000000"))) == (40, 0, False)


def test_section_that_ends_on_a_known_road_is_not_held(monkeypatch):
  car = section_car(monkeypatch, warned=5150)
  assert limit(car.step((NAVI_HU, ROAD_80))) == (80, 0, False)
  assert limit(car.send(SEGMENT, ROAD_LOST)) == (80, 0, False)  # lost only afterwards


@pytest.mark.parametrize("warned", [68, 140, 600, 715])
def test_warning_of_a_single_camera_is_not_held(monkeypatch, warned):
  car = section_car(monkeypatch, warned=warned)
  car.send(SEGMENT, ROAD_LOST)
  assert limit(car.step((NAVI_HU, NO_LIMIT))) == (0, 0, False)


def test_road_lost_long_before_the_warning_ends_is_not_held(monkeypatch):
  car = section_car(monkeypatch)
  car.send(SEGMENT, ROAD_LOST)
  car.drive(60)
  assert limit(car.step((NAVI_HU, NO_LIMIT))) == (0, 0, False)


def test_held_section_gives_up_after_10_km(monkeypatch):
  car = section_car(monkeypatch)
  car.send(SEGMENT, ROAD_LOST)
  car.step((NAVI_HU, NO_LIMIT))
  assert car.step(move=9999.0).speedLimit == 80
  assert car.step(move=2.0).speedLimit == 0
  assert car.drive(1).speedLimit == 0


def test_new_warning_replaces_the_held_section(monkeypatch):
  car = section_car(monkeypatch)
  car.send(SEGMENT, ROAD_LOST)
  car.step((NAVI_HU, NO_LIMIT))
  ret = car.step((NAVI_HU, navi_hu(60, camera=True)))
  assert (ret.speedLimit, ret.speedLimitFromSign) == (60, False)
  assert limit(car.step((NAVI_HU, NO_LIMIT))) == (0, 0, False)


@pytest.mark.parametrize("button, cruise, held", [(1, True, False), (1, False, True), (2, True, True), (3, True, True), (0, True, True)])
def test_only_res_with_cruise_on_ends_the_held_section(monkeypatch, button, cruise, held):
  car = section_car(monkeypatch)
  car.send(SEGMENT, ROAD_LOST)
  car.step((NAVI_HU, NO_LIMIT))
  assert buttons(car, 0, cruise).cruiseState.enabled == cruise
  assert buttons(car, button, cruise).speedLimit == (80 if held else 0)
  assert buttons(car, button, True).speedLimit == (80 if held else 0)  # cruise comes back while RES is still pressed
  assert buttons(car, 0, True).speedLimit == (80 if held else 0)


def test_other_cars_hold_no_section(monkeypatch):
  car = Car(monkeypatch, car=CAR.HYUNDAI_SONATA)
  car.send(NAVI_HU, WARNING_80)
  car.drive(2070)
  car.send(SEGMENT, ROAD_LOST)
  assert car.step((NAVI_HU, NO_LIMIT)).speedLimit == 0


TOLLGATE = bytes.fromhex("08000000cf070014")  # recorded: a toll gate 1999 m ahead


def test_recorded_tollgate_counts_down_and_is_held_until_it_is_passed(monkeypatch):
  car = Car(monkeypatch)
  assert car.step().tollgateDistance == 0
  ret = car.send(PREVIEW, TOLLGATE)
  assert ret.tollgateDistance == 1939  # it may come 60 m before the announced position
  assert ret.speedLimit == ret.speedLimitDistance == ret.vehicleNaviMobileZoneSpeed == ret.speedBumpDistance == 0
  assert car.drive(1900).tollgateDistance == 39
  assert car.drive(98.5).tollgateDistance == 1
  assert car.drive(0.5).tollgateDistance == 0


def test_repeated_and_second_tollgate(monkeypatch):
  car = Car(monkeypatch)
  car.send(PREVIEW, bump(500, value=8))
  assert car.send(PREVIEW, bump(490, value=8, counter=1)).tollgateDistance == 430  # the same one, moved
  assert car.send(PREVIEW, bump(900, value=8)).tollgateDistance == 430
  assert car.drive(490).tollgateDistance == 350


def test_turning_off_forgets_the_tollgate_ahead(monkeypatch):
  car = Car(monkeypatch)
  assert car.send(PREVIEW, TOLLGATE).tollgateDistance > 0
  assert car.send(SEGMENT, RESTART).tollgateDistance == 0


@pytest.mark.parametrize("fields", [{"path_index": 1}, {"profile_type": 1}, {"value": 7}, {"value": 12}, {"value": 0x108}])
def test_other_messages_are_not_tollgates(monkeypatch, fields):
  assert Car(monkeypatch).send(PREVIEW, bump(500, **({"value": 8} | fields))).tollgateDistance == 0


def test_other_cars_get_no_tollgate(monkeypatch):
  assert Car(monkeypatch, car=CAR.HYUNDAI_SONATA).send(PREVIEW, TOLLGATE).tollgateDistance == 0
