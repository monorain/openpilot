from types import SimpleNamespace
import math

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.carrot import carrot_serv
from openpilot.selfdrive.carrot.tests.test_vehicle_speed_camera_control import _car_state


@pytest.fixture
def navigation_update(monkeypatch):
  values = {"AutoNaviSpeedBumpSpeed": 22, "AutoNaviSpeedBumpTime": 5,
            "AutoNaviSpeedBumpEndDistance": 600, "AutoNaviSpeedCtrlMode": 2,
            "AutoNaviSpeedCtrlEnd": 10, "AutoNaviSpeedDecelRate": 135,
            "AutoNaviRearCameraHoldDistance": 100,
            "AutoNaviSpeedSafetyFactor": 100, "AutoNaviCountDownMode": 2,
            "VehicleNaviCanControl": 1, "VehicleNaviSchoolZoneControl": 1,
            "VehicleSpeedCameraControlMode": 1, "IsMetric": 1, "AutoRoadSpeedLimitOffset": -1}

  class Params:
    def __init__(self, *_args):
      pass

    def get(self, key):
      return str(values.get(key, 0))

    def get_int(self, key):
      return int(self.get(key))

    def get_float(self, key):
      return float(self.get(key))

    def get_bool(self, key):
      return bool(self.get_int(key))

  monkeypatch.setattr(carrot_serv, "Params", Params)
  serv = carrot_serv.CarrotServ()
  monkeypatch.setattr(serv, "_update_carrot_navi", lambda _sm: False)
  monkeypatch.setattr(serv, "_update_gps", lambda *_args: 0.)
  monkeypatch.setattr(serv, "update_nav_instruction", lambda _sm: None)
  monkeypatch.setattr(serv, "update_auto_turn", lambda *_args, **_kwargs: (250., "none", 250., 0.))
  CS = _car_state(speed_limit=0, distance=0, v_ego=22 / 3.6)
  CS.vehicleNaviActive = CS.vehicleNaviAvailable = True

  class SubMaster(dict):
    valid = {"carState": True}
    alive = {"carState": True, "selfdriveState": True, "navInstruction": False}

  sm = SubMaster(carState=CS, selfdriveState=SimpleNamespace(distanceTraveled=0.))
  sent = {}
  pm = SimpleNamespace(send=lambda name, message: sent.update({name: message}))

  def update(distance_traveled=None):
    if distance_traveled is not None:
      sm['selfdriveState'].distanceTraveled = distance_traveled
    serv.update_navi("", sm, pm, 200., [], [], 200., "gpsLocationExternal")
    return sent["carrotMan"].carrotMan

  update.sm, update.values = sm, values
  return serv, CS, update


@pytest.mark.parametrize('source', ['cam', 'bump', 'hda', 'hda_bump'])
@pytest.mark.parametrize('speed_kph', [20., 40., 80.])
@pytest.mark.parametrize('distance', [75.3, 150., 250.])
def test_camera_and_bump_keep_configured_approach_curve(navigation_update, source, speed_kph, distance):
  serv, CS, update = navigation_update
  serv.update_params = lambda: None
  serv.autoNaviSpeedBumpSpeed = 25.
  serv.autoNaviSpeedBumpTime = 5.
  serv.autoNaviSpeedCtrlEnd = 6.
  serv.autoNaviSpeedDecelRate = 1.5
  CS.vEgo = speed_kph / 3.6
  bump = source in ('bump', 'hda_bump')
  target, margin_sec = (25., 5.) if bump else (50., 6.)
  if source in ('cam', 'bump'):
    serv.active_count, serv.active_sdi_count = 80, 200
    serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = (22 if bump else 1), target, distance
  elif bump:
    CS.speedBumpDistance = distance
  else:
    CS.speedLimit, CS.speedLimitDistance = target, distance
  result = update()
  # Historical kinematic curve: no extra ego-speed lead or implicit rate scaling.
  target_ms = target / 3.6
  expected = math.sqrt(target_ms**2 + 3. * max(0., distance - target_ms * margin_sec)) * 3.6
  assert result.desiredSource == source
  assert result.desiredSpeed == int(expected)


@pytest.mark.parametrize("sdi_type", (75, 76))
def test_rear_camera_holds_through_pass_and_releases_by_traveled_distance(navigation_update, sdi_type):
  serv, CS, update = navigation_update
  serv.active_count, serv.active_sdi_count = 80, 200
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = sdi_type, 50, 20
  assert update().desiredSpeed == 50
  result = update(20)
  assert result.xSpdDist == 0  # Countdown ends at the camera, not at hold release.
  assert (result.desiredSource, result.desiredSpeed) == ("cam", 50)
  assert "100m" in result.szSdiDescr
  for _ in range(10):
    assert update(20).desiredSpeed == 50  # Stopping does not consume the hold.
  assert update(119).desiredSpeed == 50
  result = update(120)
  assert (result.desiredSource, result.desiredSpeed) == ("road", 200)
  assert not serv.rear_camera_events


def test_rear_hold_survives_next_guidance_and_preserves_stronger_limit(navigation_update):
  serv, CS, update = navigation_update
  serv.active_count, serv.active_sdi_count = 80, 200
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 76, 50, 20
  update()
  update(20)
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 1, 80, 1000
  assert update(21).desiredSpeed == 50
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 22, 22, 15
  result = update(22)
  assert (result.desiredSource, result.desiredSpeed) == ("bump", 22)
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = -1, 0, 0
  assert update(40).desiredSpeed == 50


def test_rear_hold_disconnect_resumes_stock_control(navigation_update):
  serv, CS, update = navigation_update
  serv.active_count, serv.active_sdi_count = 80, 200
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 75, 50, 20
  update()
  CS.speedLimit, CS.speedLimitDistance = 30, 10
  serv.active_count = 1
  result = update(20)
  assert (result.desiredSource, result.desiredSpeed) == ("hda", 30)
  assert not serv.rear_camera_events


@pytest.mark.parametrize("reset", ("disabled", "off_route", "distance_reset", "session", "no_car_state"))
def test_rear_hold_clears_invalid_or_disabled_tracking(navigation_update, reset):
  serv, CS, update = navigation_update
  serv.active_count, serv.active_sdi_count = 80, 200
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 75, 50, 20
  update()
  assert serv.rear_camera_events
  serv.xSpdType = -1
  if reset == "disabled":
    serv.autoNaviRearCameraHoldDistance = 0
  elif reset == "off_route":
    serv.carrot_navi_off_route = True
  elif reset == "session":
    serv._reset_carrot_navi_sequences("next-session")
  speed, remaining = serv._rear_camera_speed(None if reset == "no_car_state" else CS, -1 if reset == "distance_reset" else 0)
  assert (speed, remaining) == (250, 0)
  assert not serv.rear_camera_events


def test_rear_hold_does_not_arm_distant_or_front_camera(navigation_update):
  serv, CS, update = navigation_update
  serv.active_count, serv.active_sdi_count = 80, 200
  for kind, distance in ((1, 20), (76, 500), (75, 0)):
    serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = kind, 50, distance
    update()
    assert not serv.rear_camera_events


@pytest.mark.parametrize("stock_source", ("hda", "hda_bump", "hda_section", "school"))
def test_connected_external_without_hazard_never_falls_back_to_stock(navigation_update, stock_source):
  serv, CS, update = navigation_update
  if stock_source == "hda":
    CS.speedLimit, CS.speedLimitDistance = 50, 10
  elif stock_source == "hda_bump":
    CS.speedBumpDistance = 30
  elif stock_source == "hda_section":
    CS.vehicleNaviSectionActive, CS.vehicleNaviSpeed = True, 30
  else:
    CS.schoolZoneActive = True
  serv.active_count = 80
  result = update()
  assert (result.desiredSource, result.desiredSpeed) == ("road", 200)
  assert not result.vehicleNaviActive
  assert result.xSpdCountDown == 100
  assert result.nRoadLimitSpeed == 30

  serv.active_count = 1  # The existing connection timer expires on this update.
  result = update()
  assert result.desiredSource == stock_source
  assert result.desiredSpeed in (22, 30, 50)
  assert result.leftSec == 100  # Publish an idle beat when changing source.


def test_uploaded_bump_distance_mismatch_uses_external_release_point(navigation_update):
  serv, CS, update = navigation_update
  serv.active_count, serv.active_sdi_count = 80, 200
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 22, 22, 13
  CS.speedBumpDistance = 30.62
  result = update()
  assert (result.desiredSource, result.desiredSpeed) == ("bump", 22)
  assert result.xSpdCountDown == 1  # External 13 m, not stock 30.62 m.
  assert update().leftSec == 1

  serv.xSpdDist = 5.5
  CS.speedBumpDistance = 22
  result = update()
  assert (result.desiredSource, result.desiredSpeed) == ("road", 200)
  assert result.leftSec == 0
  assert not result.vehicleNaviActive


def test_connected_external_camera_wins_over_closer_stock_bump(navigation_update):
  serv, CS, update = navigation_update
  serv.active_count, serv.active_sdi_count = 80, 200
  serv.xSpdType, serv.xSpdLimit, serv.xSpdDist = 1, 60, 20
  CS.speedBumpDistance = 8
  CS.speedLimit, CS.speedLimitDistance = 50, 10
  result = update()
  assert (result.desiredSource, result.desiredSpeed) == ("cam", 60)
  assert result.xSpdCountDown == 2
  assert result.nRoadLimitSpeed == 30


def test_stock_mobile_zone_slows_only_in_mode_three_and_yields_to_a_lower_camera(navigation_update):
  serv, CS, update = navigation_update
  serv.update_params = lambda: None
  serv.autoNaviSpeedCtrlEnd, serv.autoNaviSpeedDecelRate = 8., 1.2
  CS.vehicleNaviMobileZoneSpeed, CS.vehicleNaviMobileZoneDistance = 60, 300
  serv.autoNaviSpeedCtrlMode = 2
  result = update()
  assert (result.desiredSource, result.desiredSpeed) == ("road", 200)
  serv.autoNaviSpeedCtrlMode = 3
  result = update()
  expected = math.sqrt((60 / 3.6)**2 + 2 * 1.2 * (300 - 60 / 3.6 * 8)) * 3.6
  assert (result.desiredSource, result.desiredSpeed) == ("hda", int(expected))
  CS.vehicleNaviMobileZoneDistance = 1
  result = update()
  assert (result.desiredSource, result.desiredSpeed) == ("hda", 60)
  assert serv.nRoadLimitSpeed != 60  # the zone limit is not a road limit
  CS.speedLimit, CS.speedLimitDistance = 50, 1
  assert update().desiredSpeed == 50
  CS.speedLimit = CS.speedLimitDistance = CS.vehicleNaviMobileZoneSpeed = CS.vehicleNaviMobileZoneDistance = 0
  assert update().desiredSpeed == 200


@pytest.mark.parametrize("source", ["none", "app", "kisa", "mapbox"])
def test_sign_limit_only_fills_in_for_navigation(navigation_update, source):
  serv, CS, update = navigation_update
  assert update().nRoadLimitSpeed == 30
  serv.active_count = 80 if source == "app" else 0
  serv.active_kisa_count = 80 if source == "kisa" else 0
  serv.mapbox_nav_active = source == "mapbox"
  CS.speedLimit, CS.speedLimitFromSign = 50, True
  result = update()
  assert result.nRoadLimitSpeed == (50 if source == "none" else 30)
  assert result.desiredSpeed == 200  # a sign is not a camera
  if source == "none":
    CS.speedLimit, CS.speedLimitDistance = 80, 1  # a camera warning while the car keeps the sign: only the camera slows
    result = update()
    assert (result.nRoadLimitSpeed, result.desiredSpeed) == (50, 80)
    CS.speedLimitFromSign, CS.speedLimitDistance = False, 0
    assert update().nRoadLimitSpeed == 80


@pytest.mark.parametrize("source, enabled", [("none", True), ("none", False), ("app", True), ("kisa", True), ("mapbox", True)])
def test_motorway_limit_after_a_merge(navigation_update, source, enabled):
  serv, CS, update = navigation_update
  if enabled:
    update.values.update(RampMergeSpeedLimit=1, RampMergeSpeedPercent=100)
  serv.active_count = 200 if source == "app" else 0
  serv.active_kisa_count = 200 if source == "kisa" else 0
  serv.mapbox_nav_active = source == "mapbox"
  CS.speedLimit, CS.vehicleNaviMergeSpeed = 30, 80
  state = log.LaneChangeState
  meta, lead = SimpleNamespace(laneChangeState=state.laneChangeFinishing), SimpleNamespace(status=True, vLead=59 / 3.6)
  update.sm.update(modelV2=SimpleNamespace(meta=meta), radarState=SimpleNamespace(leadOne=lead))
  for _ in range(30):
    result = update()
  assert result.nRoadLimitSpeed == 30
  meta.laneChangeState = state.off
  result = update()
  assert result.nRoadLimitSpeed == (80 if enabled and source == "none" else 30)
  assert result.desiredSpeed == 200
  CS.vehicleNaviMergeSpeed = CS.speedLimit = 0  # left for a road without a limit
  assert update().nRoadLimitSpeed == 30


@pytest.mark.parametrize("percent, expected", [(100, 80), (50, 65), (0, 53), (500, 80)])  # out of range: 10-100
def test_merge_percent_setting(navigation_update, percent, expected):
  _, CS, update = navigation_update
  update.values.update(RampMergeSpeedLimit=1, RampMergeSpeedPercent=percent)
  CS.speedLimit, CS.vehicleNaviMergeSpeed, CS.vEgo = 30, 80, 50 / 3.6
  state = log.LaneChangeState
  meta, lead = SimpleNamespace(laneChangeState=state.laneChangeFinishing), SimpleNamespace(status=True, vLead=59 / 3.6)
  update.sm.update(modelV2=SimpleNamespace(meta=meta), radarState=SimpleNamespace(leadOne=lead))
  for _ in range(30):
    update()
  meta.laneChangeState = state.off
  assert update().nRoadLimitSpeed == expected
  CS.speedLimit = 80
  assert update().nRoadLimitSpeed == 80


@pytest.mark.parametrize("enabled, start, external, expected", [
  (1, 250, False, 70), (1, 240, False, 40), (1, 0, False, 40), (0, 250, False, 40), (1, 250, True, 40), (1, -5, False, 40),
])
def test_merge_start_distance(navigation_update, enabled, start, external, expected):
  serv, CS, update = navigation_update
  update.values.update(RampMergeSpeedLimit=enabled, RampMergeSpeedPercent=50, RampMergeStartDistance=start)
  serv.active_count = 80 if external else 0
  serv.nRoadLimitSpeed = 40
  CS.speedLimit, CS.vehicleNaviMergeSpeed, CS.vehicleNaviMergeDistance, CS.vEgo = 40, 80, 245., 59 / 3.6
  meta = SimpleNamespace(laneChangeState=log.LaneChangeState.off)
  update.sm.update(modelV2=SimpleNamespace(meta=meta), radarState=SimpleNamespace(leadOne=SimpleNamespace(status=False, vLead=0.)))
  assert update().nRoadLimitSpeed == expected


@pytest.mark.parametrize("shared, mobile, zone_kph, target", [
  (5, -1, 60, 65), (5, 10, 60, 70), (5, 0, 60, 60), (-1, 15, 60, 75), (-1, -1, 60, 60),  # factor 100%
  (5, 20, 30, 33), (5, 20, 40, 44), (5, 99, 60, 80),
])
def test_mobile_zone_has_its_own_offset(navigation_update, shared, mobile, zone_kph, target):
  _, CS, update = navigation_update
  update.values.update(AutoNaviSpeedCtrlMode=3, AutoNaviSpeedLimitOffset=shared, MobileZoneSpeedLimitOffset=mobile)
  CS.vehicleNaviMobileZoneSpeed, CS.vehicleNaviMobileZoneDistance = zone_kph, 1
  result = update()
  assert (result.desiredSource, result.desiredSpeed) == ("hda", target)


@pytest.mark.parametrize("mobile", [0, 20])
def test_mobile_zone_offset_leaves_other_cameras_alone(navigation_update, mobile):
  _, CS, update = navigation_update
  update.values.update(AutoNaviSpeedCtrlMode=3, AutoNaviSpeedLimitOffset=5, MobileZoneSpeedLimitOffset=mobile)
  CS.speedLimit, CS.speedLimitDistance = 60, 1
  assert update().desiredSpeed == 65
  CS.vehicleNaviMobileZoneSpeed, CS.vehicleNaviMobileZoneDistance = 60, 1
  assert update().desiredSpeed == min(65, 60 + mobile)  # the lower target wins


@pytest.mark.parametrize("control, predicted, external, slows", [(1, 1, False, True), (0, 1, False, False), (1, 0, False, False), (1, 1, True, False)])
def test_casper_curve_slows_on_any_road(navigation_update, control, predicted, external, slows):
  serv, CS, update = navigation_update
  update.values.update(VehicleNaviCurveControl=control, VehicleNaviCurveMppControl=predicted, VehicleNaviCurveSpeedFactor=100,
                       VehicleNaviCurveCtrlEnd=3, AutoCurveSpeedLowerLimit=30)
  serv.active_count = 80 if external else 0
  CS.vehicleNaviCurveAnyRoad, CS.vehicleNaviCurveRoadAllowed = True, False
  CS.vehicleNaviCurveRouteActive, CS.vehicleNaviCurveRouteState, CS.vehicleNaviCurveIsRamp = False, 0, False
  CS.vehicleNaviCurveSpeed, CS.vehicleNaviCurveCurvature, CS.vehicleNaviCurveDistance = 56., 1 / 111, 0.
  result = update()
  assert (result.desiredSource, result.desiredSpeed) == (("hda_curve", 56) if slows else (result.desiredSource, 200))
  CS.vehicleNaviCurveDistance = 200.
  expected = math.sqrt((56 / 3.6)**2 + 2 * 1.35 * (200 - 56 / 3.6 * 3)) * 3.6
  assert update().desiredSpeed == (int(expected) if slows else 200)
  CS.vehicleNaviCurveAnyRoad = False
  assert update().desiredSpeed == 200


@pytest.mark.parametrize("can_control, any_mode, mode, app, slows", [
  (0, True, 2, False, True), (0, True, 3, False, True), (0, True, 1, False, False), (0, True, 3, True, False), (0, False, 3, False, False),
  (1, False, 2, False, True)])
def test_stock_bump_without_vehicle_navi_can_control(navigation_update, can_control, any_mode, mode, app, slows):
  serv, CS, update = navigation_update
  serv.update_params = lambda: None
  serv.vehicleNaviCanControl, serv.autoNaviSpeedCtrlMode = can_control, mode
  serv.autoNaviSpeedBumpSpeed, serv.autoNaviSpeedBumpTime, serv.autoNaviSpeedDecelRate = 28., 1., 1.
  serv.autoNaviSpeedBumpEndDistance = 2.
  serv.active_count = 80 if app else 0
  CS.vEgo, CS.speedBumpAnyMode, CS.speedBumpDistance = 50 / 3.6, any_mode, 60
  result = update()
  expected = int(math.sqrt((28 / 3.6)**2 + 2 * (60 - 28 / 3.6)) * 3.6)
  assert (result.desiredSource, result.desiredSpeed) == (("hda_bump", expected) if slows else ("road", 200))
  assert result.activeCarrot == (5 if slows and can_control else 1 if app else 0)  # no HDA icon or navigation state on the Casper
  CS.speedBumpDistance = 3
  assert update().desiredSpeed == (28 if slows else 200)
  CS.speedBumpDistance = 2  # AutoNaviSpeedBumpEndDistance
  assert update().desiredSpeed == 200


def test_casper_bump_speed_is_reached_before_the_zone_and_held_through_it(navigation_update):
  serv, CS, update = navigation_update
  serv.update_params = lambda: None
  serv.vehicleNaviCanControl, serv.autoNaviSpeedCtrlMode = 0, 2
  serv.autoNaviSpeedBumpSpeed, serv.autoNaviSpeedBumpTime, serv.autoNaviSpeedDecelRate = 30., 1., 1.
  serv.autoNaviSpeedBumpEndDistance = 2.
  CS.vEgo, CS.speedBumpAnyMode, CS.speedBumpZone = 30 / 3.6, True, 27.
  desired = {}
  for distance in range(100, -1, -1):
    CS.speedBumpDistance = distance
    desired[distance] = update().desiredSpeed
  assert desired[100] > desired[60] > desired[40] > 30
  assert {desired[d] for d in range(3, 36)} == {30}  # from 1 s (8 m) before the zone to its end
  assert desired[2] == desired[0] == 200


def test_accelerator_overrides_the_casper_bump(navigation_update):
  serv, CS, update = navigation_update
  serv.update_params = lambda: None
  serv.vehicleNaviCanControl, serv.autoNaviSpeedCtrlMode, serv.autoNaviSpeedBumpSpeed = 0, 2, 28.
  serv.autoNaviSpeedBumpEndDistance = 2.
  CS.vEgo, CS.speedBumpAnyMode, CS.speedBumpDistance = 40 / 3.6, True, 5
  assert update().desiredSpeed == 28
  CS.gasPressed = True
  assert (update().desiredSpeed, update().desiredSource) == (40, "gas")


@pytest.mark.parametrize("setting, speed", [(0, 200), (50, 50), (80, 80), (30, 30), (10, 30), (-1, 200)])
def test_tollgate_speed_setting(navigation_update, setting, speed):
  serv, CS, update = navigation_update
  update.values.update(TollgateSpeed=setting, VehicleNaviCanControl=0, AutoNaviSpeedCtrlMode=0, AutoNaviSpeedDecelRate=100)
  serv.update_params()
  CS.vEgo = 90 / 3.6
  desired = {}
  for distance in (1939, 300, 100, 16, 1, 0):
    CS.tollgateDistance = distance
    result = update()
    desired[distance] = result.desiredSpeed
    if distance == 1:
      assert result.desiredSource == ("hda_toll" if speed < 200 else "road")
      assert result.activeCarrot == 0  # no HDA icon or navigation state
  assert desired[16] == desired[1] == speed  # reached 2 s before it
  assert desired[1939] >= 200 and desired[0] == 200
  if 0 < speed < 200:
    assert desired[300] > desired[100] >= speed


def test_accelerator_overrides_the_tollgate(navigation_update):
  serv, CS, update = navigation_update
  update.values.update(TollgateSpeed=50, VehicleNaviCanControl=0)
  serv.update_params()
  CS.vEgo, CS.tollgateDistance = 70 / 3.6, 10
  assert update().desiredSpeed == 50
  CS.gasPressed = True
  assert (update().desiredSpeed, update().desiredSource) == (70, "gas")
  CS.gasPressed = False
  assert update().desiredSpeed == 70


def test_external_navigation_takes_over_from_the_tollgate(navigation_update):
  serv, CS, update = navigation_update
  update.values.update(TollgateSpeed=50)
  serv.update_params()
  CS.vEgo, CS.tollgateDistance = 70 / 3.6, 10
  assert serv._vehicle_tollgate_speed(CS) == 50
  serv.external_navigation_active = True
  assert serv._vehicle_tollgate_speed(CS) == 250
