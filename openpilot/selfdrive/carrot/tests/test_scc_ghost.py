"""The SCC target jumps from the car ahead to something standing (recorded 12-30, 55 km/h). The camera keeps seeing the car drive."""
from dataclasses import replace

import pytest

from openpilot.selfdrive.carrot.radar_motion.controller import DPathRadarController
from openpilot.selfdrive.carrot.tests.test_radar_motion_predictor import Point, model_with_lead

EGO = 15.0
CAR = Point(0, 38.0, 0.0, v_rel=0.5, source="scc")
STANDING = Point(0, 37.0, 0.0, v_rel=-15.0, source="scc")


class Drive:
  def __init__(self, mode=0, v_ego=EGO):
    self.controller, self.time_s, self.v_ego = DPathRadarController(enable_radar_tracks=mode), 0.0, v_ego

  def step(self, scc, camera=(35.0, 0.3, 14.5, 0.93), frames=1):
    """Returns whether the published lead is the SCC target. camera: distance, lateral, speed, probability."""
    distance, lateral, speed, probability = camera
    used = []
    for _ in range(frames):
      model = model_with_lead(distance, lateral, speed, probability=probability)
      lead = self.controller.update(self.time_s, self.v_ego, () if scc is None else (scc,), model).lead_one
      used.append(lead is not None and lead["radar"])
      if lead is not None and not lead["radar"]:
        assert lead["vLead"] == pytest.approx(speed, abs=1.0)
      if scc is not None:
        scc = replace(scc, d_rel=scc.d_rel + scc.v_rel * 0.05)
      self.time_s += 0.05
    self.scc = scc
    return used


def following(**kwargs):
  drive = Drive(**kwargs)
  assert all(drive.step(CAR, frames=10))
  return drive


@pytest.mark.parametrize("mode", (-1, 0))
@pytest.mark.parametrize("missing", (0, 1, 3))
def test_standing_target_behind_the_moving_car_is_ignored_to_the_end(mode, missing):
  drive = following(mode=mode)
  drive.step(None, frames=missing)
  assert not any(drive.step(STANDING, frames=45))
  back = replace(drive.scc, d_rel=drive.scc.d_rel - 1.5)
  drive.step(None, frames=2)  # recorded: gone for a moment, then back at 3 m
  assert not any(drive.step(back, frames=2))
  assert all(drive.step(replace(CAR, d_rel=45.0), frames=5))  # the car ahead again: the radar is used at once


@pytest.mark.parametrize("camera", [
  (35.0, 0.3, 14.5, 0.80),   # not sure
  (35.0, 0.3, 3.0, 0.97),    # sees something slow
  (35.0, 0.3, 9.0, 0.97),    # a different speed than the car ahead had
  (60.0, 0.3, 14.5, 0.97),   # a different car
  (35.0, 2.0, 14.5, 0.97),   # the car ahead leaves the lane
], ids=str)
def test_any_doubt_of_the_camera_keeps_the_radar(camera):
  drive = following()
  assert all(drive.step(STANDING, camera, frames=20))


def test_standing_car_revealed_by_a_lane_change_is_kept():
  # It stands farther away than the car that left the lane.
  drive = following()
  assert all(drive.step(replace(STANDING, d_rel=45.0), frames=20))


def test_standing_target_without_a_car_before_it_is_kept():
  assert all(Drive().step(STANDING, frames=20))
  drive = following()
  drive.step(None, frames=8)
  assert all(drive.step(STANDING, frames=20))


def test_car_ahead_that_brakes_hard_is_kept():
  drive = following()
  speed, distance, used = 15.5, 38.0, []
  while speed > 0.5:
    speed, distance = speed - 0.5, distance + (speed - EGO) * 0.05  # 10 m/s^2
    used += drive.step(replace(CAR, d_rel=distance, v_rel=speed - EGO))  # the camera notices nothing
  assert len(used) > 20 and all(used)


@pytest.mark.parametrize("camera", [(20.0, 0.2, 1.0, 0.95), (35.0, 0.3, 14.5, 0.5)], ids=str)
def test_camera_is_asked_again_every_frame(camera):
  drive = following()
  assert not any(drive.step(STANDING, frames=10))
  assert all(drive.step(drive.scc, camera, frames=10))
  assert all(drive.step(drive.scc, frames=10))  # and the target stays


def test_other_target_while_ignoring_is_used():
  drive = following()
  assert not any(drive.step(STANDING, frames=10))
  assert all(drive.step(replace(drive.scc, d_rel=drive.scc.d_rel - 8.0), frames=10))


def test_ignoring_has_an_end():
  drive = following()
  slow = replace(STANDING, v_rel=-0.1)
  drive.v_ego = 2.6  # hardly any distance is lost; this never passes
  assert all(drive.step(slow, frames=5))
  drive = following(v_ego=8.0)
  assert all(drive.step(replace(CAR, v_rel=7.0, d_rel=60.0), (58.0, 0.3, 14.8, 0.95), frames=5))
  used = drive.step(replace(STANDING, d_rel=60.0, v_rel=-8.0), (58.0, 0.3, 14.8, 0.95), frames=130)
  assert not any(used[:95]) and all(used[102:])


@pytest.mark.parametrize("v_ego, ignored", [(6.0, False), (8.0, True)])
def test_slow_driving_keeps_the_radar(v_ego, ignored):
  drive = Drive(v_ego=v_ego)
  camera = (35.0, 0.3, 14.5, 0.95)
  assert all(drive.step(replace(CAR, v_rel=15.0 - v_ego), camera, frames=10))
  assert any(drive.step(replace(STANDING, v_rel=-v_ego), camera, frames=5)) != ignored


@pytest.mark.parametrize("mode", (1, 2, 3))
def test_modes_that_compare_with_the_camera_are_unchanged(mode, monkeypatch):
  drive = Drive(mode=mode)
  monkeypatch.setattr(drive.controller.scc_ghost, "update", lambda *_args: pytest.fail("SCC-only rule"))
  drive.step(CAR, frames=5)
  drive.step(STANDING, frames=5)


def test_missing_road_path_forgets_the_car_ahead():
  drive = following()
  drive.controller.update(drive.time_s, EGO, (), type("Model", (), {})())
  assert all(drive.step(STANDING, frames=5))


def test_slow_traffic_that_nearly_stops_is_kept():
  drive = Drive(v_ego=8.0)
  camera = (20.0, 0.3, 8.5, 0.95)
  assert all(drive.step(replace(CAR, d_rel=20.0, v_rel=-2.5), camera, frames=10))
  assert all(drive.step(replace(STANDING, d_rel=19.0, v_rel=-6.0), camera, frames=5))  # 5.5 to 2 m/s


# --- the radar's object list (gasoline Casper) ---------------------------------------------------------------------------------------
AHEAD = Point(38, 38.0, -0.5, v_rel=0.5, trackState=255)


def listed(drive, scc, objects, camera=(35.0, 0.3, 14.5, 0.93), frames=1):
  """As Drive.step, with the object list. Returns whether the published lead is the SCC target."""
  distance, lateral, speed, probability = camera
  used = []
  for _ in range(frames):
    lead = drive.controller.update(drive.time_s, drive.v_ego, (scc,), model_with_lead(distance, lateral, speed, probability=probability),
                                   object_points=objects).lead_one
    used.append(lead is not None and lead["radar"])
    scc = replace(scc, d_rel=scc.d_rel + scc.v_rel * 0.05)
    objects = tuple(replace(o, d_rel=o.d_rel + o.v_rel * 0.05) for o in objects)
    drive.time_s += 0.05
  drive.scc = scc
  return used


def beside(y_rel=5.5, **kwargs):
  return Point(**{**dict(track_id=60, d_rel=37.8, y_rel=y_rel, v_rel=-15.0, trackState=90), **kwargs})


def test_standing_object_beside_the_road_is_ignored_even_when_first_seen_standing():
  # No car before it and a camera that is less sure: the camera rule alone keeps this one.
  camera = (35.0, 0.3, 14.5, 0.6)
  assert all(listed(Drive(), STANDING, (), camera, 20))
  assert not any(listed(Drive(), STANDING, (beside(), AHEAD), camera, 40))
  assert not any(listed(Drive(), STANDING, (beside(-5.5), AHEAD), camera, 40))


@pytest.mark.parametrize("y_rel", (-2.0, 0.0, 2.0))
def test_standing_object_in_the_path_is_kept_whatever_the_camera_says(y_rel):
  # Something stops in the gap behind the car ahead: the camera rule alone would ignore it.
  drive = following()
  assert not any(listed(drive, STANDING, (), frames=5))
  drive = following()
  assert all(listed(drive, STANDING, (beside(y_rel), beside(5.5, track_id=61), AHEAD), frames=20))


def test_object_that_comes_into_the_path_ends_the_ignoring():
  drive = Drive()
  assert not any(listed(drive, STANDING, (beside(), AHEAD), frames=5))
  assert all(listed(drive, drive.scc, (beside(1.0, d_rel=drive.scc.d_rel), AHEAD), frames=5))


@pytest.mark.parametrize("objects", [
  (beside(3.4), AHEAD),                                   # within a lane: the car left behind by a lane change
  (beside(),),                                            # no car drives ahead
  (beside(), replace(AHEAD, d_rel=20.0)),                 # it has not passed the standing object yet
  (beside(), replace(AHEAD, y_rel=2.5)),                  # it drives in the next lane
  (beside(), replace(AHEAD, trackState=3)),               # just appeared
  (beside(), replace(AHEAD, v_rel=-14.0)),                # it stands too
  (beside(d_rel=50.0), AHEAD),                            # another object: the list does not know the target
  (beside(v_rel=-10.0), AHEAD),
], ids=("lane", "nobody", "not passed", "next lane", "new", "standing", "distance", "speed"))
def test_unclear_list_keeps_the_radar(objects):
  assert all(listed(Drive(), STANDING, objects, (35.0, 0.3, 14.5, 0.6), 10))


@pytest.mark.parametrize("camera", [(35.0, 0.3, 14.5, 0.4), (35.0, 0.3, 2.0, 0.95)], ids=("unsure", "slow"))
def test_list_needs_a_driving_lead_of_the_camera(camera):
  assert all(listed(Drive(), STANDING, (beside(), AHEAD), camera, 10))


def test_moving_target_and_slow_driving_are_kept():
  assert all(listed(Drive(), replace(STANDING, v_rel=-10.0), (beside(v_rel=-10.0), AHEAD), frames=10))
  drive = Drive(v_ego=6.0)
  objects = (beside(v_rel=-6.0), replace(AHEAD, v_rel=9.0))
  assert all(listed(drive, replace(STANDING, v_rel=-6.0), objects, frames=10))


def test_short_clutter_in_the_path_does_not_bring_the_target_back():
  drive = following()
  assert not any(listed(drive, STANDING, (beside(1.0, trackState=3),), frames=10))


def test_object_list_never_becomes_a_lead():
  output = Drive().controller.update(0.0, EGO, (), model_with_lead(35.0, 0.3, 14.5, probability=0.0), object_points=(AHEAD, beside(0.0)))
  assert output.lead_one is None and output.lead_two is None
  assert not any((output.lead_left, output.lead_right, output.leads_left, output.leads_center, output.leads_right, output.leads_cutin))


@pytest.mark.parametrize("mode", (1, 2, 3))
def test_other_modes_do_not_use_the_list(mode):
  results = []
  for objects in ((), (beside(), AHEAD)):
    drive = Drive(mode=mode)
    results.append(listed(drive, STANDING, objects, frames=10))
  assert results[0] == results[1]
