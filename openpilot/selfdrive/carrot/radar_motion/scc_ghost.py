"""Ignore a standing SCC target behind a car that the camera still sees driving.

SCC-only modes use the OEM object without comparing it with the camera. Recorded on a gasoline Casper at 55 km/h: the SCC target
changed within 0.1 s from the car ahead (38 m, 56 km/h) to something standing at 37 m, which counted down to 0 m in 3 s without
anything there. The camera saw the car ahead at 50 km/h all the time (probability 0.82-0.99). The request reached -4 m/s^2.

A car cannot lose that speed at once, and the car ahead has just driven where the standing target is said to be. Anything less clear
keeps the SCC target: a farther one (the car ahead may have left the lane in front of a standing car), one that was standing when first
seen, and any doubt of the camera, which is asked again every frame.

The gasoline Casper's radar also sends all its objects, with their lateral position (the SCC target has none). There the standing thing
was 5-6 m beside the path in a bend. Where that list is available it decides first: an object of the target's distance and speed
near the path keeps the target whatever the camera says; if all such objects are far beside the path while a car drives in the path at
least as far away, the target is ignored.
"""

import math

STANDING_MPS = 2.5
STANDING_KEEP_MPS = 3.0
MOVING_MPS = 5.0             # the car ahead, for SCC before the change and for the camera
MIN_EGO_MPS = 7.0
MIN_SPEED_DROP_MPS = 5.0
MAX_CHANGE_S = 0.3
MAX_FARTHER_M = 1.0
MAX_CAMERA_SPEED_ERROR_MPS = 4.0
MAX_CAMERA_DISTANCE_ERROR_M = 6.0
MAX_CAMERA_DISTANCE_ERROR = 0.3
MAX_CAMERA_PATH_M = 1.2
CAMERA_PROB = 0.85
CAMERA_KEEP_PROB = 0.7
MAX_JUMP_M = 3.0
MAX_IGNORE_S = 5.0
# object list: which objects can be the SCC target, and where they are
OBJECT_DISTANCE_M = 4.0
OBJECT_DISTANCE = 0.08
OBJECT_SPEED_MPS = 2.5
BESIDE_PATH_M = 4.0          # more than a lane: a standing car in the lane that a lane change leaves is nearer
NEAR_PATH_M = 2.5
NEAR_PATH_MIN_SEEN = 5       # radar cycles; clutter beside the road lives for a few
DRIVING_PATH_M = 1.5
DRIVING_MIN_SEEN = 10
BESIDE_CAMERA_PROB = 0.5     # the camera's lead is followed instead


class SccGhost:
  def __init__(self) -> None:
    self.reset()

  def reset(self) -> None:
    self.moving = None  # (time, distance, speed) of the last moving SCC target
    self.since = None
    self.last = None  # (time, distance, relative speed) while ignoring

  @staticmethod
  def _objects_say(scc, objects) -> str:
    """'near' or 'beside' the path for the SCC target, '' if the list does not tell. objects: (radar point, d_path) pairs."""
    gate = max(OBJECT_DISTANCE_M, OBJECT_DISTANCE * scc.d_rel)
    same = [(point, min(abs(d_path), abs(point.y_rel))) for point, d_path in objects
            if abs(point.d_rel - scc.d_rel) <= gate and abs(point.v_rel - scc.v_rel) <= OBJECT_SPEED_MPS]
    if any(offset < NEAR_PATH_M and point.radar_track_state >= NEAR_PATH_MIN_SEEN for point, offset in same):
      return "near"
    if (same and scc.v_lead < STANDING_MPS and all(offset >= BESIDE_PATH_M for _, offset in same)
        and any(abs(d_path) <= DRIVING_PATH_M and point.radar_track_state >= DRIVING_MIN_SEEN
                and point.v_lead >= MOVING_MPS and point.d_rel >= scc.d_rel - MAX_FARTHER_M for point, d_path in objects)):
      return "beside"
    return ""

  def _camera_sees_moving(self, vision, speed: float) -> bool:
    return (vision is not None and vision.probability >= (CAMERA_PROB if self.since is None else CAMERA_KEEP_PROB)
            and vision.velocity >= MOVING_MPS and vision.velocity - speed >= MIN_SPEED_DROP_MPS)

  def update(self, time_s: float, v_ego: float, scc, vision, vision_d_path: float, objects=()) -> bool:
    """True while the SCC target must not be used. scc: d_rel, v_rel, v_lead or None. vision: the camera's lead or None.
    objects: (radar point, d_path) of the radar's object list, where the car sends one."""
    if self.moving is not None and not 0.0 <= time_s - self.moving[0] <= MAX_CHANGE_S:
      self.moving = None
    if scc is None:  # recorded: a missing message or two before the standing target came back
      return False

    said = self._objects_say(scc, objects) if objects else ""
    if said == "near":
      self.since = self.last = None
      if scc.v_lead >= MOVING_MPS:
        self.moving = (time_s, scc.d_rel, scc.v_lead)
      return False
    if (said == "beside" and v_ego >= MIN_EGO_MPS and vision is not None and vision.probability >= BESIDE_CAMERA_PROB
        and vision.velocity >= MOVING_MPS):
      self.since = time_s  # asked again every frame, so this may last; the last metres go by the rule below
      self.last = (time_s, scc.d_rel, scc.v_rel)
      return True

    if self.since is not None:
      last_s, distance, v_rel = self.last
      dt = time_s - last_s
      if (0.0 <= dt <= MAX_CHANGE_S and 0.0 <= time_s - self.since <= MAX_IGNORE_S and scc.v_lead < STANDING_KEEP_MPS
          and abs(scc.d_rel - (distance + v_rel * dt)) <= MAX_JUMP_M and self._camera_sees_moving(vision, scc.v_lead)):
        self.last = (time_s, scc.d_rel, scc.v_rel)
        return True
      self.reset()

    if scc.v_lead >= MOVING_MPS:
      self.moving = (time_s, scc.d_rel, scc.v_lead)
      return False
    if self.moving is None or scc.v_lead >= STANDING_MPS or v_ego < MIN_EGO_MPS:
      return False

    _, distance, speed = self.moving
    if (speed - scc.v_lead >= MIN_SPEED_DROP_MPS and scc.d_rel <= distance + MAX_FARTHER_M
        and self._camera_sees_moving(vision, scc.v_lead)
        and abs(vision.velocity - speed) <= MAX_CAMERA_SPEED_ERROR_MPS
        and abs(vision.d_rel - distance) <= max(MAX_CAMERA_DISTANCE_ERROR_M, MAX_CAMERA_DISTANCE_ERROR * distance)
        and math.isfinite(vision_d_path) and abs(vision_d_path) <= MAX_CAMERA_PATH_M):
      self.since = time_s
      self.last = (time_s, scc.d_rel, scc.v_rel)
      return True
    return False
