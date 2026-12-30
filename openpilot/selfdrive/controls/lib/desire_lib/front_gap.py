"""Cars ahead in the lane a change would enter, from the radar's own object list (gasoline Casper).

This car has no side radar, so radarState never holds a car of the next lane and SideState has nothing to check there. The
front radar does list those cars (liveTracks.displayPoints). They can only delay the START of a change: they never start or
cancel one, never replace the OEM blind spot signal and never reach the longitudinal planner. The radar sees nothing beside
or behind this car. Most standing objects beside the path are posts, barriers and signs, so only what was seen driving counts
(a car that has stopped still does; a queue that already stood when it came into view does not).

Coordinates: model x is from the camera and y right-positive, radar dRel is from the bumper and yRel left-positive.
"""
import math
import time

import numpy as np

from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.radar_constants import RADAR_TO_CAMERA

MAX_AGE_S = 0.2
MIN_SEEN = 5  # radar cycles
MAX_DISTANCE_M = 80.0
DRIVING_MPS = 2.5  # over the ground
# Seen at an angle, a post we pass closes slower than we drive and looks like a car of up to 14 km/h.
DRIVING_NEAR_M, DRIVING_NEAR_MPS = 15.0, 4.0
# How far past the line between the lanes the object is. Less is a car in our lane, more is the lane after next or the roadside.
LANE_MIN_M = 0.5
LANE_MAX_M = 3.0
MIN_LINE_PROB = 0.3
HALF_LANE_M = 1.7  # from the path, where that line is not seen

BESIDE_M = 2.5  # its rear is next to our front
CHANGE_S = 2.0  # until it is followed like a car ahead
MIN_GAP_M, GAP_S, MAX_GAP_M = 6.0, 0.3, 12.0
MAX_DECEL = 2.0  # m/s^2, braking left once it is followed

BLOCK_FRAMES = 2
CLEAR_FRAMES = round(0.5 / DT_MDL)


def lane_offset(point, modeldata, left: bool) -> float:
  """Distance of the object past the line between our lane and the one on that side."""
  index = 1 if left else 2
  if modeldata.laneLineProbs[index] >= MIN_LINE_PROB:
    line, half = modeldata.laneLines[index], 0.0
  else:
    line, half = modeldata.position, HALF_LANE_M
  boundary = float(np.interp(point.dRel + RADAR_TO_CAMERA, line.x, line.y))
  offset = -point.yRel - boundary
  return (-offset if left else offset) - half


def too_close(v_ego: float, distance: float, v_rel: float) -> bool:
  """Whether joining the lane behind this car now leaves too little room."""
  if distance <= BESIDE_M:
    return True
  room = distance + v_rel * CHANGE_S - min(max(v_ego * GAP_S, MIN_GAP_M), MAX_GAP_M)
  return room <= 0.0 or (v_rel < 0.0 and v_rel ** 2 / (2.0 * room) > MAX_DECEL)


def listed_objects(sm):
  """The current object list from a SubMaster of liveTracks; None for the cars that do not use it."""
  if sm is None:
    return ()
  sm.update(0)
  if not sm.valid['liveTracks'] or not 0.0 <= time.monotonic() - sm.recv_time['liveTracks'] < MAX_AGE_S:
    return ()
  return sm['liveTracks'].displayPoints


class DrivenObjects:
  """The listed objects that are cars: seen for a while and driving our way at some time since they appeared."""

  def __init__(self) -> None:
    self.driven = {}  # track id -> (cycles seen, was driving)

  def update(self, v_ego: float, points) -> list:
    driven, cars = {}, []
    for point in points:
      if not math.isfinite(point.dRel + point.yRel + point.vRel):
        continue
      seen, before = self.driven.get(point.trackId, (0, False))
      # The radar reuses a slot for a new object and starts to count again.
      driving = DRIVING_MPS if point.dRel >= DRIVING_NEAR_M else DRIVING_NEAR_MPS
      moving = (before and point.trackState >= seen) or (point.trackState >= MIN_SEEN and v_ego + point.vRel >= driving)
      driven[point.trackId] = (point.trackState, moving)
      if moving and v_ego + point.vRel > -1.0 and 0.0 < point.dRel <= MAX_DISTANCE_M:
        cars.append(point)
    self.driven = driven
    return cars


def blocking_car(v_ego: float, cars, modeldata, left: bool):
  """The nearest car that makes a change to that side a bad idea now, or None."""
  found = None
  for point in cars:
    if too_close(v_ego, point.dRel, point.vRel) and LANE_MIN_M <= lane_offset(point, modeldata, left) <= LANE_MAX_M:
      if found is None or point.dRel < found.dRel:
        found = point
  return found


class FrontGap:
  """One side's answer, steady against single radar frames."""

  def __init__(self) -> None:
    self.seen = 0
    self.clear = CLEAR_FRAMES
    self.blocked = False

  def update(self, found: bool) -> bool:
    self.seen = self.seen + 1 if found else 0
    self.clear = 0 if found else self.clear + 1
    if self.seen >= BLOCK_FRAMES:
      self.blocked = True
    elif self.clear >= CLEAR_FRAMES:
      self.blocked = False
    return self.blocked
