"""Camera previews from the gasoline Casper's stock navigation (classic CAN).

0x40C carries the same profile fields as the CAN FD 0x4BE message: a camera kind and limit with the distance to it,
sent once (three repeats) up to about 2 km ahead. 0x40A describes the road ahead; an entry at offset 0 means the
navigation started a new road ahead (a turn or a new route) and sends every preview again.

Checked against 71 driving segments (50 km, 2026-12): warnings with a matching preview ended within about 25 m of its
position. Mobile zones (kind 3) never raised a warning of their own, so they need this preview.

The road entries keep coming about 2 km ahead while the car stays on its road and start again at offset 0 when it turns off or
takes an exit. Their road type sits where the CAN FD 0x4B9 has it; 5 was seen on the recorded ramps only.
The limit in the entry matched the Navi_HU limit on that road in 99.5% of 8467 samples.

0x40B lists the curvature of the road ahead about every 10 m, up to 2 km, with the fields of the CAN FD 0x4BA message. Over 57 km
all 20 curves below 250 m radius driven faster than 30 km/h were listed, their tightest point mostly within 30 m, but with too
large a radius: the driven one was 0.73 of it in all 52 curves below 300 m (median), 0.86 in the 14 driven at 60 km/h or more.

0x40C also announces speed bumps, as value 6. In 83 minutes 83 announcements came, all on roads of type 1 or 4 without a limit. In 8
of the 18 passed at 10 km/h or more the car shook clearly, 6-23 m before the announced position (median 12); random places 19%.
With two more drives 26 of 29 clear shakes peaked 20 m before to 5 m after it, so the target speed is held over that whole stretch.

Value 8 in 0x40C is a toll gate, announced up to 2 km ahead. In the four passed on the recorded drives the car was under the roof 15-50 m
before the announced position.

When the navigation cannot place the car on a road it sends an entry at offset 0 with road type 0 and ends a running camera warning
0.1 s later. Recorded once in a section enforcement, in a tunnel 1.5 km after its first camera: the road came back 3.1 km later, at the
exit. The other way through that tunnel the warning lasted for all 4.5 km between the two cameras.
"""

import math

from opendbc.car.hyundai.navi_speedcam import KIND_MOBILE_ZONE, decode_camera_profile

NAVI_SEGMENT_MSG = "NAVI_SEGMENT_40A"
NAVI_PREVIEW_MSG = "NAVI_PREVIEW_40C"
NAVI_CURVE_MSG = "NAVI_CURVE_40B"

PROFILE_TYPE_CURVATURE = 1
PROFILE_TYPE_ALERT = 16
ALERT_BUMP = 6
ALERT_TOLLGATE = 8
REPEAT_FRAMES = 30       # the three copies arrive within 0.1 s; the next message comes about 0.5 s later
MERGE_M = 30.0           # position difference between two reports of the same camera
HOLD_BEHIND_M = 30.0     # keep a camera until the car is safely past it
ROAD_TYPE_MOTORWAY = 2
ROAD_TYPE_RAMP = 5
MERGE_AHEAD_M = 1000.0
MERGE_CURVE_RADIUS_M = 200.0     # recorded merges: above 600 m over the last 250 m of the ramp
MERGE_HOLD_M = 100.0     # Navi_HU may change to the motorway limit a little later than this position
LEFT_ROAD_M = 300.0      # recorded: a sign on the new road was confirmed 90-100 m after the road started again
CURVE_RADIUS_SCALE = 0.9         # driven / reported radius in curves driven fast enough to slow for
CURVE_POINT_M = 4.0              # a report this close to an earlier one replaces it
CURVE_MIN_SPAN_M = 10.0
CURVE_MIN_NOTICE_M = 50.0        # recorded: a curve that appeared right at the car was not on the road driven
CURVE_LOOKAHEAD_M = 800.0
CURVE_CHOOSE_FRAMES = 5
BUMP_EARLY_M = 20.0              # the bump comes up to this much before its announced position
BUMP_PAST_M = 7.0                # both axles are past it here, also when it comes late. AutoNaviSpeedBumpEndDistance (2 m) ends the hold earlier
BUMP_ZONE_M = BUMP_EARLY_M + BUMP_PAST_M
BUMP_MERGE_M = 10.0              # recorded: the closest two bumps were 27 m apart
TOLLGATE_EARLY_M = 60.0          # the gate comes up to this much before its announced position
BUMP_LOOKAHEAD_M = 300.0         # enough to slow from 85 to 28 km/h at 1 m/s^2
WARNING_LEAD_M_PER_KPH = 9.0  # a warning starts 7-8 m per km/h of the limit before its camera
ROAD_TYPE_NONE = 0
SECTION_LOST_FRAMES = 100     # the road is lost up to this long before the warning ends (recorded: 0.1 s)
SECTION_HOLD_M = 10000.0      # give up when the road does not come back


class CasperNaviPreview:
  def __init__(self):
    self.cameras = []
    self.bumps = []          # announced positions
    self.tollgates = []      # announced positions
    self.frame = 0
    self.last_seen = {}
    self.warning_speed = 0
    self.warning_matched = False
    self.roads = []          # (position where it begins, road type, limit)
    self.previous_road = None
    self.restarted_at = None
    self.curves = {}         # start position: (end position, curvature or None on a straight, usable)
    self.previous_curves = {}
    self.curve_choice = None
    self.curve_frame = 0
    self.road_lost_frame = None  # when the navigation lost the road; None while it knows one
    self.section_warning = None  # (limit, position where the current warning began)
    self.section_hold = None     # (limit, position where the warning was lost)

  def _is_repeat(self, message, key):
    last_key, last_frame = self.last_seen.get(message, (None, 0))
    if key == last_key and self.frame - last_frame <= REPEAT_FRAMES:
      return True
    self.last_seen[message] = (key, self.frame)
    return False

  def update(self, cp, total_distance):
    self.frame += 1
    segment = cp.vl_all[NAVI_SEGMENT_MSG]
    for offset, counter, road_type, limit in zip(segment["SEGMENT_OFFSET"], segment["SEGMENT_CYCLIC_COUNTER"], segment["SEGMENT_FOW"],
                                                 segment["SEGMENT_SPEED_LIMIT"], strict=True):
      # A late copy must not clear the previews that already followed the first one.
      if self._is_repeat(NAVI_SEGMENT_MSG, (offset, counter)):
        continue
      if road_type != ROAD_TYPE_NONE:
        self.road_lost_frame = None
      elif offset == 0 and self.road_lost_frame is None:
        self.road_lost_frame = self.frame
      if offset == 0:
        self.cameras = []
        self.bumps = []
        self.tollgates = []
        self.previous_curves = self.curves or self.previous_curves
        self.curves = {}
        self.roads = []
        self.previous_road = None
        self.restarted_at = total_distance
      self.roads.append((total_distance + offset, int(road_type), int(limit)))
    while len(self.roads) > 1 and self.roads[1][0] <= total_distance:
      self.previous_road = self.roads.pop(0)

    self.cameras = [c for c in self.cameras if c["target"] > total_distance - HOLD_BEHIND_M]
    self.bumps = [position for position in self.bumps if position + BUMP_PAST_M > total_distance]
    self.tollgates = [position for position in self.tollgates if position > total_distance]
    preview = cp.vl_all[NAVI_PREVIEW_MSG]
    for key in zip(preview["PROLONG_VALUE"], preview["PROLONG_OFFSET"], preview["PROLONG_CYCLIC_COUNTER"],
                   preview["PROLONG_PATH_INDEX"], preview["PROLONG_PROFILE_TYPE"], strict=True):
      if not self._is_repeat(NAVI_PREVIEW_MSG, key):
        self._add(*(int(v) for v in key), total_distance)

  def update_curves(self, cp, total_distance, decode_curvature):
    """After update(), which starts a new list when the path restarts."""
    message = cp.vl_all[NAVI_CURVE_MSG]
    for offset, distance, value, counter, path_index, profile_type in zip(
      message["PROSHORT_OFFSET"], message["PROSHORT_DISTANCE"], message["PROSHORT_VALUE_0"], message["PROSHORT_CYCLIC_COUNTER"],
      message["PROSHORT_PATH_INDEX"], message["PROSHORT_PROFILE_TYPE"], strict=True):
      if (profile_type != PROFILE_TYPE_CURVATURE or path_index != 0 or offset >= 8191 or
          self._is_repeat(NAVI_CURVE_MSG, (offset, distance, value, counter))):
        continue
      curvature = decode_curvature(value)
      start = total_distance + offset
      span = max(CURVE_MIN_SPAN_M, distance * 2.0 if distance < 1023 else 0.0)
      same = [p for p in self.curves if abs(p - start) < CURVE_POINT_M]
      # The restarted path lists the curve the car is already in again: keep the notice given before.
      noticed = (offset >= CURVE_MIN_NOTICE_M or any(self.curves[p][2] for p in same) or
                 any(usable and known is not None and curvature is not None and known * curvature > 0 and
                     p - CURVE_MIN_SPAN_M <= start <= end + CURVE_MIN_SPAN_M
                     for p, (end, known, usable) in self.previous_curves.items()))
      for p in same:
        del self.curves[p]
      self.curves[start] = (start + span, curvature / CURVE_RADIUS_SCALE if curvature is not None else None, noticed)
    if self.frame % 100 == 0:
      self.curves = {p: c for p, c in self.curves.items() if c[0] > total_distance}
      self.previous_curves = {p: c for p, c in self.previous_curves.items() if c[0] > total_distance}

  def curve(self, total_distance, target_speed, decel, end_time):
    """(distance, curvature) of the curve that asks for the lowest speed now, or None.

    target_speed(curvature) in m/s; decel in m/s^2; slowing ends end_time seconds before the curve."""
    self.curve_frame += 1
    if self.curve_frame % CURVE_CHOOSE_FRAMES == 1:
      best = None
      for start, (end, curvature, usable) in self.curves.items():
        if not usable or curvature is None or end <= total_distance or start - total_distance > CURVE_LOOKAHEAD_M:
          continue
        target = target_speed(curvature)
        allowed = target ** 2 + 2 * decel * max(0.0, start - total_distance - target * end_time)
        if best is None or allowed < best[0]:
          best = (allowed, start, end, curvature)
      self.curve_choice = best
    if self.curve_choice is None or self.curve_choice[2] <= total_distance:
      return None
    return max(0.0, self.curve_choice[1] - total_distance), self.curve_choice[3]

  def _add(self, value, offset, _counter, path_index, profile_type, total_distance):
    if (value, profile_type, path_index) == (ALERT_BUMP, PROFILE_TYPE_ALERT, 0):
      position = total_distance + offset
      self.bumps = [p for p in self.bumps if abs(p - position) >= BUMP_MERGE_M] + [position]
      return
    if (value, profile_type, path_index) == (ALERT_TOLLGATE, PROFILE_TYPE_ALERT, 0):
      position = total_distance + offset
      self.tollgates = [p for p in self.tollgates if abs(p - position) >= MERGE_M] + [position]
      return
    decoded = decode_camera_profile(value, offset) if profile_type == PROFILE_TYPE_ALERT and path_index == 0 else None
    if decoded is None:
      return
    kind, speed, _ = decoded
    target = total_distance + offset
    for camera in self.cameras:
      if (camera["kind"], camera["speed"]) == (kind, speed) and abs(camera["target"] - target) < MERGE_M:
        camera["target"] = target
        return
    self.cameras.append({"kind": kind, "speed": speed, "target": target})

  def held_section_limit(self, warning_speed, total_distance, speed_up):
    """Limit of a section enforcement whose warning ended only because the navigation lost the road, else 0.

    A warning that goes on well past its first camera is a section. The limit is held until the navigation knows the road again or warns
    again, the driver asks for more speed (speed_up) or SECTION_HOLD_M is over. Call once per frame, after update()."""
    if warning_speed > 0:
      if self.section_warning is None or self.section_warning[0] != warning_speed:
        self.section_warning = (warning_speed, total_distance)
      self.section_hold = None
      return 0
    if self.section_warning is not None:
      limit, start = self.section_warning
      self.section_warning = None
      if (self.road_lost_frame is not None and self.frame - self.road_lost_frame <= SECTION_LOST_FRAMES and
          total_distance - start > limit * WARNING_LEAD_M_PER_KPH):
        self.section_hold = (limit, total_distance)
    if self.section_hold is not None and (self.road_lost_frame is None or speed_up or
                                          total_distance - self.section_hold[1] > SECTION_HOLD_M):
      self.section_hold = None
    return 0 if self.section_hold is None else self.section_hold[0]

  def left_road(self, total_distance):
    """The car just turned off its road or is on a ramp. Unknown (nothing received yet) counts as staying on the road."""
    restarted = self.restarted_at is not None and total_distance - self.restarted_at <= LEFT_ROAD_M
    on_ramp = bool(self.roads) and self.roads[0][0] <= total_distance and self.roads[0][1] == ROAD_TYPE_RAMP
    return restarted or on_ramp

  def left_road_at(self, total_distance):
    """Where the car last turned off its road; on a ramp, here. The road it is on now begins after that."""
    if self.roads and self.roads[0][0] <= total_distance and self.roads[0][1] == ROAD_TYPE_RAMP:
      return total_distance
    return -math.inf if self.restarted_at is None else self.restarted_at

  def merge_speed(self, total_distance):
    """On a ramp: the higher limit of the motorway it leads to within MERGE_AHEAD_M. On a motorway -1, else 0."""
    if not self.roads or self.roads[0][0] > total_distance:
      return 0
    ramp = self.roads[0]
    if ramp[1] == ROAD_TYPE_MOTORWAY and self.previous_road is not None and total_distance - ramp[0] <= MERGE_HOLD_M:
      ramp = self.previous_road
    if ramp[1] == ROAD_TYPE_MOTORWAY:
      return -1
    if ramp[1] != ROAD_TYPE_RAMP or ramp[2] == 0:
      return 0
    position, road_type, limit = next((road for road in self.roads if road[1] != ROAD_TYPE_RAMP), (0, 0, 0))
    return limit if road_type == ROAD_TYPE_MOTORWAY and position - total_distance <= MERGE_AHEAD_M and limit > ramp[2] else 0

  def merge_distance(self, total_distance):
    """Distance to the motorway of merge_speed(). 0 without one, while a tight curve is left on the ramp or no curves are known."""
    if self.merge_speed(total_distance) <= 0 or not self.curves:
      return 0.0
    motorway = next(position for position, road_type, _ in self.roads if road_type == ROAD_TYPE_MOTORWAY)
    if any(curvature is not None and abs(curvature) * MERGE_CURVE_RADIUS_M > 1 and end > total_distance and start < motorway
           for start, (end, curvature, _) in self.curves.items()):
      return 0.0
    return max(1.0, motorway - total_distance)

  def mobile_zone(self, total_distance, lead_m_per_kph):
    """(limit, distance) of the mobile zone to slow down for now, or (0, 0). Lowest limit first, then the nearest."""
    active = [(c["speed"], max(1.0, c["target"] - total_distance)) for c in self.cameras
              if c["kind"] == KIND_MOBILE_ZONE and
              -HOLD_BEHIND_M < c["target"] - total_distance <= c["speed"] * lead_m_per_kph]
    return min(active, default=(0, 0.0))

  def bump_distance(self, total_distance):
    """Distance to where the next speed bump is surely passed, or 0. It may already come BUMP_ZONE_M before that.
    A bump listed on a motorway belongs to another road."""
    ahead = [p + BUMP_PAST_M - total_distance for p in self.bumps if self._road_type(p) != ROAD_TYPE_MOTORWAY]
    return min((distance for distance in ahead if 0 < distance <= BUMP_LOOKAHEAD_M), default=0.0)

  def tollgate_distance(self, total_distance):
    """Distance to where the next toll gate may first come, at least 1 until it is surely passed; 0 without one."""
    return max(1.0, min(self.tollgates) - TOLLGATE_EARLY_M - total_distance) if self.tollgates else 0.0

  def _road_type(self, position):
    return next((road_type for start, road_type, _ in reversed(self.roads) if start <= position), None)

  def warning_target(self, warning_speed, total_distance, estimate_left):
    """Position of the camera behind the current stock warning, once per warning; None keeps the estimated distance."""
    if warning_speed != self.warning_speed:
      self.warning_speed = warning_speed
      self.warning_matched = False
    # A match after the estimate ran out would lift a cap that is already holding.
    if warning_speed <= 0 or self.warning_matched or not estimate_left:
      return None
    ahead = [c["target"] for c in self.cameras if c["kind"] != KIND_MOBILE_ZONE and c["speed"] == warning_speed and
             0 < c["target"] - total_distance <= warning_speed * WARNING_LEAD_M_PER_KPH]
    if not ahead:
      return None
    self.warning_matched = True
    return min(ahead)
