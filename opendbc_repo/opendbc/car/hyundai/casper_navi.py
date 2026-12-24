"""Camera previews from the gasoline Casper's stock navigation (classic CAN).

0x40C carries the same profile fields as the CAN FD 0x4BE message: a camera kind and limit with the distance to it,
sent once (three repeats) up to about 2 km ahead. 0x40A describes the road ahead; an entry at offset 0 means the
navigation started a new road ahead (a turn or a new route) and sends every preview again.

Checked against 71 driving segments (50 km, 2026-12): warnings with a matching preview ended within about 25 m of its
position. Mobile zones (kind 3) never raised a warning of their own, so they need this preview.

The road entries keep coming about 2 km ahead while the car stays on its road and start again at offset 0 when it turns off or
takes an exit. Their road type sits where the CAN FD 0x4B9 has it; 5 was seen on the recorded ramps only.
The limit in the entry matched the Navi_HU limit on that road in 99.5% of 8467 samples.
"""

from opendbc.car.hyundai.navi_speedcam import KIND_MOBILE_ZONE, decode_camera_profile

NAVI_SEGMENT_MSG = "NAVI_SEGMENT_40A"
NAVI_PREVIEW_MSG = "NAVI_PREVIEW_40C"

PROFILE_TYPE_ALERT = 16
REPEAT_FRAMES = 30       # the three copies arrive within 0.1 s; the next message comes about 0.5 s later
MERGE_M = 30.0           # position difference between two reports of the same camera
HOLD_BEHIND_M = 30.0     # keep a camera until the car is safely past it
ROAD_TYPE_MOTORWAY = 2
ROAD_TYPE_RAMP = 5
MERGE_AHEAD_M = 1000.0
MERGE_HOLD_M = 100.0     # Navi_HU may change to the motorway limit a little later than this position
LEFT_ROAD_M = 300.0      # recorded: a sign on the new road was confirmed 90-100 m after the road started again
WARNING_LEAD_M_PER_KPH = 9.0  # a warning starts 7-8 m per km/h of the limit before its camera


class CasperNaviPreview:
  def __init__(self):
    self.cameras = []
    self.frame = 0
    self.last_seen = {}
    self.warning_speed = 0
    self.warning_matched = False
    self.roads = []          # (position where it begins, road type, limit)
    self.previous_road = None
    self.restarted_at = None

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
      if offset == 0:
        self.cameras = []
        self.roads = []
        self.previous_road = None
        self.restarted_at = total_distance
      self.roads.append((total_distance + offset, int(road_type), int(limit)))
    while len(self.roads) > 1 and self.roads[1][0] <= total_distance:
      self.previous_road = self.roads.pop(0)

    self.cameras = [c for c in self.cameras if c["target"] > total_distance - HOLD_BEHIND_M]
    preview = cp.vl_all[NAVI_PREVIEW_MSG]
    for key in zip(preview["PROLONG_VALUE"], preview["PROLONG_OFFSET"], preview["PROLONG_CYCLIC_COUNTER"],
                   preview["PROLONG_PATH_INDEX"], preview["PROLONG_PROFILE_TYPE"], strict=True):
      if not self._is_repeat(NAVI_PREVIEW_MSG, key):
        self._add(*(int(v) for v in key), total_distance)

  def _add(self, value, offset, _counter, path_index, profile_type, total_distance):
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

  def left_road(self, total_distance):
    """The car just turned off its road or is on a ramp. Unknown (nothing received yet) counts as staying on the road."""
    restarted = self.restarted_at is not None and total_distance - self.restarted_at <= LEFT_ROAD_M
    on_ramp = bool(self.roads) and self.roads[0][0] <= total_distance and self.roads[0][1] == ROAD_TYPE_RAMP
    return restarted or on_ramp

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

  def mobile_zone(self, total_distance, lead_m_per_kph):
    """(limit, distance) of the mobile zone to slow down for now, or (0, 0). Lowest limit first, then the nearest."""
    active = [(c["speed"], max(1.0, c["target"] - total_distance)) for c in self.cameras
              if c["kind"] == KIND_MOBILE_ZONE and
              -HOLD_BEHIND_M < c["target"] - total_distance <= c["speed"] * lead_m_per_kph]
    return min(active, default=(0, 0.0))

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
