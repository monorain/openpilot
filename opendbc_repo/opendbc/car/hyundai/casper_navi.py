"""Camera previews from the gasoline Casper's stock navigation (classic CAN).

0x40C carries the same profile fields as the CAN FD 0x4BE message: a camera kind and limit with the distance to it,
sent once (three repeats) up to about 2 km ahead. 0x40A describes the road ahead; an entry at offset 0 means the
navigation started a new road ahead (a turn or a new route) and sends every preview again.

Checked against 71 driving segments (50 km, 2026-12): warnings with a matching preview ended within about 25 m of its
position. Mobile zones (kind 3) never raised a warning of their own, so they need this preview.
"""

from opendbc.car.hyundai.navi_speedcam import KIND_MOBILE_ZONE, decode_camera_profile

NAVI_SEGMENT_MSG = "NAVI_SEGMENT_40A"
NAVI_PREVIEW_MSG = "NAVI_PREVIEW_40C"

PROFILE_TYPE_ALERT = 16
REPEAT_FRAMES = 30       # the three copies arrive within 0.1 s; the next message comes about 0.5 s later
MERGE_M = 30.0           # position difference between two reports of the same camera
HOLD_BEHIND_M = 30.0     # keep a camera until the car is safely past it
WARNING_LEAD_M_PER_KPH = 9.0  # a warning starts 7-8 m per km/h of the limit before its camera


class CasperNaviPreview:
  def __init__(self):
    self.cameras = []
    self.frame = 0
    self.last_seen = {}
    self.warning_speed = 0
    self.warning_matched = False

  def _is_repeat(self, message, key):
    last_key, last_frame = self.last_seen.get(message, (None, 0))
    if key == last_key and self.frame - last_frame <= REPEAT_FRAMES:
      return True
    self.last_seen[message] = (key, self.frame)
    return False

  def update(self, cp, total_distance):
    self.frame += 1
    segment = cp.vl_all[NAVI_SEGMENT_MSG]
    for key in zip(segment["SEGMENT_OFFSET"], segment["SEGMENT_CYCLIC_COUNTER"], strict=True):
      # A late copy must not clear the previews that already followed the first one.
      if not self._is_repeat(NAVI_SEGMENT_MSG, key) and key[0] == 0:
        self.cameras = []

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
