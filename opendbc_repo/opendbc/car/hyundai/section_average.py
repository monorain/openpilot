"""Always-on flexible section-camera average-speed allowance for stock-navigation CAN.

Inside a speed-camera section, the running average target is the safety-factored limit
(section_speed * safety_factor in cluster units, converted to vEgo units via vCluRatio).
Time banked below that target (e.g. in congestion or behind slower traffic):

  bank = (allowed_distance - actual_distance) / target_speed_ms

is spent automatically up to the driver's cruise set speed once traffic clears, while
spot deceleration for start, intermediate, and end cameras stays intact. Because
actual_distance <= allowed_distance is preserved throughout the section, the running
average never exceeds the safety-factored target regardless of the remaining length.
"""

SECTION_END_DEBOUNCE_S = 3.0
SPEND_HORIZON_M = 1000.0
MIN_HORIZON_M = 250.0
MIN_BANK_S = 0.2
MAX_ALLOWANCE_KPH = 250.0
DISTANCE_SCALE = 1.015  # retained for external callers/tests


# Below this limit (km/h) a camera offset adds at most 10% of the limit.
CAMERA_OFFSET_FULL_LIMIT_KPH = 50.0
CAMERA_OFFSET_LOW_LIMIT_RATIO = 0.1


def camera_offset_target_kph(limit_kph, offset_kph):
  """Camera target speed for a limit and AutoNaviSpeedLimitOffset (0 or more)."""
  if limit_kph < CAMERA_OFFSET_FULL_LIMIT_KPH:
    offset_kph = min(offset_kph, limit_kph * CAMERA_OFFSET_LOW_LIMIT_RATIO)
  return limit_kph + offset_kph


def camera_offset_limit_kph(target_kph, offset_kph):
  """Highest limit whose camera target does not exceed target_kph (inverse of camera_offset_target_kph)."""
  limit_kph = target_kph - offset_kph
  if limit_kph >= CAMERA_OFFSET_FULL_LIMIT_KPH:
    return limit_kph
  # The target jumps at 50 km/h when the offset is above 5, so stay just below it there.
  return min(max(limit_kph, target_kph / (1 + CAMERA_OFFSET_LOW_LIMIT_RATIO)), CAMERA_OFFSET_FULL_LIMIT_KPH - 0.01)


class SectionAverage:
  def __init__(self):
    self.reset()

  def reset(self):
    self.active = False
    self.unlocked = False
    self.section_key = None
    self.limit_kph = 0.0
    self.start_time = 0.0
    self.start_distance = 0.0
    self.last_time = 0.0
    self.last_distance = 0.0
    self.allowed_distance = 0.0
    self.actual_distance = 0.0
    self.inactive_since = None

  def update(self, section_active, limit_kph, now, total_distance, *, section_key=None, auto_unlock=True):
    if section_active and limit_kph > 0:
      self.inactive_since = None
      key = section_key if section_key is not None else limit_kph
      if not self.active or key != self.section_key:
        self.reset()
        self.active = True
        self.section_key = key
        self.limit_kph = float(limit_kph)
        self.start_time = now
        self.start_distance = total_distance
        self.last_time = now
        self.last_distance = total_distance
        self.allowed_distance = 0.0
        self.actual_distance = 0.0
      else:
        dt = max(0.0, now - self.last_time)
        dd = max(0.0, total_distance - self.last_distance)
        self.limit_kph = float(limit_kph)
        self.allowed_distance += self._limit_ms() * dt
        self.actual_distance += dd
        self.last_time = now
        self.last_distance = total_distance
      if auto_unlock:
        self.unlocked = True
    elif self.active:
      # 0x4B4 can drop for a frame; a real section end or exit lasts longer.
      if self.inactive_since is None:
        self.inactive_since = now
      elif now - self.inactive_since >= SECTION_END_DEBOUNCE_S:
        self.reset()

  def unlock(self):
    if self.active:
      self.unlocked = True

  def lock(self):
    self.unlocked = False

  def _limit_ms(self):
    return max(1.0, self.limit_kph / 3.6)

  def bank_seconds(self, now, total_distance):
    if not self.active:
      return 0.0
    v_ms = self._limit_ms()
    dt = max(0.0, now - self.last_time)
    dd = max(0.0, total_distance - self.last_distance)
    allowed = self.allowed_distance + v_ms * dt
    actual = self.actual_distance + dd
    return (allowed - actual) / v_ms

  def allowance_kph(self, now, total_distance, *, remaining_distance=None):
    """Target vEgo speed (km/h) that spends banked time over horizon; 0 when locked or without bank."""
    if not self.unlocked:
      return 0.0
    bank = self.bank_seconds(now, total_distance)
    if bank <= MIN_BANK_S:
      return 0.0
    horizon_m = SPEND_HORIZON_M
    if remaining_distance is not None and remaining_distance > 0.0:
      horizon_m = min(SPEND_HORIZON_M, max(MIN_HORIZON_M, float(remaining_distance)))
    remaining_time = horizon_m / self._limit_ms() - bank
    if remaining_time <= horizon_m / (MAX_ALLOWANCE_KPH / 3.6):
      return MAX_ALLOWANCE_KPH
    return min(MAX_ALLOWANCE_KPH, horizon_m / remaining_time * 3.6)
