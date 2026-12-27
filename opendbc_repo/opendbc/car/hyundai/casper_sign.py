"""Speed limit signs read by the gasoline Casper's front camera (LKAS12, camera bus).

Checked against 61 recorded driving minutes (2026-12): the camera keeps a reading for roughly 400 m. The stock navigation
gave no limit for 33 of those minutes and a sign was shown during 14 of them. Two readings were replaced by another value
after 75 and 80 m, so a reading counts only after CONFIRM_M.

The camera also reads signs of the road below or beside the car. Recorded: 60, then 40 only 73 m later while driving
straight on past an exit, with the traffic ahead at 71 km/h. Such a drop is used only when the car left the road it was on.
"""

import math
from collections import deque

from opendbc.car import DT_CTRL

SIGN_MSG = "LKAS12"

CONFIRM_M = 100.0
STALE_FRAMES = 100              # 1 s; the camera sends this at 10 Hz
LIMITS_KPH = range(30, 121, 10)
DROP_KPH = 20                   # a sign this much lower than the last limit is checked before it is used
LEAD_FASTER_KPH = 20            # traffic ahead this much faster than the sign contradicts it

TURN_WINDOW_M = 200.0
TURN_STEP_M = 5.0
TURN_MIN_DEG = 25.0             # recorded turns into another road: 34 and 50 degrees
TURN_REST_DEG = 10.0            # the turn is over where less than this is left of it

RAISE_KPH = 20                  # a navigation limit this much above the sign in use is not believed at once
RAISE_AFTER_SIGN_M = 30.0       # the camera may drop the sign just before the navigation limit arrives
RELEASE_M = 50.0                # recorded: the old limit was sent for 0.5 s after the car had turned off
DRIVEN_BELOW_KPH = 10           # driving this close to the navigation limit, or faster, for DRIVEN_FRAMES confirms it
DRIVEN_FRAMES = 500             # 5 s


class TurnWatch:
  """Did the car turn off with the blinker on within the last TURN_WINDOW_M? A bend has no blinker, a lane change no turn."""
  def __init__(self):
    self.heading = 0.0
    self.distance = None
    self.blinker = False
    self.samples = deque()

  def update(self, total_distance, yaw_rate_deg, blinker):
    if self.distance is not None and total_distance > self.distance:  # a parked car does not turn
      self.heading += yaw_rate_deg * DT_CTRL
    self.distance = total_distance
    self.blinker |= blinker
    if not self.samples or total_distance - self.samples[-1][0] >= TURN_STEP_M:
      self.samples.append((total_distance, self.heading, self.blinker))
      self.blinker = False
      while total_distance - self.samples[0][0] > TURN_WINDOW_M:
        self.samples.popleft()

  def turned(self):
    headings = [heading for _, heading, _ in self.samples]
    return any(blinker for *_, blinker in self.samples) and max(headings) - min(headings) >= TURN_MIN_DEG

  def turned_at(self):
    """Where the turn ended, -inf without one."""
    if not self.turned():
      return -math.inf
    return next(position for position, heading, _ in reversed(self.samples) if abs(heading - self.heading) >= TURN_REST_DEG)


class CasperSignLimit:
  def __init__(self):
    self.speed = 0
    self.since = 0.0
    self.missed = 0
    self.last_sign = (0, 0.0)   # the reading before this one and where it began
    self.last_limit = 0         # last limit in use, from the navigation or a sign
    self.replaces_sign = False
    self.ignored = None         # None = not decided yet for this reading

  def update(self, cp_cam, total_distance, left_road=False, lead_kph=0.0, stock_limit=0):
    values = cp_cam.vl_all[SIGN_MSG]
    speeds = values["CF_Lkas_TsrSpeed_Display_Clu"]
    self.missed = 0 if speeds else self.missed + 1
    if speeds:
      # An extra plate (rain, trucks, hours) makes the limit conditional: ignore it.
      usable = speeds[-1] in LIMITS_KPH and values["CF_Lkas_TsrAddinfo_Display"][-1] == 0
      speed = int(speeds[-1]) if usable else 0
    else:
      speed = self.speed if self.missed <= STALE_FRAMES else 0
    if speed != self.speed:
      if self.speed > 0:
        self.last_sign = (self.speed, self.since)
      last_speed, last_since = self.last_sign
      self.replaces_sign = speed <= last_speed - DROP_KPH and total_distance - last_since < CONFIRM_M
      self.speed, self.since, self.ignored = speed, total_distance, None

    limit = 0
    if self.speed > 0 and total_distance - self.since >= CONFIRM_M:
      if self.ignored is None:
        traffic_disagrees = self.speed <= self.last_limit - DROP_KPH and lead_kph >= self.speed + LEAD_FASTER_KPH
        self.ignored = self.replaces_sign or traffic_disagrees
      if left_road:  # also when the navigation notices it only later
        self.ignored = False
      limit = 0 if self.ignored else self.speed
    self.last_limit = stock_limit or limit or self.last_limit
    return limit


class NaviRaiseCheck:
  """Keep the sign in use when the stock navigation suddenly reports a much higher limit on the same road.

  Recorded (2026-12): a sign and the road markings said 50, the navigation sent 80, the limit of the motorway behind the wall, for
  540 m until the car turned right. In 4 drives a limit rose by 20 km/h or more 10 times, this was the only one with a sign in use.
  The camera then shows the navigation's value as its own reading, so it can not confirm it.
  """
  def __init__(self):
    self.sign = (0, 0.0, 0.0)   # last sign in use without a navigation limit, where its reading began and where it was last in use
    self.left_at = -math.inf    # where the car was last leaving a road or on a ramp: an earlier sign does not count for this road
    self.kept = 0
    self.kept_at = 0.0
    self.echo = 0               # the navigation value in doubt, which the camera repeats
    self.release_from = None
    self.driven_frames = 0

  def update(self, total_distance, reading, reading_since, sign_limit, navi_limit, left_at, v_ego_kph):
    """(sign to keep instead of the navigation limit or 0, sign_limit without the repeated navigation value)."""
    if not self.kept and reading != self.echo:
      self.echo = 0
    if self.echo and reading == self.echo:
      sign_limit = 0
    self.left_at = max(self.left_at, left_at)

    if self.kept:
      self.kept = sign_limit or self.kept
      self.echo = navi_limit or self.echo
      if self.left_at <= self.kept_at and navi_limit > 0:  # a road left before this sign was kept does not end it
        self.release_from = None
      elif self.release_from is None:
        self.release_from = total_distance
      self.driven_frames = self.driven_frames + 1 if 0 < navi_limit <= v_ego_kph + DRIVEN_BELOW_KPH else 0
      if (0 < navi_limit < self.kept + RAISE_KPH or self.driven_frames >= DRIVEN_FRAMES or
          (self.release_from is not None and total_distance - self.release_from >= RELEASE_M)):
        self.kept = 0
    elif navi_limit == 0:
      if sign_limit > 0:
        self.sign = (sign_limit, reading_since, total_distance)
    else:
      sign, since, used_at = self.sign
      if 0 < sign <= navi_limit - RAISE_KPH and total_distance - used_at <= RAISE_AFTER_SIGN_M and since > self.left_at:
        self.kept, self.kept_at, self.echo, self.release_from, self.driven_frames = sign, total_distance, navi_limit, None, 0
      self.sign = (0, 0.0, 0.0)  # decided once, when the navigation limit arrives
    return self.kept, sign_limit
