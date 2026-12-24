"""Use the motorway limit as soon as the car has merged, instead of when the navigation map ends the ramp.

Recorded (gasoline Casper, 2026-12): the car merged at 13:26, the map kept the ramp's 30 km/h until 14:01. On another ramp
the driver changed lanes with a motorway 350 m ahead and then left for an ordinary road, the car ahead at 10-15 km/h. A lane
change alone therefore proves nothing: the traffic ahead must also be clearly faster than the ramp allows.
"""

from openpilot.cereal import log

LaneChangeState = log.LaneChangeState

LEAD_FASTER_KPH = 20
LEAD_FRAMES = 20        # 1 s at 20 Hz
DECIDE_FRAMES = 100     # the lead must be fast within 5 s of the finished lane change


class RampMerge:
  def __init__(self):
    self.reset()

  def reset(self):
    self.ramp_kph = 0
    self.finishing = False
    self.decide_frames = 0
    self.lead_frames = 0
    self.merged = False

  def update(self, motorway_kph, limit_kph, lane_change_state, lead_kph):
    """Motorway limit once merged, else 0 (use what the navigation reports).

    motorway_kph: limit of the motorway this ramp leads to, -1 on a motorway, 0 on any other road.
    """
    # A new route or another limit from the navigation always ends it. Left for a road without a limit: back to the ramp's.
    if self.merged and motorway_kph == 0 and limit_kph == 0:
      ramp_kph = self.ramp_kph
      self.reset()
      return ramp_kph
    if motorway_kph <= 0 or (self.ramp_kph > 0 and limit_kph not in (0, self.ramp_kph)):
      self.reset()
    if motorway_kph <= 0 or motorway_kph <= limit_kph:
      return 0
    self.ramp_kph = limit_kph or self.ramp_kph
    if self.ramp_kph <= 0:
      return 0

    self.lead_frames = self.lead_frames + 1 if lead_kph >= self.ramp_kph + LEAD_FASTER_KPH else 0
    self.decide_frames = max(0, self.decide_frames - 1)
    changing = lane_change_state in (LaneChangeState.laneChangeStarting, LaneChangeState.laneChangeFinishing)
    if self.finishing and not changing:
      self.decide_frames = DECIDE_FRAMES
    self.finishing = lane_change_state == LaneChangeState.laneChangeFinishing
    self.merged |= self.decide_frames > 0 and self.lead_frames >= LEAD_FRAMES
    return motorway_kph if self.merged else 0
