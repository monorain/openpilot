"""Extra distance behind a lead that stops, without a longer gap while driving."""

import math

import numpy as np


MAX_EXTRA = 3.0  # metres
LEAD_SPEED_FULL = 5.0 / 3.6  # the whole extra at or below this lead speed
LEAD_SPEED_NONE = 15.0 / 3.6  # nothing at or above it
OPENING_START = 0.2  # m/s of measured relative speed, above the radar's standstill noise
OPENING_END = 0.6
RISE_TIME = 2.0  # seconds from nothing to the whole extra
FALL_TIME = 0.5


def clamp_extra(value):
  return min(MAX_EXTRA, max(0.0, value)) if math.isfinite(value) else 0.0


class StandstillGap:
  """Place a stopping lead nearer for the planner, as a larger StopDistanceCarrot would do at every speed."""

  def __init__(self):
    self.strength = [0.0, 0.0]

  def margins(self, *, extra, enabled, dt, leads, lead_speeds):
    """Metres to keep in addition, one row per horizon node and one column per lead.

    The predicted lead speed decides how much applies, so a braking lead is
    answered before it stands. A lead that pulls away ends it: the extra must
    never delay a launch.
    """
    extra = clamp_extra(extra)
    margins = np.zeros((len(lead_speeds[0]), len(leads)))
    for i, (lead, speeds) in enumerate(zip(leads, lead_speeds, strict=True)):
      if extra <= 0.0 or not lead.status or not math.isfinite(lead.vRel) or not np.all(np.isfinite(speeds)):
        self.strength[i] = 0.0
        continue
      target = np.clip((OPENING_END - lead.vRel) / (OPENING_END - OPENING_START), 0.0, 1.0) if enabled else 0.0
      self.strength[i] = float(np.clip(target, self.strength[i] - dt / FALL_TIME, self.strength[i] + dt / RISE_TIME))
      weight = np.clip((LEAD_SPEED_NONE - speeds) / (LEAD_SPEED_NONE - LEAD_SPEED_FULL), 0.0, 1.0)
      margins[:, i] = extra * self.strength[i] * weight
    return margins
