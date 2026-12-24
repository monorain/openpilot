"""Vehicle trial: restart a stopped gasoline Casper by briefly sending "cruise off".

With StopReq=0 the ESC holds the car, but it can ignore the later acceleration request: recorded +0.67 m/s^2 for 0.8 s without any
engine torque, then torque within 0.1 s of a similar request after a touch of the accelerator. On another gasoline Casper
(boglefire's fork of ajouatom/openpilot#520) switching cruise off for about 0.55 s and on again released it, while changing
ACCMode alone, StopReq, comfort bands or a stronger request did not.

openpilot stays engaged. Only the SCC messages are those of a cancelled cruise for off_time, so the car may roll meanwhile.
"""

DT = 0.02                   # SCC messages go out at 50 Hz
STANDSTILL_MS = 0.1
REARM_MS = 1.0              # one attempt per stop
LEAD_STEADY_S = 1.0         # the lead must first be seen standing: a lost target must not count as a departure
LEAD_STEADY_MS = 0.3
LEAD_JUMP_M = 1.0
LEAD_GONE_M = 0.5
WAIT_S = 0.5                # give the ESC this long to follow the acceleration request by itself
RESUME_ACCEL = 0.3          # first request after the pulse, then at most RESUME_JERK
RESUME_JERK = 1.0


class CancelledJerk:
  """What HyundaiJerk sends with cruise off."""
  carrot_cruise = 0
  carrot_cruise_accel = 0.0
  jerk_u = jerk_l = 5.0
  cb_upper = cb_lower = 0.0


class CasperRestart:
  def __init__(self):
    self.reset()

  def reset(self):
    self.used = False
    self.wait = 0.0
    self.off = 0.0
    self.resume_accel = None
    self._forget_lead()

  def _forget_lead(self):
    self.lead_steady = 0.0
    self.lead_last = 0.0
    self.lead_stopped_at = None

  def _lead_departing(self, visible, distance, rel_speed):
    if not visible or distance <= 0 or (self.lead_last > 0 and abs(distance - self.lead_last) > LEAD_JUMP_M):
      self._forget_lead()
    self.lead_last = distance if visible else 0.0
    if self.lead_last <= 0:
      return False
    if self.lead_stopped_at is None:
      self.lead_steady = self.lead_steady + DT if abs(rel_speed) < LEAD_STEADY_MS else 0.0
      if self.lead_steady >= LEAD_STEADY_S:
        self.lead_stopped_at = distance
      return False
    self.lead_stopped_at = min(self.lead_stopped_at, distance)
    return distance - self.lead_stopped_at >= LEAD_GONE_M and rel_speed >= LEAD_STEADY_MS

  def update(self, off_time, engaged, driver, v_ego, stopping, accel, lead):
    """(send cruise off, acceleration to send). driver: any pedal, cruise button or hold. lead: (visible, distance, relative speed)."""
    if off_time <= 0 or not engaged or v_ego > REARM_MS:
      self.reset()
      return False, accel

    departing = self._lead_departing(*lead)
    standstill = v_ego < STANDSTILL_MS
    wanted = departing and standstill and not driver and not stopping and accel > 0
    if driver:
      self.resume_accel = None

    if self.off > 0:
      self.off = self.off - DT if wanted else 0.0
      if self.off > DT / 2:
        return True, 0.0
      self.off = 0.0
      self.resume_accel = RESUME_ACCEL if wanted else None
    elif not self.used:
      self.wait = self.wait + DT if wanted else 0.0
      if self.wait >= WAIT_S:
        self.used = True
        self.off = off_time
        return True, 0.0

    if self.resume_accel is not None:
      if accel <= self.resume_accel:
        self.resume_accel = None
      else:
        accel, self.resume_accel = self.resume_accel, self.resume_accel + RESUME_JERK * DT
    return False, accel
