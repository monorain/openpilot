"""Vehicle trial: restart a stopped gasoline Casper that ignores the acceleration request.

With StopReq=0 the ESC holds the car, but it can ignore the later acceleration request: recorded +0.67 m/s^2 for 0.8 s without any
engine torque, then torque within 0.1 s of a similar request after a touch of the accelerator. On another gasoline Casper
(boglefire's fork of ajouatom/openpilot#520) switching cruise off for about 0.55 s and on again released it, while changing
ACCMode alone, StopReq, comfort bands or a stronger request did not.

CRUISE_OFF: the SCC messages are those of a cancelled cruise for the pulse, so the car may roll meanwhile.
STOP_REQ: cruise stays on. StopReq=1 with the deceleration that held the stop, then StopReq=0 with the acceleration request. Recorded
once on this car after a 24 s stop: +0.8 m/s^2 ignored for 0.7 s, then 0.10 s of StopReq=1, engine response within 0.1 s, brakes
released 1.1 s after the pulse. StopReq=1 for 1-2 s released the brakes by itself, hence the short pulse.

openpilot stays engaged in both.
"""

OFF = 0
CRUISE_OFF = 1
STOP_REQ = 2

DT = 0.02                   # SCC messages go out at 50 Hz
STANDSTILL_MS = 0.1
MOVING_MS = 1.0
REARM_MS = 0.3              # one attempt per stop. Recorded: 0.8 m/s, then the next stop, whose request was ignored without an attempt
LEAD_STEADY_S = 1.0         # the lead must first be seen standing: a lost target must not count as a departure
LEAD_STEADY_MS = 0.3
LEAD_JUMP_M = 1.0
LEAD_SAME_M = 2.0           # a target this much farther is the same car (less than a car length); most jumps while standing are 1-2 m
LEAD_GONE_M = 0.3
# How long the ESC may follow the acceleration request by itself. Recorded: ignored every time, so STOP_REQ does not wait. CRUISE_OFF ends
# when the request pauses, and a new request does so within 0.06 s: starting at once would waste the only attempt.
WAIT_S = {CRUISE_OFF: 0.2, STOP_REQ: 0.0}
PAUSE_S = 0.2               # the planner drops a new request for about 0.06 s at a time; that does not start the wait again
RESUME_ACCEL = 0.3          # first request after the pulse, then at most RESUME_JERK
RESUME_JERK = 1.0
HOLD_ACCEL = -0.5            # with StopReq=1 when no deceleration has held this stop yet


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
    self.resume_accel = None
    self._next_stop()

  def _next_stop(self):
    self.used = False
    self.wait = 0.0
    self.pause = 0.0
    self.off = 0.0
    self.pulse = OFF
    self.hold_accel = HOLD_ACCEL
    self._forget_lead()

  def _forget_lead(self):
    self.lead_steady = 0.0
    self.lead_last = 0.0
    self.lead_stopped_at = None

  def _lead_departing(self, visible, distance, rel_speed):
    # A target much farther away may only have become visible because the standing one was lost. A little farther (recorded: radar to
    # camera, 3.0 to 4.2 m, 0.4 s before the car left) is the same car, so where it stood moves along. A nearer one (recorded: camera to
    # radar, 6.4 to 4.3 m) leaves the known standstill position valid: it still has to be beyond that and moving away.
    jump = distance - self.lead_last if self.lead_last > 0 else 0.0
    if not visible or distance <= 0 or jump > LEAD_SAME_M:
      self._forget_lead()
    elif jump > LEAD_JUMP_M and self.lead_stopped_at is not None:
      self.lead_stopped_at += jump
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

  def _pulse(self):
    return self.pulse, self.hold_accel if self.pulse == STOP_REQ else 0.0

  def update(self, method, pulse_time, engaged, driver, v_ego, stopping, accel, lead):
    """(OFF, CRUISE_OFF or STOP_REQ to send now, acceleration to send). driver: any pedal, cruise button or hold. lead: (visible, distance, relative speed)."""
    if method not in (CRUISE_OFF, STOP_REQ) or pulse_time <= 0 or not engaged or v_ego > MOVING_MS:
      self.reset()
      return OFF, accel
    if v_ego > REARM_MS:
      self._next_stop()  # the acceleration after the pulse keeps rising

    if stopping and accel < 0:
      self.hold_accel = accel

    departing = self._lead_departing(*lead)
    waiting = v_ego < STANDSTILL_MS and not driver
    requested = not stopping and accel > 0
    if driver:
      self.resume_accel = None

    if self.off > 0:
      # Without cruise the car may roll, so CRUISE_OFF also ends when the request pauses. STOP_REQ is a stop request itself.
      self.off = self.off - DT if departing and waiting and (requested or self.pulse == STOP_REQ) else 0.0
      if self.off > DT / 2:
        return self._pulse()
      self.off = 0.0
      self.resume_accel = RESUME_ACCEL if departing and waiting and requested else None
    elif not self.used:
      self.pause = 0.0 if requested else self.pause + DT
      if not waiting or self.pause > PAUSE_S:
        self.wait = 0.0
      elif requested:
        self.wait += DT
      if waiting and self.wait > WAIT_S[method] - DT / 2 and requested and departing:
        self.used = True
        self.off = pulse_time
        self.pulse = method
        return self._pulse()

    if self.resume_accel is not None:
      if accel <= self.resume_accel:
        self.resume_accel = None
      else:
        accel, self.resume_accel = self.resume_accel, self.resume_accel + RESUME_JERK * DT
    return OFF, accel
