"""Speed limit signs read by the gasoline Casper's front camera (LKAS12, camera bus).

Checked against 61 recorded driving minutes (2026-12): the camera keeps a reading for roughly 400 m. The stock navigation
gave no limit for 33 of those minutes and a sign was shown during 14 of them. Two readings were replaced by another value
after 75 and 80 m, so a reading counts only after CONFIRM_M.
"""

SIGN_MSG = "LKAS12"

CONFIRM_M = 100.0
STALE_FRAMES = 100              # 1 s; the camera sends this at 10 Hz
LIMITS_KPH = range(30, 121, 10)


class CasperSignLimit:
  def __init__(self):
    self.speed = 0
    self.since = 0.0
    self.missed = 0

  def update(self, cp_cam, total_distance):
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
      self.speed, self.since = speed, total_distance
    return self.speed if total_distance - self.since >= CONFIRM_M else 0
