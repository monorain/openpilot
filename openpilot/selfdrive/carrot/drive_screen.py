"""What the simple C4 driving screen (DriveScreenStyle=1) says; drawing lives in the UI."""

# Labels of deceleration_source_presentation().
REASONS = {
  "cam": "과속카메라",
  "section": "구간단속",
  "bump": "과속방지턱",
  "police": "이동식 단속",
  "waze": "단속 제보",
  "road": "도로 제한",
  "turn": "회전",
  "atc": "경로 안내",
  "route": "경로 커브",
  "toll": "톨게이트",
  "curve": "커브",
  "ramp": "램프",
  "school": "보호구역",
  "gas": "가속 페달",
  "vturn": "커브",
  "model": "커브",
}
ICONS = {"bump": "bump", "turn": "curve", "atc": "curve", "route": "curve", "curve": "curve", "ramp": "curve",
         "vturn": "curve", "model": "curve", "road": "road", "school": "road", "toll": "road", "gas": "road"}

HOLD = "HOLD"
ACCEL_SLOWING_ON = -0.5   # m/s^2 commanded
ACCEL_SLOWING_OFF = -0.2
LINE_SEEN_ON, LINE_SEEN_OFF = 0.5, 0.3  # lane line probability
VIEW_STANDARD, VIEW_WIDE, VIEW_FULL = range(3)  # DriveScreenView
WIDE_ZOOM = 0.55
MIN_MOVING_SPEED = 0.5    # m/s; the hold at a stop also commands a negative acceleration


def reason_text(label: str) -> str:
  return REASONS.get(label, "감속")


def reason_icon(label: str) -> str:
  return ICONS.get(label, "camera")


def reason_distance(source: str | None, carrot_man, car_state) -> float:
  """Metres to the place behind the winning speed, 0 when that source publishes none."""
  source = str(source or "").strip().lower()
  if source in ("cam", "section", "bump", "police", "waze"):
    distance = carrot_man.xSpdDist
  elif source == "atc":
    distance = carrot_man.xDistToTurn
  elif source == "hda":
    distance = car_state.speedLimitDistance
  elif source == "hda_bump":
    distance = car_state.speedBumpDistance
  elif source == "hda_toll":
    distance = car_state.tollgateDistance
  elif source in ("hda_curve", "hda_ramp"):
    distance = car_state.vehicleNaviCurveDistance
  else:
    distance = 0.0
  return max(0.0, float(distance))


def distance_text(metres: float, is_metric: bool = True) -> str:
  if metres < 1.0:
    return "감속 중"
  if not is_metric:
    feet = metres * 3.28084
    return f"{feet:.0f}ft" if feet < 1000 else f"{metres / 1609.344:.1f}mi"
  return f"{metres:.0f}m" if metres < 1000 else f"{metres / 1000:.1f}km"


def hold_status(car_state, enabled: bool) -> tuple[str, bool] | None:
  """(text, lit) for a stop, else None. HOLD is drawn as a lamp: lit while holding, grey while only ready."""
  if car_state.brakeHoldActive:
    return HOLD, True
  if car_state.softHoldActive:
    # 2 is also seen for a moment before the cruise engages; nothing holds the car until then.
    return HOLD, enabled and car_state.softHoldActive >= 2
  return ("정차 유지", False) if enabled and car_state.standstill else None


def view_zoom(view: int, standard: float, width: float, height: float, cx: float, cy: float, horizon_x: float, margin: float) -> float:
  """Camera zoom for DriveScreenView. cx, cy: half the picture; horizon_x: pixels from its centre to straight ahead."""
  if view == VIEW_WIDE:
    zoom = WIDE_ZOOM
  elif view == VIEW_FULL:
    # As wide as possible with straight ahead still in the middle of the screen.
    zoom = (width / 2 + margin) / (cx - min(abs(horizon_x), cx * 0.1))
  else:
    return standard
  return max(zoom, (width / 2 + margin) / cx, (height / 2 + margin) / cy)


def follow_lane_line(previous: bool, probability: float) -> bool:
  """Whether the blind-spot band follows the lane line; the gap keeps it from jumping back and forth."""
  return probability > (LINE_SEEN_OFF if previous else LINE_SEEN_ON)


def is_slowing(previous: bool, accel: float, v_ego: float) -> bool:
  """Commanded braking, with a gap between on and off so the path colour does not flicker."""
  if v_ego < MIN_MOVING_SPEED:
    return False
  return accel < (ACCEL_SLOWING_OFF if previous else ACCEL_SLOWING_ON)
