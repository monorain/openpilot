"""Simple C4 driving screen, selected with DriveScreenStyle=1."""
from datetime import datetime

import pyray as rl

from openpilot.selfdrive.carrot import drive_screen
from openpilot.selfdrive.carrot.cruise_display import carrot_cruise_color
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached

DARK = (20, 24, 28)
WHITE = rl.Color(255, 255, 255, 255)
MUTED = rl.Color(185, 192, 199, 255)
GREEN = rl.Color(61, 220, 132, 255)
ORANGE = rl.Color(255, 171, 64, 255)
GAP_OFF = rl.Color(107, 116, 124, 255)

MARGIN = 12
LEAD_TOP, LEAD_BOTTOM = 80, 198  # the lead mark stays between the top boxes and the bottom fade
SPEED_W, SPEED_H = 150, 124
REASON_W, REASON_H = 200, 62
HOLD_W, HOLD_H = 172, 42
LAMP_W, LAMP_H = 78, 34
CHIP_H = 34
DOT_R = 8  # confidence dot
EGPU_BADGE_H = 44


def _box(x, y, w, h, color, radius):
  rl.draw_rectangle_rounded(rl.Rectangle(x, y, w, h), 2.0 * radius / min(w, h), 8, color)


def _dark(alpha):
  return rl.Color(*DARK, alpha)


class SimpleHud:
  def __init__(self):
    self._font = gui_app.font(FontWeight.DISPLAY)

  def _text(self, text, x, center_y, size, color, align="left", max_width=None):
    """Draw text centred on center_y; returns its width."""
    measured = measure_text_cached(self._font, text, size)
    if max_width is not None and measured.x > max_width:
      size *= max_width / measured.x
      measured = measure_text_cached(self._font, text, size)
    x -= measured.x if align == "right" else measured.x / 2 if align == "center" else 0
    rl.draw_text_ex(self._font, text, rl.Vector2(x, center_y - measured.y / 2), size, 0, color)
    return measured.x

  @staticmethod
  def set_speed_position(rect) -> tuple[float, float, int]:
    """Where the changed set speed flies to: x, y, font size."""
    return rect.x + MARGIN + SPEED_W * 0.47, rect.y + rect.height - MARGIN - 24, 26

  def draw_speed(self, rect, speed: str, set_speed: str | None, gap: int, slowing: bool, holding: bool,
                 warning: 'rl.Color | None' = None) -> None:
    x, y = rect.x + MARGIN, rect.y + rect.height - MARGIN - SPEED_H
    _box(x, y, SPEED_W, SPEED_H, _dark(215), 16)
    if warning is not None:  # the box hides part of the left blind-spot stripes
      rl.draw_rectangle_rounded_lines_ex(rl.Rectangle(x, y, SPEED_W, SPEED_H), 32.0 / SPEED_H, 8, 4, warning)
    self._text(speed, x + SPEED_W / 2, y + 46, 65, WHITE, "center", SPEED_W - 14)

    line_y = y + SPEED_H - 24
    if set_speed is None and holding:
      self._text("정차 중", x + SPEED_W / 2, line_y, 17, MUTED, "center")
      return

    carrot = carrot_cruise_color(ui_state.sm)
    label, label_color = ("당근", rl.Color(*carrot)) if carrot is not None else ("설정", MUTED)
    value = set_speed if set_speed is not None else "--"
    value_color = GREEN if set_speed is not None and not slowing else MUTED
    bars_w = 4 * 6 + 3 * 3
    width = measure_text_cached(self._font, label, 15).x + 4 + measure_text_cached(self._font, value, 26).x + 7 + bars_w
    left = x + (SPEED_W - width) / 2
    left += self._text(label, left, line_y + 1, 15, label_color) + 4
    left += self._text(value, left, line_y, 26, value_color) + 7
    for i in range(4):
      _box(left + i * 9, line_y - 6, 6, 12, WHITE if i < gap else GAP_OFF, 2)

  def draw_chip(self, rect, gear: str, navi: tuple[str, rl.Color] | None, dot: bool) -> tuple[float, tuple[float, float] | None]:
    """Clock and gear, top left. Returns the right edge and, with dot, where the confidence dot goes: next to the gear."""
    gear = f"D{gear}" if gear.isdigit() else gear
    now, show = datetime.now(), ui_state.show_date_time
    clock = "" if show == 0 else now.strftime("%m-%d") if show == 3 else now.strftime("%H:%M")
    parts = [(text, color) for text, color in ((clock, WHITE), (gear, GREEN), navi or ("", WHITE)) if text]
    size, space = 20, 10
    width = sum(measure_text_cached(self._font, text, size).x for text, _ in parts) + space * (len(parts) - 1) + 24
    if dot:
      width += 2 * DOT_R + space
    x, y = rect.x + MARGIN, rect.y + MARGIN
    _box(x, y, width, CHIP_H, _dark(200), CHIP_H / 2)
    left, dot_at = x + 12, None
    for i, (text, color) in enumerate(parts):
      left += self._text(text, left, y + CHIP_H / 2, size, color) + space
      if dot and i == (1 if clock else 0):
        dot_at = (left + DOT_R, y + CHIP_H / 2)
        left += 2 * DOT_R + space
    return x + width, dot_at

  @staticmethod
  def _icon(kind: str, x: float, y: float) -> None:
    def lines(*points):
      for a, b in zip(points, points[1:], strict=False):
        rl.draw_line_ex(rl.Vector2(x + a[0], y + a[1]), rl.Vector2(x + b[0], y + b[1]), 3, ORANGE)

    if kind == "bump":
      lines((-11, 6), (-7, 6), (-4, 1), (0, -2), (4, 1), (7, 6), (11, 6))
    elif kind == "curve":  # no arrow: the source does not say which way it bends
      lines((-6, 11), (-6, 6), (-3, 2), (3, -1), (6, -5), (6, -10))
    elif kind == "road":
      rl.draw_ring(rl.Vector2(x, y + 1), 8, 11, 0, 360, 24, ORANGE)
    else:
      rl.draw_rectangle_rounded_lines_ex(rl.Rectangle(x - 9, y - 5, 18, 12), 0.4, 6, 3, ORANGE)
      rl.draw_circle(int(x), int(y + 1), 3, ORANGE)

  def draw_reason(self, rect, top: float, label: str, distance: float, speed: str) -> None:
    x, y = rect.x + rect.width - MARGIN - REASON_W, rect.y + top
    _box(x, y, REASON_W, REASON_H, _dark(220), 16)
    self._icon(drive_screen.reason_icon(label), x + 24, y + REASON_H / 2)
    speed_w = self._text(speed, x + REASON_W - 12, y + REASON_H / 2, 36, ORANGE, "right")
    room = REASON_W - 44 - 12 - speed_w - 6
    self._text(drive_screen.reason_text(label), x + 44, y + 20, 17, WHITE, max_width=room)
    self._text(drive_screen.distance_text(distance, ui_state.is_metric), x + 44, y + 43, 15, MUTED, max_width=room)

  def draw_hold(self, rect, top: float, text: str, lit: bool) -> None:
    if text == drive_screen.HOLD:  # like the AUTO HOLD lamp of the car: green while holding, grey while ready
      x, y, color = rect.x + rect.width - MARGIN - LAMP_W, rect.y + top, GREEN if lit else MUTED
      _box(x, y, LAMP_W, LAMP_H, _dark(230), 9)
      rl.draw_rectangle_rounded_lines_ex(rl.Rectangle(x + 3, y + 3, LAMP_W - 6, LAMP_H - 6), 12.0 / (LAMP_H - 6), 8, 2, color)
      self._text(text, x + LAMP_W / 2, y + LAMP_H / 2, 18, color, "center", LAMP_W - 16)
      return
    x, y = rect.x + rect.width - MARGIN - HOLD_W, rect.y + top
    _box(x, y, HOLD_W, HOLD_H, _dark(230), 16)
    self._text(text, x + HOLD_W / 2, y + HOLD_H / 2, 20, WHITE, "center", HOLD_W - 20)
