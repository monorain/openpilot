"""Turn-signal lever of the Hyundai Casper: a short press asks for a lane change, a latched lever means a turn.

CGW1 carries the lever switch next to the lamps (CF_Gway_TSigLHSw/RHSw), but without the one-touch detent that
BlinkerLatchedTurn needs, so carstate tells the two apart by how long the switch stays on. Five drives up to
2026-12-31, 93 signals: presses of at most 0.45 s (54, two of them turns) and latches of at least 1.9 s (39, 33 turns).
"""
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.selfdrive.controls.lib.desire_lib.constants import BLINKER_NONE
from openpilot.selfdrive.controls.lib.desire_lib.lever import LEVER_LATCHED, LEVER_RELEASED

TURN_SPEED = 40 * CV.KPH_TO_MS   # a latched lever is a turn below this; classify_maneuver_type uses the same limit
TURN_HOLD = 5 * CV.KPH_TO_MS     # and stays one until this much above it
PUSH_S = 0.3                     # steering toward the signal, brake released, that turns a latch into a lane change


class CasperLever:
  """Decides for one signal; limit (m/s, CasperLeverTurn, 0 = off) is compared with the speed when it was given."""

  def __init__(self):
    self.reset()

  def reset(self, side: int = BLINKER_NONE):
    self.side = side
    self.governed = False
    self.latched = False  # this signal has been a latched one
    self.turn = False
    self.turned = False
    self.push_s = 0.0

  def update(self, limit: float, lever: int, side: int, v_ego: float, toward: bool, brake: bool, guided: bool):
    """(maneuver or None, wait, pushed). wait: start no lane change now. pushed: the driver's push asks for it.

    guided: navigation asks for a fork or a lane change there, which keeps the normal rules.
    The lamp outlives the lever by about 0.6 s, so releasing a latch ends its request: that lamp starts nothing. Nor does
    a latch that has been a turn become a lane change when the car speeds up out of it; that takes a new press.
    """
    if limit <= 0 or side == BLINKER_NONE:
      self.reset()
      return None, False, False
    if lever == LEVER_RELEASED:
      if side == self.side and self.governed and self.latched and not guided:
        return None, True, False
      self.reset()
      return None, False, False
    if side != self.side or (self.latched and lever != LEVER_LATCHED):
      self.reset(side)
      self.governed = v_ego <= limit
    self.governed = self.governed or v_ego < min(TURN_SPEED, limit)
    self.push_s = self.push_s + DT_MDL if toward and not brake else 0.0
    if not self.governed or guided:
      return None, False, False
    if lever != LEVER_LATCHED:
      return None, True, False
    self.latched = True
    self.turn = v_ego < min(TURN_SPEED, limit) + (TURN_HOLD if self.turn else 0.0)
    if self.turn:
      self.turned = True
      return "turn", False, False
    pushed = not self.turned and self.push_s >= PUSH_S - 1e-6
    return "lane_change", not pushed, pushed
