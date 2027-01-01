from types import SimpleNamespace as NS

import pytest

from openpilot.cereal import car
from openpilot.selfdrive.car import cruise

BUTTON = car.CarState.ButtonEvent


class Drive:
  """The cruise helper with openpilot's engagement around it: a request engages a few frames later, the brake pedal disengages."""

  def __init__(self, monkeypatch, can_engage=True, lead=0., **settings):
    values = {'SoftHoldOnly': 1, 'AutoCruiseControl': 0, 'SoftHoldOnCancel': 0, 'SoftHoldGearDelay': 20, 'AutoGasTokSpeed': 200, 'AutoGasCancelSpeed': 30, 'CruiseOnDist': 400,
              'CruiseSpeedUnit': 10, 'CruiseSpeedUnitBasic': 1, 'CruiseButtonLongDelay': 40, **settings}

    class Settings:
      def __init__(self, *args): pass
      def get(self, k, *args, **kw): return None
      def get_int(self, k, *args): return values.get(k, 0)
      def get_bool(self, k, *args): return bool(values.get(k, 0))
      def get_float(self, k, *args): return float(values.get(k, 0))
      def put_int_nonblocking(self, *args): pass
      put_bool_nonblocking = put_int_nonblocking

    monkeypatch.setattr(cruise, 'Params', Settings)
    monkeypatch.setattr(cruise, 'CommandReader', lambda *args: NS(read=lambda **kw: None))
    self.helper = cruise.VCruiseCarrot(car.CarParams(brand='hyundai', carFingerprint='HYUNDAI_CASPER', openpilotLongitudinalControl=True))
    self.helper.lead_entry = None
    self.CC = car.CarControl()
    lead = NS(status=lead > 0, dRel=lead, vRel=0., vLeadK=0., vLead=0., radar=True)
    self.sm = NS(alive=dict.fromkeys(('carrotMan', 'longitudinalPlan', 'radarState', 'drivingModelData', 'carControl'), False), seen={'carrotMan': False},
                 data={'radarState': NS(leadOne=lead), 'carControl': self.CC})
    self.sm.alive['radarState'] = True
    self.sm = type('SM', (), {'alive': self.sm.alive, 'seen': self.sm.seen, 'valid': self.sm.alive, 'data': self.sm.data,
                              '__getitem__': lambda s, k: s.data[k]})()
    self.can_engage, self.requests, self.brake_last = can_engage, [], False
    self.engage_in = None
    self.state = dict(vEgo=0., gearShifter='drive', cruiseState={'available': True})
    self.run(0.2)

  def run(self, seconds, button=None, **change):
    self.state |= change
    for i in range(round(seconds * 100)):
      CS = car.CarState(**self.state)
      if button and i in (0, 10):
        CS.buttonEvents = [BUTTON(type=button, pressed=i == 0)]
      self.helper.update_v_cruise(CS, self.sm, True)
      request = self.helper._activate_cruise
      if request:
        self.requests.append(request)
      if request > 0 and self.can_engage and not CS.brakePressed:
        self.engage_in = 3
      if request < 0 or (CS.brakePressed and not self.brake_last) or (button == 'cancel' and i == 0):
        self.CC.enabled, self.engage_in = False, None
      elif self.engage_in is not None:
        self.engage_in -= 1
        if self.engage_in == 0:
          self.CC.enabled, self.engage_in = True, None
      self.brake_last = CS.brakePressed
    return self

  @property
  def held(self):
    return self.helper._soft_hold_active == 2 and self.CC.enabled

  @property
  def ended(self):
    return self.helper._soft_hold_active == 0 and not self.CC.enabled

  def stop(self, seconds=1.0):
    return self.run(seconds, brakePressed=True).run(1.0, brakePressed=False)


def test_brake_stop_is_held_after_the_brake_is_released(monkeypatch):
  drive = Drive(monkeypatch)
  drive.run(1.0, brakePressed=True)
  assert drive.helper._soft_hold_active == 1 and not drive.CC.enabled
  drive.run(60., brakePressed=False)
  assert drive.held and drive.requests == [1]


@pytest.mark.parametrize('off', [
  dict(SoftHoldOnly=0), dict(state=dict(gearShifter='park')), dict(state=dict(gearShifter='neutral')),
  dict(state=dict(cruiseState={'available': False})), dict(state=dict(vEgo=0.5)), dict(state=dict(parkingBrake=True)), dict(seconds=0.5),
])
def test_no_hold(monkeypatch, off):
  drive = Drive(monkeypatch, **{k: v for k, v in off.items() if k == 'SoftHoldOnly'})
  drive.state |= off.get('state', {})
  drive.stop(off.get('seconds', 1.0))
  assert drive.ended and not [r for r in drive.requests if r > 0]


@pytest.mark.parametrize('on_cancel', [0, 1])
def test_accelerator_ends_the_hold_and_cruise(monkeypatch, on_cancel):
  drive = Drive(monkeypatch, SoftHoldOnCancel=on_cancel)
  drive.stop()
  assert drive.held
  drive.run(0.02, gasPressed=True)
  assert drive.ended
  drive.run(2.0, vEgo=5.).run(3.0, gasPressed=False)
  assert drive.ended and drive.requests == [1, -1]


def test_hold_after_the_cancel_button_needs_its_own_setting(monkeypatch):
  for allowed in (0, 1):
    drive = Drive(monkeypatch, SoftHoldOnCancel=allowed)
    drive.run(0.3, button='cancel')
    drive.stop()
    assert drive.held == bool(allowed)
    drive.run(1.0, gasPressed=True)
    assert drive.ended


@pytest.mark.parametrize('button,engaged', [('accelCruise', True), ('decelCruise', False), ('cancel', False)])
def test_buttons_end_the_hold(monkeypatch, button, engaged):
  drive = Drive(monkeypatch)
  drive.stop()
  drive.run(0.5, button=button)
  assert drive.helper._soft_hold_active == 0
  assert drive.CC.enabled == engaged


def test_brake_tap_ends_the_hold_and_a_longer_press_prepares_it_again(monkeypatch):
  drive = Drive(monkeypatch)
  drive.stop()
  drive.stop(0.3)
  assert drive.ended
  drive.stop()
  assert drive.held


@pytest.mark.parametrize('blocked', ['engage', 'steering'])
def test_soft_hold_ends_when_openpilot_cannot_engage(monkeypatch, blocked):
  drive = Drive(monkeypatch, can_engage=blocked != 'engage')
  drive.run(1.0, brakePressed=True, steeringAngleDeg=80. if blocked == 'steering' else 0.)
  drive.run(1.0, brakePressed=False)
  assert drive.ended


@pytest.mark.parametrize('angle, prepared', [(69., True), (-69., True), (70., False), (-250., False), (446., False)])
def test_no_hold_is_prepared_with_the_wheel_turned_far(monkeypatch, angle, prepared):
  drive = Drive(monkeypatch)
  drive.run(1.0, brakePressed=True, steeringAngleDeg=angle)
  assert drive.helper._soft_hold_active == prepared
  drive.run(0.01, brakePressed=False)
  assert drive.helper._soft_hold_active == (2 if prepared else 0)  # no brake request, not even briefly
  drive.run(1.0)
  assert drive.held if prepared else drive.ended and not drive.requests


def test_hold_is_prepared_once_the_wheel_is_turned_back(monkeypatch):
  drive = Drive(monkeypatch)
  drive.run(1.0, brakePressed=True, steeringAngleDeg=200.)
  drive.run(0.1, steeringAngleDeg=20.)
  drive.run(1.0, brakePressed=False)
  assert drive.held


def test_wheel_turned_far_in_the_moment_the_brake_is_released(monkeypatch):
  drive = Drive(monkeypatch)
  drive.run(1.0, brakePressed=True, steeringAngleDeg=60.)
  drive.run(0.01, brakePressed=False, steeringAngleDeg=75.)
  assert drive.ended and not drive.requests


@pytest.mark.parametrize('after', [0.01, 1.0])
def test_engaged_hold_stays_when_the_wheel_is_turned(monkeypatch, after):
  drive = Drive(monkeypatch)
  drive.run(1.0, brakePressed=True)
  drive.run(after, brakePressed=False)
  drive.run(1.0, steeringAngleDeg=300.)
  assert drive.held


@pytest.mark.parametrize('cause', ['parkingBrake', 'brakeHoldActive', 'disengaged'])
def test_soft_hold_ends_with_the_engagement(monkeypatch, cause):
  drive = Drive(monkeypatch)
  drive.stop()
  if cause == 'disengaged':  # door, gear, fault ...
    drive.CC.enabled = False
    drive.run(0.1)
  else:
    drive.run(0.1, **{cause: True})
    assert drive.ended
    drive.run(1.0, **{cause: False})
  assert drive.ended


def test_cruise_never_starts_by_itself(monkeypatch):
  # With AutoCruiseControl these situations start cruise: a close lead, releasing the brake or the accelerator behind it.
  def drive_around(**settings):
    drive = Drive(monkeypatch, lead=3.5, **settings)
    for speed in (0.05, 0.5, 5., 15.):
      drive.run(1.0, vEgo=speed, vEgoCluster=speed)
      drive.run(0.3, brakePressed=True).run(1.0, brakePressed=False)
      drive.run(1.0, gasPressed=True).run(1.0, gasPressed=False)
    return drive
  only = drive_around()
  assert only.requests == [] and only.ended
  assert 1 in drive_around(AutoCruiseControl=1).requests


def test_auto_cruise_keeps_its_own_soft_hold(monkeypatch):
  for only in (0, 1):
    drive = Drive(monkeypatch, AutoCruiseControl=1, SoftHoldOnly=only)
    assert not drive.helper.soft_hold_only
    drive.stop()
    assert drive.held


def shift_to_drive(monkeypatch, gear, wait, **settings):
  drive = Drive(monkeypatch, **settings)
  drive.run(1.0, gearShifter=gear, brakePressed=True)
  drive.run(wait, gearShifter='drive', brakePressed=False, vEgo=3.)
  return drive.run(1.0, brakePressed=True, vEgo=0.).run(1.0, brakePressed=False)


@pytest.mark.parametrize('gear', ['reverse', 'park', 'neutral'])
@pytest.mark.parametrize('delay', [5, 10, 20, 60])
def test_no_hold_for_the_set_time_after_shifting_to_drive(monkeypatch, gear, delay):
  assert shift_to_drive(monkeypatch, gear, delay - 1., SoftHoldGearDelay=delay).ended
  assert shift_to_drive(monkeypatch, gear, delay + .1, SoftHoldGearDelay=delay).held


@pytest.mark.parametrize('value,delay', [(0, 0), (-5, 0), (90, 60)])
def test_wait_is_limited_to_its_range(monkeypatch, value, delay):
  assert shift_to_drive(monkeypatch, 'reverse', delay + .1, SoftHoldGearDelay=value).held
  if delay:
    assert shift_to_drive(monkeypatch, 'reverse', delay - 1., SoftHoldGearDelay=value).ended


@pytest.mark.parametrize('delay', [0, 60])
def test_auto_cruise_keeps_its_20_seconds(monkeypatch, delay):
  settings = dict(AutoCruiseControl=1, SoftHoldGearDelay=delay)
  assert not shift_to_drive(monkeypatch, 'reverse', 19., **settings).held
  assert shift_to_drive(monkeypatch, 'reverse', 20.1, **settings).held


def test_brake_kept_pressed_since_the_shift(monkeypatch):
  drive = Drive(monkeypatch, SoftHoldGearDelay=5)
  drive.run(1.0, gearShifter='reverse', brakePressed=True).run(5.4, gearShifter='drive')
  assert drive.helper._soft_hold_active == 0
  drive.run(0.4)
  assert drive.helper._soft_hold_active == 1
  assert drive.run(1.0, brakePressed=False).held
