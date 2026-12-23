"""Gasoline Casper stop command encoding. Checks CAN output only, not the ESC response."""
from types import SimpleNamespace as NS

import pytest

from opendbc.can import CANPacker, CANParser
from opendbc.car.hyundai.hyundaican import create_acc_commands_scc
from opendbc.car.hyundai.values import CAR

SCC12 = 0x421
DBC = "hyundai_kia_generic"
# Same camera-SCC message builder without the Casper rule.
REFERENCE = CAR.HYUNDAI_SONATA


def make_state(platform, soft_hold=0, **out):
  state = dict(brakeHoldActive=False, brakePressed=False, gasPressed=False, cruiseState=NS(available=True))
  state.update(out)
  return NS(CP=NS(carFingerprint=platform), paddle_button_prev=0, softHoldActive=soft_hold, out=NS(**state),
            scc11={"DriverAlertDisplay": 1}, scc12={"CF_VSM_ConfMode": 1}, scc14={}, fca11=None)


def build(platform, *, soft_hold=0, out=None, carrot_cruise=0, **overrides):
  args = dict(enabled=True, accel=-0.5, idx=7, set_speed=80, stopping=True, long_override=False,
              suppress_casper_ev_fca=False, soft_hold_mode=2)
  args.update(overrides)
  return create_acc_commands_scc(
    CANPacker(DBC), CS=make_state(platform, soft_hold, **(out or {})),
    jerk=NS(carrot_cruise=carrot_cruise, carrot_cruise_accel=-0.3, cb_upper=0.8, cb_lower=0.7, jerk_u=0.5, jerk_l=1.0),
    hud_control=NS(leadDistance=2.5, leadRelSpeed=0.0, leadDistanceBars=2, leadVisible=True), **args)


def scc12(messages):
  parser = CANParser(DBC, [("SCC12", 50)], 0)
  parser.update([1_000_000_000, messages])
  return dict(parser.vl["SCC12"])


@pytest.mark.parametrize("accel", [-0.01, -0.5, -0.74, -2.0])
@pytest.mark.parametrize("idx", [0, 7, 14, 15])
@pytest.mark.parametrize("soft_hold", [0, 1, 2])
@pytest.mark.parametrize("soft_hold_mode", [1, 2])
def test_automatic_stop_changes_only_stop_request_and_checksum(accel, idx, soft_hold, soft_hold_mode):
  args = dict(accel=accel, idx=idx, soft_hold=soft_hold, soft_hold_mode=soft_hold_mode)
  before = build(REFERENCE, **args)
  after = build(CAR.HYUNDAI_CASPER, **args)
  old, new = scc12(before), scc12(after)

  assert (old["StopReq"], new["StopReq"]) == (1, 0)
  assert new["ACCMode"] == 1
  assert new["aReqRaw"] == pytest.approx(accel)
  assert new["aReqValue"] == pytest.approx(accel)

  ignored = ("StopReq", "CR_VSM_ChkSum")
  assert {k: v for k, v in old.items() if k not in ignored} == {k: v for k, v in new.items() if k not in ignored}
  assert [m for m in before if m[0] != SCC12] == [m for m in after if m[0] != SCC12]

  payload = next(m[1] for m in after if m[0] == SCC12)
  assert sum((b >> 4) + (b & 0xF) for b in payload) % 16 == 0


@pytest.mark.parametrize("platform", [p for p in CAR if p != CAR.HYUNDAI_CASPER])
@pytest.mark.parametrize("soft_hold", [0, 2])
def test_other_platforms_keep_stop_request(platform, soft_hold):
  assert scc12(build(platform, soft_hold=soft_hold))["StopReq"] == 1


@pytest.mark.parametrize("case", [
  dict(out=dict(brakePressed=True)),
  dict(out=dict(brakePressed=True, gasPressed=True)),
  dict(enabled=False, out=dict(gasPressed=True)),
  dict(out=dict(brakeHoldActive=True)),
  dict(soft_hold=1, enabled=False, accel=0.0, out=dict(brakePressed=True)),
  dict(soft_hold=1, enabled=False),
  dict(soft_hold=2, enabled=False, accel=0.0),
  dict(soft_hold=2, enabled=False),
  dict(soft_hold=2, out=dict(brakePressed=True)),
  dict(soft_hold=2, out=dict(brakePressed=True, gasPressed=True)),
  dict(soft_hold=2, out=dict(brakeHoldActive=True)),
  dict(soft_hold=2, long_override=True),
  dict(soft_hold=2, accel=0.0),
  dict(soft_hold=2, stopping=False),
  dict(long_override=True),
  dict(enabled=False),
  dict(accel=0.0),
  dict(accel=0.5),
  dict(stopping=False, accel=-0.5),
  dict(stopping=False, accel=1.0),
  dict(carrot_cruise=1),
], ids=str)
def test_other_situations_are_unchanged(case):
  assert build(CAR.HYUNDAI_CASPER, **case) == build(REFERENCE, **case)


@pytest.mark.parametrize("soft_hold", [0, 2])
def test_departure_matches_existing_output_after_a_long_stop(soft_hold):
  for idx in range(1500):  # 30 s at 50 Hz
    assert scc12(build(CAR.HYUNDAI_CASPER, idx=idx, soft_hold=soft_hold))["StopReq"] == 0
  departure = dict(stopping=False, accel=0.8, idx=1500)
  assert build(CAR.HYUNDAI_CASPER, **departure) == build(REFERENCE, **departure)


@pytest.mark.parametrize("soft_hold", [0, 2])
@pytest.mark.parametrize("lag", [0, 1, 3])
def test_gas_departure_never_pulses_stop_request(soft_hold, lag):
  gas = dict(gasPressed=True)
  frames = [dict(soft_hold=soft_hold, accel=-2.0)] * 5
  # The pedal is seen before the override. Pressing gas clears soft hold in the same cycle.
  frames += [dict(accel=-2.0, out=gas)] * lag
  frames += [dict(stopping=False, accel=0.0, long_override=True, out=gas)] * 5
  frames += [dict(stopping=False, accel=0.4)] * 5

  sent = [scc12(build(CAR.HYUNDAI_CASPER, idx=i, **f)) for i, f in enumerate(frames)]
  assert [m["StopReq"] for m in sent] == [0] * len(frames)
  # Only StopReq differs from the existing messages at the pedal hand-over.
  for i, f in enumerate(frames):
    old = scc12(build(REFERENCE, idx=i, **f))
    assert {k: v for k, v in old.items() if k not in ("StopReq", "CR_VSM_ChkSum")} == \
           {k: v for k, v in sent[i].items() if k not in ("StopReq", "CR_VSM_ChkSum")}
