"""Gasoline Casper restart trial. Checks decisions and CAN output only, not the ESC response."""
from types import SimpleNamespace as NS

import pytest

from opendbc.can import CANParser
from opendbc.car import Bus, structs
from opendbc.car.hyundai import carcontroller
from opendbc.car.hyundai.casper_restart import CRUISE_OFF, STOP_REQ, CasperRestart
from opendbc.car.hyundai.values import CAR, HyundaiFlags

DBC = "hyundai_kia_generic"
SCC = (0x420, 0x421, 0x389)
LongState = structs.CarControl.Actuators.LongControlState


def drive(restart, seconds, *, method=CRUISE_OFF, off_time=0.55, engaged=True, driver=False, v_ego=0.0, stopping=False, accel=0.6,
          lead=4.0, lead_speed=0.0, visible=True):
  """Returns (pulse, acceleration) for each 20 ms message and the final lead distance."""
  sent = []
  for _ in range(round(seconds / 0.02)):
    lead += lead_speed * 0.02
    sent.append(restart.update(method, off_time, engaged, driver, v_ego, stopping, accel, (visible, lead, lead_speed)))
  return sent, lead


def off_count(sent):
  return sum(bool(off) for off, _ in sent)


def stopped(seconds=3.0, **kwargs):
  restart = CasperRestart()
  sent, _ = drive(restart, seconds, stopping=True, accel=-0.5, **kwargs)
  assert sent == [(False, -0.5)] * len(sent)
  return restart


def test_restarts_once_when_the_lead_leaves_and_the_car_does_not():
  restart = stopped()
  sent, lead = drive(restart, 4, lead_speed=1.0)
  first = next(i for i, (off, _) in enumerate(sent) if off)
  assert first * 0.02 == pytest.approx(0.3, abs=0.05)  # 0.3 m at 1 m/s; the request was already ignored for longer than 0.2 s
  assert off_count(sent) == 27 or off_count(sent) == 28  # 0.55 s
  assert all(sent[first + i] == (True, 0.0) for i in range(off_count(sent)))
  after = [accel for _, accel in sent[first + off_count(sent):]]
  assert after[0] == 0.3 and after[-1] == 0.6
  assert max(b - a for a, b in zip(after, after[1:], strict=False)) <= 0.02 + 1e-9
  assert off_count(drive(restart, 10, lead=lead, lead_speed=1.0)[0]) == 0  # once per stop


def test_next_stop_may_try_again():
  restart = stopped()
  assert off_count(drive(restart, 4, lead_speed=1.0)[0])
  drive(restart, 1, v_ego=3.0, lead=8.0)
  drive(restart, 3, stopping=True, accel=-0.5)
  assert off_count(drive(restart, 4, lead_speed=1.0)[0])


@pytest.mark.parametrize("speed, again", [(0.25, False), (0.8, True)])
def test_stop_after_a_short_crawl_may_try_again(speed, again):
  # Recorded: 0.8 m/s after the first start, then a 26 s stop whose acceleration request was ignored without an attempt.
  restart = stopped(method=STOP_REQ, off_time=0.1)
  assert off_count(drive(restart, 2, method=STOP_REQ, off_time=0.1, lead_speed=1.0)[0]) == 5
  drive(restart, 1.5, method=STOP_REQ, off_time=0.1, v_ego=speed, lead=5.0)
  drive(restart, 3, method=STOP_REQ, off_time=0.1, stopping=True, accel=-0.5)
  assert off_count(drive(restart, 2, method=STOP_REQ, off_time=0.1, lead_speed=1.0)[0]) == (5 if again else 0)


def test_lead_must_stand_while_the_car_stands():
  # Following at the same slow speed is not a standing lead.
  restart = CasperRestart()
  _, lead = drive(restart, 3, method=STOP_REQ, v_ego=0.8)
  assert off_count(drive(restart, 2, method=STOP_REQ, lead=lead, lead_speed=1.0)[0]) == 0


@pytest.mark.parametrize("method", [CRUISE_OFF, STOP_REQ])
@pytest.mark.parametrize("v_ego", [0.15, 0.25, 0.8])
def test_rolling_car_gets_no_pulse(method, v_ego):
  # Recorded: a single StopReq=1 message at 2.8 km/h.
  restart, lead = departed()
  assert off_count(drive(restart, 3, method=method, lead=lead, lead_speed=1.0, v_ego=v_ego)[0]) == 0


def test_acceleration_keeps_rising_when_the_car_starts_to_move():
  restart = stopped(method=STOP_REQ, off_time=0.1)
  sent, lead = drive(restart, 0.42, method=STOP_REQ, off_time=0.1, accel=2.0, lead_speed=1.0)
  assert sent[-1][0] == 0 and sent[-6][0] == STOP_REQ
  after, _ = drive(restart, 1, method=STOP_REQ, off_time=0.1, accel=2.0, lead=lead, lead_speed=1.0, v_ego=0.5)
  accels = [accel for _, accel in sent[-1:] + after]
  assert accels[-1] > 1.0 and max(b - a for a, b in zip(accels, accels[1:], strict=False)) <= 0.02 + 1e-9


@pytest.mark.parametrize("off_time, frames", [(0.0, 0), (0.05, 2), (0.3, 15), (1.0, 50)])
def test_off_time_setting(off_time, frames):
  assert off_count(drive(stopped(off_time=off_time), 5, off_time=off_time, lead_speed=1.0)[0]) == pytest.approx(frames, abs=1)


@pytest.mark.parametrize("case", [
  dict(driver=True), dict(engaged=False), dict(stopping=True, accel=-0.5), dict(accel=0.0), dict(accel=-0.2),
  dict(v_ego=0.2), dict(visible=False), dict(lead_speed=0.0), dict(lead_speed=0.2),
], ids=str)
def test_other_situations_are_left_alone(case):
  args = dict(lead_speed=1.0) | case
  sent, _ = drive(stopped(), 2, **args)
  assert sent == [(False, args.get("accel", 0.6))] * len(sent)


def departed():
  """The lead is already 1 m away when the first acceleration request comes."""
  restart = stopped()
  _, lead = drive(restart, 1, stopping=True, accel=-0.5, lead_speed=1.0)
  return restart, lead


@pytest.mark.parametrize("method, first", [(CRUISE_OFF, 9), (STOP_REQ, 0)])  # the tenth message, 0.2 s; the first one
def test_wait_before_the_pulse(method, first):
  restart, lead = departed()
  sent, _ = drive(restart, 1, method=method, lead=lead, lead_speed=1.0)
  assert next(i for i, (off, _) in enumerate(sent) if off) == first


@pytest.mark.parametrize("gone, pulse", [(0.25, False), (0.35, True)])
def test_lead_distance_that_counts_as_leaving(gone, pulse):
  restart = stopped(method=STOP_REQ)
  sent, _ = drive(restart, gone, method=STOP_REQ, lead_speed=1.0)
  assert bool(off_count(sent)) == pulse


def test_stop_req_pulse_needs_an_acceleration_request():
  restart = stopped(method=STOP_REQ)
  assert off_count(drive(restart, 5, method=STOP_REQ, stopping=True, accel=-0.5, lead_speed=1.0)[0]) == 0


def test_car_that_follows_by_itself_is_left_alone():
  restart, lead = departed()
  sent, lead = drive(restart, 0.16, lead=lead, lead_speed=1.0)
  sent += drive(restart, 5, lead=lead, lead_speed=1.0, v_ego=0.3)[0]
  assert off_count(sent) == 0


def test_short_pauses_of_the_request_do_not_restart_the_wait():
  # Recorded: requests of 0.06, 0.14 and then 0.5 s, 0.06 s apart. The wait began again each time.
  restart, lead = departed()
  sent = []
  for request, pause in ((0.06, 0.06), (0.1, 0.06), (0.1, 0)):
    for seconds, args in ((request, {}), (pause, dict(stopping=True, accel=-0.02))):
      part, lead = drive(restart, seconds, lead=lead, lead_speed=1.0, **args)
      sent += part
  assert next(i for i, (off, _) in enumerate(sent) if off) == 3 + 3 + 5 + 3 + 1


@pytest.mark.parametrize("change", [dict(stopping=True, accel=-0.5), dict(driver=True)], ids=str)
def test_long_pause_or_driver_restarts_the_wait(change):
  restart, lead = departed()
  sent = []
  for _ in range(5):
    for seconds, args in ((0.16, {}), (0.3, change)):
      part, lead = drive(restart, seconds, lead=lead, lead_speed=1.0, **args)
      sent += part
  assert off_count(sent) == 0


def test_nearer_target_does_not_hide_the_departure():
  # Recorded: the leaving car was 6.35 m away in the camera, then 4.27 m in the radar. It had stood at about 3 m.
  restart = stopped(lead=3.0)
  drive(restart, 2.2, stopping=True, accel=-0.5, lead=3.0, lead_speed=1.5)
  assert off_count(drive(restart, 1, lead=4.27, lead_speed=1.7)[0])


@pytest.mark.parametrize("new_lead", [dict(lead=3.2), dict(lead=4.3), dict(lead=2.0, lead_speed=0.4)], ids=str)
def test_nearer_target_must_itself_be_leaving(new_lead):
  restart = stopped(lead=3.0)
  drive(restart, 2.2, stopping=True, accel=-0.5, lead=3.0, lead_speed=1.5)
  assert off_count(drive(restart, 0.6, **new_lead)[0]) == 0  # the last one moved 0.24 m


@pytest.mark.parametrize("jump, pulse", [(1.2, True), (1.9, True), (2.3, False), (8.0, False)])
@pytest.mark.parametrize("standing_after", [0.0, 0.4])
def test_same_car_seen_a_little_farther(jump, pulse, standing_after):
  # Recorded: 3.0 m in the radar, 4.2 m in the camera, 0.4 s before the car left; the request was then ignored for 2 s without an attempt.
  restart = stopped(method=STOP_REQ, lead=3.0)
  sent, lead = drive(restart, standing_after, method=STOP_REQ, stopping=True, accel=-0.5, lead=3.0 + jump)
  sent += drive(restart, 2, method=STOP_REQ, lead=lead, lead_speed=1.0)[0]
  assert bool(off_count(sent)) == pulse


@pytest.mark.parametrize("start", [0.0, 0.5])
def test_farther_sight_alone_is_not_a_departure(start):
  restart = CasperRestart()
  drive(restart, 3, method=STOP_REQ, stopping=True, accel=-0.5, lead=3.0)
  lead, sent = 3.0, []
  for k in range(20):
    lead = 4.2 if k % 2 == 0 else 3.0
    sent += drive(restart, 0.2, method=STOP_REQ, lead=lead, lead_speed=0.0)[0]
  assert off_count(sent) == 0
  sent = drive(restart, 0.22, method=STOP_REQ, lead=4.2, lead_speed=1.0)[0]  # 0.22 m from where it stands in this sensor
  assert off_count(sent) == 0


@pytest.mark.parametrize("gap", [0, 0.1, 0.5])
def test_lost_lead_is_not_a_departure(gap):
  # Recorded: a standing object 7 m ahead disappeared and the car started. Whatever is tracked next was never seen standing.
  restart = stopped(lead=7.0)
  drive(restart, gap, visible=False)
  assert off_count(drive(restart, 5, lead=15.0, lead_speed=2.0)[0]) == 0


@pytest.mark.parametrize("change", [
  dict(driver=True), dict(engaged=False), dict(stopping=True, accel=-0.5), dict(v_ego=0.2), dict(visible=False), dict(lead_speed=0.0),
], ids=str)
@pytest.mark.parametrize("method, pulse", [(CRUISE_OFF, (CRUISE_OFF, 0.0)), (STOP_REQ, (STOP_REQ, -0.5))])
def test_any_change_during_the_pulse_returns_at_once_and_does_not_try_again(change, method, pulse):
  restart = stopped(method=method)
  sent, lead = drive(restart, 0.8, method=method, lead_speed=1.0)
  assert sent[-1] == pulse
  if method == STOP_REQ and change.get("stopping"):
    return  # see below
  args = dict(method=method, lead_speed=1.0) | change
  sent, lead = drive(restart, 1, lead=lead, **args)
  assert sent[0] == (False, args.get("accel", 0.6))
  assert off_count(sent) == 0
  assert off_count(drive(restart, 5, method=method, lead=lead, lead_speed=1.0)[0]) == 0


@pytest.mark.parametrize("off_time, frames", [(0.04, 2), (0.1, 5), (0.2, 10)])
def test_stop_req_pulse_holds_then_accelerates(off_time, frames):
  restart = CasperRestart()
  drive(restart, 3, method=STOP_REQ, off_time=off_time, stopping=True, accel=-0.97)
  sent, _ = drive(restart, 4, method=STOP_REQ, off_time=off_time, lead_speed=1.0)
  pulse = [i for i, (sending, _) in enumerate(sent) if sending]
  assert pulse == list(range(pulse[0], pulse[0] + frames))
  assert all(sent[i] == (STOP_REQ, -0.97) for i in pulse)
  assert sent[pulse[-1] + 1] == (0, 0.3) and sent[-1] == (0, 0.6)


@pytest.mark.parametrize("pause", [dict(stopping=True, accel=-0.02), dict(accel=0.0)], ids=str)
def test_stop_req_pulse_is_completed_when_the_request_pauses(pause):
  restart = stopped(method=STOP_REQ, off_time=0.1)
  args = dict(method=STOP_REQ, off_time=0.1, lead_speed=1.0)
  sent, lead = drive(restart, 0.34, **args)
  assert 0 < off_count(sent) < 5
  after, lead = drive(restart, 0.2, lead=lead, **(args | pause))
  assert off_count(sent + after) == 5
  assert after[-1] == (False, pause["accel"])
  assert off_count(drive(restart, 3, lead=lead, **args)[0]) == 0


def test_stop_req_pulse_decelerates_even_if_nothing_held_the_stop():
  restart = CasperRestart()
  drive(restart, 3, method=STOP_REQ, off_time=0.1, accel=0.0)
  sent, _ = drive(restart, 2, method=STOP_REQ, off_time=0.1, lead_speed=1.0)
  assert (STOP_REQ, -0.5) in sent


@pytest.mark.parametrize("method", [-1, 0, 3])
def test_unknown_method_does_nothing(method):
  assert off_count(drive(stopped(method=method), 5, method=method, lead_speed=1.0)[0]) == 0


def make_controller(monkeypatch, platform=CAR.HYUNDAI_CASPER, mode=CRUISE_OFF, pulse=55, stop_pulse=10):
  settings = {"CasperRestartMode": mode, "CasperRestartPulse": pulse, "CasperRestartStopReqPulse": stop_pulse, "HyundaiCameraSCC": 1}
  params = NS(get_int=lambda key: settings.get(key, 0), get_bool=lambda key: False, get_float=lambda key: 0.0)
  monkeypatch.setattr(carcontroller, "Params", lambda: params)
  cp = structs.CarParams(carFingerprint=platform, flags=int(HyundaiFlags.CAMERA_SCC), openpilotLongitudinalControl=True,
                         wheelbase=2.4, steerRatio=14.0)
  return carcontroller.CarController({Bus.pt: DBC}, cp)


def run(controller, seconds, *, enabled=True, state=LongState.pid, accel=0.6, lead=4.0, lead_speed=0.0, **out):
  """All SCC messages sent, as {address: data} per 20 ms, and the final lead distance."""
  frames = []
  car_state = structs.CarState(canValid=True, standstill=True, **out)
  car_state.cruiseState.available = True
  cs = NS(CP=controller.CP, out=car_state, is_metric=True, lkas11=None, mdps12=None, scc11={}, scc12={}, scc13=None, scc14={}, fca11=None,
          cruise_buttons=[0], paddle_button_prev=0, softHoldActive=0,
          modelV2=NS(frameId=1, position=NS(yStd=[0.1] * 33)))
  cc = structs.CarControl(enabled=enabled, longActive=enabled)
  cc.actuators.accel, cc.actuators.longControlState = accel, state
  hud = cc.hudControl
  hud.leadVisible, hud.leadRelSpeed, hud.leadDistanceBars, hud.setSpeed = True, lead_speed, 2, 15.0
  for _ in range(round(seconds * 100)):
    lead += lead_speed * 0.01
    hud.leadDistance = lead
    _, messages = controller.update(cc.as_reader(), cs, (controller.frame + 1) * 10_000_000)
    scc = {address: bytes(data) for address, data, _ in messages if address in SCC}
    if scc:
      frames.append(scc)
  return frames, lead


def signals(frames):
  parser = CANParser(DBC, [("SCC11", 50), ("SCC12", 50), ("SCC14", 50)], 0)
  decoded = []
  for i, frame in enumerate(frames):
    parser.update([(i + 1) * 20_000_000, [(address, data, 0) for address, data in frame.items()]])
    decoded.append(dict(parser.vl["SCC12"]) | {"mode14": parser.vl["SCC14"]["ACCMode"], "set": parser.vl["SCC11"]["VSetDis"]})
  return decoded


def restart_drive(monkeypatch, **kwargs):
  controller = make_controller(monkeypatch, **kwargs)
  run(controller, 3, state=LongState.stopping, accel=-0.5)
  return run(controller, 3, lead_speed=1.0)[0]


def test_controller_sends_off_then_on(monkeypatch):
  sent = signals(restart_drive(monkeypatch))
  off = [i for i, m in enumerate(sent) if m["ACCMode"] == 0]
  assert off == list(range(off[0], off[0] + len(off))) and len(off) in (27, 28)
  for i in off:
    assert (sent[i]["mode14"], sent[i]["set"], sent[i]["StopReq"], sent[i]["aReqRaw"], sent[i]["aReqValue"]) == (4, 0, 0, 0, 0)
  assert (sent[off[-1] + 1]["ACCMode"], sent[off[-1] + 1]["mode14"], sent[off[-1] + 1]["StopReq"]) == (1, 1, 0)
  assert sent[off[-1] + 1]["aReqRaw"] == pytest.approx(0.3, abs=0.011)
  assert sent[-1]["aReqRaw"] == pytest.approx(0.6, abs=0.011)


def test_off_messages_equal_a_real_cancel(monkeypatch):
  frames = restart_drive(monkeypatch)
  off = next(i for i, m in enumerate(signals(frames)) if m["ACCMode"] == 0)
  # The same moment, with cruise cancelled by the driver instead.
  controller = make_controller(monkeypatch, mode=0)
  run(controller, 3, state=LongState.stopping, accel=-0.5)
  before, lead = run(controller, off * 0.02, lead_speed=1.0)
  assert before == frames[:off]
  cancelled, _ = run(controller, 0.5, enabled=False, state=LongState.off, accel=0.0, lead=lead, lead_speed=1.0)
  assert cancelled == frames[off:off + 25]


@pytest.mark.parametrize("kwargs", [dict(mode=0), dict(platform=CAR.HYUNDAI_SONATA), dict(mode=2, platform=CAR.HYUNDAI_SONATA)], ids=str)
def test_off_by_default_and_only_for_the_gasoline_casper(monkeypatch, kwargs):
  baseline = restart_drive(monkeypatch, **(kwargs | dict(mode=0)))
  assert restart_drive(monkeypatch, **kwargs) == baseline
  assert all(m["ACCMode"] == 1 for m in signals(baseline))


def test_controller_sends_stop_req_then_accelerates_with_cruise_on(monkeypatch):
  sent = signals(restart_drive(monkeypatch, mode=STOP_REQ))
  pulse = [i for i, m in enumerate(sent) if m["StopReq"]]
  assert pulse == list(range(pulse[0], pulse[0] + 5))
  assert all((m["ACCMode"], m["mode14"]) == (1, 1) for m in sent)
  assert all(sent[i]["aReqRaw"] == sent[i]["aReqValue"] == pytest.approx(-0.5, abs=0.011) for i in pulse)
  assert sent[pulse[-1] + 1]["aReqRaw"] == pytest.approx(0.3, abs=0.011)
  assert sent[-1]["aReqRaw"] == pytest.approx(0.6, abs=0.011)


def test_method_can_be_changed_while_driving(monkeypatch):
  controller = make_controller(monkeypatch, mode=0)
  settings = {"CasperRestartMode": STOP_REQ, "CasperRestartStopReqPulse": 20, "HyundaiCameraSCC": 1}
  run(controller, 2, state=LongState.stopping, accel=-0.5)
  monkeypatch.setattr(carcontroller, "Params", lambda: NS(get_int=lambda key: settings.get(key, 0), get_bool=lambda key: False, get_float=lambda key: 0.0))
  run(controller, 2, state=LongState.stopping, accel=-0.5)
  sent = signals(run(controller, 3, lead_speed=1.0)[0])
  assert sum(m["StopReq"] for m in sent) == 10 and all(m["ACCMode"] == 1 for m in sent)


@pytest.mark.parametrize("mode, raw, used", [(1, 0, 0.05), (1, 55, 0.55), (1, 500, 1.0), (2, 0, 0.04), (2, 10, 0.1), (2, 500, 0.5)])
def test_setting_range(monkeypatch, mode, raw, used):
  controller = make_controller(monkeypatch, mode=mode, pulse=raw, stop_pulse=raw)
  run(controller, 0.02)
  assert controller.casper_restart_time == pytest.approx(used)
