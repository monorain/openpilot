import math
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.selfdrive.controls.lib.longitudinal_standstill_gap import StandstillGap, clamp_extra
from openpilot.selfdrive.controls.tests.test_longitudinal_gap_recovery import load_mpc_update

KPH = 1 / 3.6
NO_LEAD = SimpleNamespace(status=False, radar=False, radarTrackId=-1, dRel=0., vLead=0., vRel=0., aLeadK=0., aLeadTau=1.5, modelProb=0.)


def lead_car(speed, rel=0., accel=0., distance=10.):
  return SimpleNamespace(status=True, radar=True, radarTrackId=7, dRel=distance, vLead=speed, vRel=rel, aLeadK=accel, aLeadTau=1.5, modelProb=1.)


def run(gap, lead, speeds, seconds, *, extra=1., enabled=True):
  for _ in range(max(1, round(seconds / .05))):
    margins = gap.margins(extra=extra, enabled=enabled, dt=.05, leads=(lead, NO_LEAD), lead_speeds=(np.asarray(speeds), np.full(len(speeds), 30.)))
  return margins[:, 0]


def test_extra_follows_the_predicted_lead_speed():
  margins = run(StandstillGap(), lead_car(0.), [40 * KPH, 15 * KPH, 10 * KPH, 5 * KPH, 0.], 2.)
  np.testing.assert_allclose(margins, [0., 0., .5, 1., 1.], atol=1e-6)


def test_extra_enters_gradually_and_ends_soon_after_the_lead_leaves():
  gap = StandstillGap()
  assert run(gap, lead_car(0.), [0.], .05)[0] == pytest.approx(.025)
  assert run(gap, lead_car(0., rel=.15), [0.], 3.)[0] == pytest.approx(1.)  # radar noise while standing
  assert run(gap, lead_car(.8, rel=.8), [.8], .5)[0] == pytest.approx(0., abs=1e-9)


@pytest.mark.parametrize("change", [{"enabled": False}, {"extra": 0.}, {"extra": -50.}, {"extra": math.nan}])
def test_no_extra_when_off(change):
  assert np.all(run(StandstillGap(), lead_car(0.), [0., 0.], 3., **change) == 0.)


def test_no_extra_without_a_lead_or_with_bad_values():
  gap = StandstillGap()
  run(gap, lead_car(0.), [0.], 3.)
  assert np.all(run(gap, NO_LEAD, [0.], .05) == 0.)
  assert run(gap, lead_car(0.), [0.], .05)[0] == pytest.approx(.025)  # a new lead starts from nothing
  assert np.all(run(gap, lead_car(0., rel=math.nan), [0.], 3.) == 0.)
  assert np.all(run(gap, lead_car(0.), [math.nan], 3.) == 0.)
  assert clamp_extra(99.) == 3.


@pytest.fixture
def mpc_class():
  return load_mpc_update(Path(__file__).resolve().parents[1] / 'lib/longitudinal_mpc_lib/long_mpc.py')


def planned(mpc_class, lead, *, speed, extra, first=True, gap_enabled=True, use_gap=True, reset=False):
  radar = SimpleNamespace(leadOne=lead if first else NO_LEAD, leadTwo=NO_LEAD if first else lead)
  carrot = SimpleNamespace(leadAccelResponse=0, myDrivingMode=3, jerk_factor=.5, comfort_brake=2.4, stop_distance=6., stop_distance_extra=extra,
                           mode='acc', v_cruise=30., stop_dist=1000., trafficStopDistanceAdjust=0., lane_change_active=False, get_T_FOLLOW=lambda *args: .9)
  mpc, gap = mpc_class(), StandstillGap() if use_gap else None
  mpc.set_accel_limits(-1.2, 2.)
  mpc.set_cur_state(speed, 0.)
  for _ in range(60):
    mpc.update(carrot, reset, radar, 30., *(np.zeros(13) for _ in range(4)), lead_gap_enabled=gap_enabled, lead_track_frames=(20, 20), standstill_gap=gap)
  return mpc


@pytest.mark.parametrize("first", [True, False])
def test_planner_keeps_more_distance_to_a_standing_lead_only(mpc_class, first):
  off = planned(mpc_class, lead_car(0., distance=5.), speed=1., extra=0., first=first)
  on = planned(mpc_class, lead_car(0., distance=5.), speed=1., extra=1.5, first=first)
  np.testing.assert_allclose(off.params[:, 2] - on.params[:, 2], 1.5)
  np.testing.assert_array_equal(np.delete(off.params, 2, axis=1), np.delete(on.params, 2, axis=1))
  assert on.desired_distance - off.desired_distance == pytest.approx(1.5)
  assert on.source == off.source == ('lead0' if first else 'lead1')


@pytest.mark.parametrize("lead,speed,kwargs", [
  (lead_car(60 * KPH, distance=25.), 60 * KPH, {}),              # following at speed
  (lead_car(1.5, rel=1.5, distance=5.), 0., {}),                 # the lead has left
  (lead_car(0., distance=8.), 1., {"gap_enabled": False}),       # gas pedal or lane change
  (lead_car(0., distance=8.), 1., {"reset": True}),              # not in control
])
def test_planner_is_unchanged_otherwise(mpc_class, lead, speed, kwargs):
  off = planned(mpc_class, lead, speed=speed, extra=0., use_gap=False, **kwargs)
  on = planned(mpc_class, lead, speed=speed, extra=3., **kwargs)
  np.testing.assert_array_equal(off.params, on.params)
  np.testing.assert_array_equal(off.yref, on.yref)


def test_braking_lead_is_answered_before_it_stands(mpc_class):
  lead = lead_car(16 * KPH, rel=-1., accel=-3., distance=6.)
  off, on = (planned(mpc_class, lead, speed=20 * KPH, extra=e) for e in (0., 1.))
  more = off.params[:, 2] - on.params[:, 2]
  assert more[0] == 0. and more[-1] > .5 and np.all(np.diff(more) >= 0.)
