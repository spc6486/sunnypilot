import numpy as np
import pytest

from openpilot.sunnypilot.lexus_is import coast_band, features
from openpilot.sunnypilot.lexus_is.coast_band import (ARM_MAX_KPH, ARM_TIMEOUT_CYCLES, ARMED, BLOCKED, COAST_ACCEL,
                                                     COAST_BAND, IDLE, MPH_TO_MS, CoastBand, coast_band_target)
from openpilot.selfdrive.controls.lib import longitudinal_planner as lp

A_MIN = lp.A_CRUISE_MIN
MPH_TO_KPH = 1.609344
DT = 0.05


def upstream_target(v_err):
  return float(np.clip(v_err, lp.A_CRUISE_MIN, lp.ACCEL_MAX))


def upstream_cruise_accel(v_cruise, v_ego, a_prev, dt):
  # get_cruise_accel at sunnypilot master 6732fcc5, verbatim
  target_accel = np.clip(v_cruise - v_ego, lp.A_CRUISE_MIN, lp.ACCEL_MAX)
  j_cruise = np.interp(v_ego, lp.J_CRUISE_BP, lp.J_CRUISE_VALS)
  return float(np.clip(target_accel, a_prev - j_cruise * dt, a_prev + j_cruise * dt))


@pytest.fixture
def band(monkeypatch):
  def make(on):
    cb = CoastBand(enabled_fn=lambda: on)
    monkeypatch.setattr(coast_band, "_instance", cb)
    return cb
  return make


def kph(mph):
  # the IS reports carState.vCruise from DSU_CRUISE.SET_SPEED in whole km/h (the PCM's rounding is UNKNOWN; nearest assumed —
  # the band's arming is defined on the km/h value itself, so the rounding only moves which 3 mph cuts arm)
  return float(round(mph * MPH_TO_KPH))


def set_mph(mph):
  coast_band.observe_set_speed(kph(mph), min(kph(mph), lp.V_CRUISE_MAX))


def v_set(mph):
  return min(kph(mph), lp.V_CRUISE_MAX) * coast_band.KPH_TO_MS


def test_setting_defaults_on():
  assert features.DEFAULTS["cruise_coast_band"] is True


def test_upstream_constants_unchanged():
  # the band is defined against these; a change upstream must be looked at
  assert lp.A_CRUISE_MIN == -0.5
  assert lp.J_CRUISE_VALS == [1.6, 1.2, 0.8, 0.6] and lp.J_CRUISE_BP == [0., 10.0, 25., 40.]


@pytest.mark.parametrize("on", [False, True])
def test_unarmed_is_upstream(band, on):
  # off, or on without a set-speed cut (e.g. downhill overspeed): upstream exactly
  cb = band(on)
  set_mph(70)
  set_mph(70)
  assert not cb.armed
  for v_ego in (5., 15., 25., 31.):
    for v_cruise in np.arange(v_ego - 6., v_ego + 6., 0.05):
      for a_prev in (-0.6, -0.2, 0., 0.4, 1.2):
        assert lp.get_cruise_accel(v_cruise, v_ego, a_prev, DT) == upstream_cruise_accel(v_cruise, v_ego, a_prev, DT)


def test_off_never_arms(band):
  cb = band(False)
  set_mph(70)
  set_mph(69)
  assert cb.state == IDLE


@pytest.mark.parametrize("start", range(30, 86))
@pytest.mark.parametrize("cuts", [[1], [1, 1], [2], [1, 1, 1], [3], [5], [10]])
def test_arming_whole_kph_at_every_set_speed(band, start, cuts):
  cb = band(True)
  s = start
  set_mph(s)
  for c in cuts:
    s -= c
    set_mph(s)
  cut_kph = kph(start) - kph(s)
  assert cb.state == (ARMED if cut_kph <= ARM_MAX_KPH else BLOCKED)
  if sum(cuts) <= 2:
    assert cb.state == ARMED     # every cut of up to 2 mph arms
  if sum(cuts) >= 4:
    assert cb.state == BLOCKED   # 4 mph and more never arms


def test_blocked_sequence_stays_blocked(band):
  # 70 -> 65 in 1 mph taps: blocked from the third tap on, also for the taps after it
  cb = band(True)
  set_mph(70)
  states = []
  for s in (69, 68, 67, 66, 65):
    set_mph(s)
    states.append(cb.state)
  assert states == [ARMED, ARMED, BLOCKED, BLOCKED, BLOCKED]
  # blocked: upstream's target
  assert coast_band.apply(upstream_target(-1.0), v_set(65), v_set(65) + 1.0, A_MIN) == upstream_target(-1.0)
  # the sequence ends when the car is down at the set speed; a new tap arms again
  assert coast_band.apply(upstream_target(-0.04), v_set(65), v_set(65) + 0.04, A_MIN) == upstream_target(-0.04)
  assert cb.state == IDLE
  set_mph(64)
  assert cb.state == ARMED


@pytest.mark.parametrize("unset", [255., -1., 0.])
def test_unset_set_speed_does_not_arm(band, unset):
  cb = band(True)
  coast_band.observe_set_speed(unset, min(unset, lp.V_CRUISE_MAX))
  set_mph(70)
  assert cb.state == IDLE
  set_mph(69)
  assert cb.state == ARMED
  coast_band.observe_set_speed(unset, min(unset, lp.V_CRUISE_MAX))
  assert cb.state == IDLE


def test_increase_blocks_until_at_set_speed(band):
  cb = band(True)
  set_mph(70)
  set_mph(69)
  assert cb.armed
  set_mph(70)
  assert cb.state == BLOCKED
  vc = v_set(70)
  # car already below the new set speed: the sequence ends on the next cycle
  assert coast_band.apply(upstream_target(0.2), vc, vc - 0.2, A_MIN) == upstream_target(0.2)
  assert cb.state == IDLE


def test_increase_during_large_overspeed_gives_no_fresh_allowance(band):
  # 70 -5 (blocked), +1, -1 while still ~5 mph over: stays blocked, upstream's target
  cb = band(True)
  set_mph(70)
  set_mph(65)
  set_mph(66)
  set_mph(65)
  assert cb.state == BLOCKED
  vc = v_set(65)
  assert coast_band.apply(upstream_target(-1.0), vc, vc + 1.0, A_MIN) == upstream_target(-1.0)


def test_increase_while_idle_logs_nothing(band, monkeypatch):
  events = []
  monkeypatch.setattr(coast_band.cloudlog, "event", lambda name, **k: events.append(name), raising=False)
  cb = band(True)
  set_mph(70)
  set_mph(71)
  assert cb.state == IDLE and events == []


def test_disarm_near_set_speed_and_continuity(band):
  cb = band(True)
  set_mph(70)
  set_mph(69)
  vc = v_set(69)
  assert coast_band.apply(upstream_target(-0.3), vc, vc + 0.3, A_MIN) == COAST_ACCEL
  # at 0.05 m/s over, upstream's own request equals the coast request: disarm, upstream from here on
  assert coast_band.apply(upstream_target(-0.05), vc, vc + 0.05, A_MIN) == upstream_target(-0.05)
  assert cb.state == IDLE
  assert upstream_target(-0.05) == pytest.approx(COAST_ACCEL)


def test_disarm_on_timeout(band):
  cb = band(True)
  set_mph(70)
  set_mph(69)
  vc = v_set(69)
  for _ in range(ARM_TIMEOUT_CYCLES):
    assert coast_band.apply(upstream_target(-0.3), vc, vc + 0.3, A_MIN) == COAST_ACCEL
  assert coast_band.apply(upstream_target(-0.3), vc, vc + 0.3, A_MIN) == upstream_target(-0.3)
  assert cb.state == BLOCKED
  set_mph(68)  # a further tap in the same sequence does not re-arm
  assert cb.state == BLOCKED


@pytest.mark.parametrize("planner_target", [0.0, "below"])
def test_target_below_set_speed_is_upstream(band, planner_target):
  # forceDecel (v_cruise 0) or a speed-limit / smart-cruise target below the driver's set speed: upstream, blocked for the
  # rest of the sequence (a target that comes and goes does not give a fresh allowance)
  cb = band(True)
  set_mph(70)
  set_mph(69)
  vc = 0.0 if planner_target == 0.0 else v_set(69) - 0.3
  v_ego = v_set(69) + 0.3
  assert coast_band.apply(upstream_target(vc - v_ego), vc, v_ego, A_MIN) == upstream_target(vc - v_ego)
  assert cb.state == BLOCKED
  set_mph(68)
  assert cb.state == BLOCKED
  vc = v_set(68)
  assert coast_band.apply(upstream_target(-0.3), vc, vc + 0.3, A_MIN) == upstream_target(-0.3)


def test_capped_set_speed(band):
  # above V_CRUISE_MAX the planner targets the capped value: cuts above the cap do not arm; a cut onto the cap is measured
  # from the cap
  cb = band(True)
  coast_band.observe_set_speed(153., lp.V_CRUISE_MAX)
  coast_band.observe_set_speed(150., lp.V_CRUISE_MAX)
  assert cb.state == IDLE
  coast_band.observe_set_speed(147., lp.V_CRUISE_MAX - 2)
  assert cb.armed
  vc = (lp.V_CRUISE_MAX - 2) * coast_band.KPH_TO_MS
  assert coast_band.apply(upstream_target(-0.3), vc, vc + 0.3, A_MIN) == COAST_ACCEL


def test_armed_below_set_speed_unchanged(band):
  band(True)
  set_mph(70)
  set_mph(69)
  vc = v_set(69)
  for v_err in np.arange(0.06, 10., 0.01):
    assert coast_band.apply(upstream_target(v_err), vc, vc - v_err, A_MIN) == upstream_target(v_err)


def test_shape_values():
  def t(over_mph):
    v_err = -over_mph * MPH_TO_MS
    return coast_band_target(upstream_target(v_err), v_err, A_MIN)
  assert t(0.05) == pytest.approx(-0.05 * MPH_TO_MS)   # tiny overspeed: upstream's own request is gentler than the band
  assert t(0.5) == COAST_ACCEL
  assert t(1.0) == COAST_ACCEL                          # one tap coasts
  assert t(1.5) == pytest.approx(COAST_ACCEL)           # band edge
  assert t(2.0) == pytest.approx(COAST_ACCEL - (2.0 - 1.5) * MPH_TO_MS)
  assert t(3.0) == A_MIN
  assert t(10.0) == A_MIN


def test_bounds_and_continuity():
  prev = None
  for v_err in np.arange(-10., 0., 0.001):
    up = upstream_target(v_err)
    shaped = coast_band_target(up, v_err, A_MIN)
    assert up <= shaped <= 0.  # only ever less braking than upstream, never acceleration above the set speed
    if prev is not None:
      assert abs(shaped - prev) <= 0.001 + 1e-9  # continuous, slope at most upstream's gain of 1
    prev = shaped
  edge = -COAST_BAND
  assert coast_band_target(upstream_target(edge - 1e-6), edge - 1e-6, A_MIN) == pytest.approx(COAST_ACCEL, abs=1e-5)


def test_jerk_limit_still_applies(band):
  band(True)
  set_mph(70)
  set_mph(69)
  # from a braking request, an armed 1 mph overspeed releases toward the band at upstream's jerk limit
  v_ego = v_set(69) + 1.0 * MPH_TO_MS
  a = lp.get_cruise_accel(v_set(69), v_ego, -0.45, DT)
  j = np.interp(v_ego, lp.J_CRUISE_BP, lp.J_CRUISE_VALS)
  assert a == pytest.approx(-0.45 + j * DT)


def closed_loop(cuts_mph, start=70, steps=800, tap_gap=10):
  # flat road, the car follows the request exactly (no lag); taps tap_gap cycles apart from cycle 20
  s = start
  set_mph(s)
  v, a = v_set(s), 0.
  trace = []
  taps = {20 + i * tap_gap: c for i, c in enumerate(cuts_mph)}
  for i in range(steps):
    if i in taps:
      s -= taps[i]
    set_mph(s)
    a = lp.get_cruise_accel(v_set(s), v, a, DT)
    trace.append(a)
    v += a * DT
  return np.array(trace), v, s


@pytest.mark.parametrize("start", [35, 55, 70, 80])
def test_one_tap_down_coasts(band, start):
  cb = band(True)
  trace, v, s = closed_loop([1], start)
  assert trace.min() >= COAST_ACCEL - 1e-12
  assert cb.state == IDLE and abs(v - v_set(s)) < 0.06


@pytest.mark.parametrize("cuts", [[5], [10], [4]])
def test_large_single_cut_is_upstream(band, cuts):
  band(True)
  trace_on, _, _ = closed_loop(cuts)
  band(False)
  trace_off, _, _ = closed_loop(cuts)
  assert np.array_equal(trace_on, trace_off)


def test_stepped_large_cut_upstream_after_block(band):
  # 70 -> 65 in five 1 mph taps 0.5 s apart: the band shapes only before the third tap, upstream from the third tap on
  band(True)
  trace_on, _, _ = closed_loop([1] * 5)
  band(False)
  trace_off, _, _ = closed_loop([1] * 5)
  assert np.array_equal(trace_on[:20], trace_off[:20])
  assert trace_on.min() == trace_off.min() == A_MIN


def test_log_rate_limited(band, monkeypatch):
  events = []
  monkeypatch.setattr(coast_band.cloudlog, "event", lambda name, **k: events.append((name, k)), raising=False)
  band(True)
  set_mph(70)
  set_mph(69)
  vc = v_set(69)
  for _ in range(100):  # 5 s at 20 Hz inside the band
    coast_band.apply(upstream_target(-0.5), vc, vc + 0.5, A_MIN)
  band_events = [k for n, k in events if n == "lexus_is_coast_band"]
  assert len(band_events) == 5
  assert band_events[0] == {"v_err": -0.5, "upstream": -0.5, "target": COAST_ACCEL}
  assert [k["state"] for n, k in events if n == "lexus_is_coast_band_arm"] == ["armed"]
