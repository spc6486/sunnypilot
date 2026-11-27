"""
Lexus IS branch: tap-armed coast band on the set-speed (cruise) candidate of the longitudinal planner (setting
cruise_coast_band).

Upstream's cruise candidate asks for clip(v_cruise - v_ego, A_CRUISE_MIN, ACCEL_MAX): 1 m/s^2 per m/s of speed error, so a
1 mph cut of the set speed asks for -0.45 m/s^2 at once. On this car any request below -0.05 m/s^2 lets the PCM add friction
braking (the SDSU's BRAKE_STATUS 4), so a small set-speed tap brakes instead of coasting.

With the setting on, a driver cut of the set speed (the planner's capped carState.vCruise, the same value its target comes
from; whole km/h on this car, from DSU_CRUISE.SET_SPEED) of at most ARM_MAX_KPH, cumulative over consecutive cuts, arms the
band. A 1 mph tap is 1-2 km/h and a 2 mph cut 3-4 km/h, so every cut of up to 2 mph arms, 4 mph or more never does, and a
3 mph cut (4-5 km/h) arms only where it rounds to 4 km/h. While armed, the planner's target speed is the driver's set speed
(no forceDecel, speed-limit or smart-cruise target below it), and the speed is above it:
  - up to COAST_BAND above it, the request is no more negative than COAST_ACCEL (coasting, no braking permission);
  - beyond the band it falls at upstream's gain from COAST_ACCEL to upstream's floor, continuous at the band edge.
The target therefore differs from upstream's between 0.05 m/s and 1.12 m/s (2.5 mph) over: an armed cut of 3-4 km/h (every
2 mph cut, and a 3 mph cut that rounds to 4 km/h) starts in the taper and is shaped for nearly all of its slowdown.
A sequence of cuts that adds up to more than ARM_MAX_KPH, a planner target that is not the driver's set speed, or
ARM_TIMEOUT_CYCLES planner cycles armed, or a set-speed increase, block the band until the sequence ends. A sequence ends when
the overspeed has fallen to -COAST_ACCEL (0.05 m/s, where upstream's own request is no more negative than COAST_ACCEL) or
cruise has no set speed; after an increase with the car already at or below the new set speed that is the next cycle.
Disarmed or blocked, the candidate is upstream's: downhill speed holding, large set-speed cuts, forceDecel and
speed-limit/smart-cruise slowing are unchanged. Below the set speed nothing changes. The shaped target always lies between
upstream's target and 0, so the band can only reduce the braking the cruise candidate asks for; it never adds acceleration, and
the lead (MPC) and e2e candidates, which the planner takes the minimum of, are untouched. The jerk limit that follows in
get_cruise_accel is upstream's. Timing counts planner cycles, so process replay is deterministic.
"""
from openpilot.common.swaglog import cloudlog

MPH_TO_MS = 0.44704
KPH_TO_MS = 1. / 3.6          # as openpilot.common.constants.CV
DT_PLANNER = 0.05             # s per planner cycle (DT_MDL)
COAST_BAND = 1.5 * MPH_TO_MS  # m/s above the set speed in which the request stays at or above COAST_ACCEL
COAST_ACCEL = -0.05           # m/s^2: the most negative request inside the band (below it the PCM may brake)
ARM_MAX_KPH = 4.0             # km/h: largest cumulative driver cut of carState.vCruise that arms the band
ARM_TIMEOUT_CYCLES = int(30.0 / DT_PLANNER)  # an armed band disarms after this many planner cycles (30 s)
SET_SPEED_EPS_KPH = 0.01      # km/h: set-speed changes smaller than this are ignored
TARGET_EPS = 1e-3             # m/s: the planner's target equals the driver's set speed within this
UNSET_KPH = 250.              # carState.vCruise at or above this (V_CRUISE_UNSET 255) or <= 0 (-1, 0): no set speed
LOG_INTERVAL_CYCLES = 20      # lexus_is_coast_band at most once a second

IDLE, ARMED, BLOCKED = 0, 1, 2
STATE_NAMES = ("idle", "armed", "blocked")


def coast_band_target(target_accel: float, v_err: float, a_min: float) -> float:
  """The armed band's target. target_accel: upstream's clipped target; v_err = v_cruise - v_ego (m/s); a_min: upstream's
  floor (A_CRUISE_MIN)."""
  overspeed = -v_err
  if overspeed <= 0.:
    return target_accel
  if overspeed <= COAST_BAND:
    shaped = COAST_ACCEL
  else:
    shaped = max(COAST_ACCEL - (overspeed - COAST_BAND), a_min)
  # never more braking than upstream asks for (both values are <= 0 above the set speed)
  return max(target_accel, shaped)


class CoastBand:
  def __init__(self, enabled_fn=None):
    if enabled_fn is None:
      from openpilot.sunnypilot.lexus_is import features
      enabled_fn = lambda: features.enabled("cruise_coast_band")  # noqa: E731
    self._enabled_fn = enabled_fn
    self._enabled: bool | None = None
    self.state = IDLE
    self.set_speed_prev: float | None = None  # carState.vCruise, km/h
    self.set_speed = 0.                       # the planner's capped driver set speed, m/s
    self.ref = 0.                             # carState.vCruise before the first cut of the sequence, km/h
    self.armed_cycles = 0
    self.log_countdown = 0

  @property
  def armed(self) -> bool:
    return self.state == ARMED

  def enabled(self) -> bool:
    if self._enabled is None:
      self._enabled = bool(self._enabled_fn())
    return self._enabled

  def _set_state(self, state: int, cut: float = 0.) -> None:
    if state != self.state:
      self.state = state
      cloudlog.event("lexus_is_coast_band_arm", state=STATE_NAMES[state], cut=round(float(cut), 3))

  def observe_set_speed(self, v_cruise_kph: float, v_cruise_capped_kph: float) -> None:
    """Once per planner cycle before get_cruise_accel: carState.vCruise and the planner's capped value
    (min(carState.vCruise, V_CRUISE_MAX)), both km/h. The raw value only detects an unset set speed; cuts are measured on the
    capped value, which is what the planner targets."""
    if not self.enabled():
      return
    self.set_speed = v_cruise_capped_kph * KPH_TO_MS
    if v_cruise_kph <= 0. or v_cruise_kph >= UNSET_KPH:
      self.set_speed_prev = None
      self._set_state(IDLE)
      return
    prev = self.set_speed_prev
    self.set_speed_prev = v_cruise_capped_kph
    if prev is None:
      return
    if v_cruise_capped_kph < prev - SET_SPEED_EPS_KPH:
      if self.state == IDLE:
        self.ref = prev
        self.armed_cycles = 0
      cut = self.ref - v_cruise_capped_kph
      if self.state != BLOCKED:
        self._set_state(ARMED if cut <= ARM_MAX_KPH + SET_SPEED_EPS_KPH else BLOCKED, cut)
    elif v_cruise_capped_kph > prev + SET_SPEED_EPS_KPH and self.state != IDLE:
      # an increase ends shaping; a later cut gets a new allowance only once the car is down at the set speed
      self._set_state(BLOCKED)

  def apply(self, target_accel: float, v_cruise: float, v_ego: float, a_min: float) -> float:
    """In get_cruise_accel, on upstream's clipped target. v_cruise (the planner's target speed), v_ego in m/s."""
    if not self.enabled() or self.state == IDLE:
      return target_accel
    v_err = v_cruise - v_ego
    if -v_err <= -COAST_ACCEL + 1e-6:
      self._set_state(IDLE)  # the sequence is over: the car is at (or below) the target speed
      return target_accel
    if self.state == BLOCKED:
      return target_accel
    self.armed_cycles += 1
    if abs(v_cruise - self.set_speed) > TARGET_EPS or self.armed_cycles > ARM_TIMEOUT_CYCLES:
      self._set_state(BLOCKED)  # forceDecel / speed-limit / smart-cruise target below the set speed, or timed out
      return target_accel
    shaped = coast_band_target(target_accel, v_err, a_min)
    if shaped != target_accel:
      if self.log_countdown <= 0:
        self.log_countdown = LOG_INTERVAL_CYCLES
        cloudlog.event("lexus_is_coast_band", v_err=round(float(v_err), 3), upstream=round(float(target_accel), 3),
                       target=round(float(shaped), 3))
      self.log_countdown -= 1
    return shaped


_instance: CoastBand | None = None


def instance() -> CoastBand:
  global _instance
  if _instance is None:
    _instance = CoastBand()
  return _instance


def observe_set_speed(v_cruise_kph: float, v_cruise_capped_kph: float) -> None:
  instance().observe_set_speed(v_cruise_kph, v_cruise_capped_kph)


def apply(target_accel: float, v_cruise: float, v_ego: float, a_min: float) -> float:
  return instance().apply(target_accel, v_cruise, v_ego, a_min)
