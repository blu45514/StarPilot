"""Temporary steering output pauses, independent of driver authorization."""

from dataclasses import dataclass
import math

from openpilot.common.constants import CV
from openpilot.starpilot.saved_source import read_saved

KEYS = ('PauseLateralSpeed', 'PauseLateralOnSignal', 'LateralResumeDelay')


@dataclass(frozen=True)
class PauseSettings:
  speed_mps: float = 0.0
  signal_only: bool = False
  delay_s: float = 0.0
  # Driver-turn pause: while the driver torque fights the assistance,
  # pause steering output until the fight has been gone for
  # angle_resume_s. Fighting means opposing the turn direction at
  # angle_deg (calibrated) or opposing the applied steering torque at
  # any angle. Helping (same-sign) driver torque never pauses.
  # Hard-coded for now (no registered tunable params); 0 deg disables
  # the angle path.
  angle_deg: float = 15.0
  angle_resume_s: float = 0.2


def read_settings(params) -> PauseSettings | None:
  values = {key: read_saved(params, key, 128) for key in (*KEYS, 'IsMetric')}
  if not all(readable for _, readable in values.values()):
    return None
  try:
    speed_raw = values[KEYS[0]][0]
    speed = float(b'0' if speed_raw is None else speed_raw)
    signal = values[KEYS[1]][0]
    delay_raw = values[KEYS[2]][0]
    delay = float(b'0' if delay_raw is None else delay_raw)
    metric = values['IsMetric'][0]
    if (signal not in (None, b'0', b'1') or metric not in (None, b'0', b'1') or
        not math.isfinite(speed) or not 0 <= speed <= 100 or not math.isfinite(delay) or not 0 <= delay <= 5):
      return None
    return PauseSettings(speed * (CV.KPH_TO_MS if metric == b'1' else CV.MPH_TO_MS), signal == b'1', delay)
  except (ValueError, OverflowError):
    return None


class LateralPause:
  def __init__(self, settings: PauseSettings | None, params=None):
    self.settings = settings or PauseSettings()
    self.params = params
    self._refresh_ns = 0
    self._drive_id = 0
    self.reset()

  def reset(self) -> None:
    self._blinker = False
    self._minimum = math.inf
    self._release_ns = 0
    self._last_ns = 0
    self._angle_paused = False
    self._angle_release_ns = 0
    self._applied_pause = False

  def refresh(self, now_ns: int) -> None:
    if self.params is not None and (now_ns < self._refresh_ns or now_ns - self._refresh_ns >= 1_000_000_000):
      self.apply_settings(read_settings(self.params))
      self._refresh_ns = now_ns

  def apply_settings(self, settings: PauseSettings | None) -> None:
    if settings is not None and settings != self.settings:
      self.reset()
      self.settings = settings

  def allowed(self, cs, *, now_ns: int, source_ns: int, drive_id: int | None = None,
              steering_angle_deg: float | None = None, steering_torque_eps: float | None = None,
              applied_torque: float | None = None) -> bool:
    self.refresh(now_ns)
    if now_ns < self._last_ns:
      self.reset()
      return False
    self._last_ns = now_ns
    if drive_id is not None:
      if drive_id <= 0:
        return False
      if drive_id != self._drive_id:
        self.reset()
        self._drive_id = drive_id
        self._last_ns = now_ns
    if (not cs.canValid or cs.canTimeout or not math.isfinite(cs.vEgo) or
        not 0 < source_ns <= now_ns or now_ns - source_ns > 250_000_000):
      self._angle_release_ns = 0
      return False
    speed_allowed = True
    if self.settings.speed_mps > 0:
      signal = bool(cs.leftBlinker or cs.rightBlinker)
      if signal:
        self._minimum = min(self._minimum, cs.vEgo) if self._blinker else cs.vEgo
        self._release_ns = 0
      elif self._blinker:
        self._release_ns = now_ns
      self._blinker = signal
      delayed = (self.settings.signal_only and self._release_ns > 0 and
                 self._minimum < self.settings.speed_mps / 2 and
                 now_ns - self._release_ns < self.settings.delay_s * 1e9)
      speed_allowed = bool((cs.vEgo >= self.settings.speed_mps or self.settings.signal_only and not signal) and not delayed)
    else:
      self._blinker = False
      self._minimum = math.inf
      self._release_ns = 0
    angle_allowed = True
    if self.settings.angle_deg > 0:
      # Driver fighting the assistance, two ways:
      # 1. Against the turn direction at large calibrated angle.
      # 2. Against the applied steering torque at any angle (the driver
      #    turns one way while AOL unwinds the other; angle-sign alone
      #    misses this entirely - in drive logs it accounted for every
      #    long fight episode). Helping torque (same sign as the angle;
      #    ~98% of real pressed-and-turned samples) must never pause, or
      #    the driver has to complete every tight turn unaided. Without
      #    an analog torque sample, path 1 falls back to angle+pressed.
      pressed = bool(getattr(cs, 'steeringPressed', False))
      fight_angle = (steering_angle_deg is not None and math.isfinite(steering_angle_deg) and
                     abs(steering_angle_deg) >= self.settings.angle_deg and pressed and
                     (steering_torque_eps is None or not math.isfinite(steering_torque_eps) or
                      steering_torque_eps * steering_angle_deg < 0))
      fight_applied = (applied_torque is not None and math.isfinite(applied_torque) and abs(applied_torque) > 0.1 and
                       pressed and steering_torque_eps is not None and math.isfinite(steering_torque_eps) and
                       steering_torque_eps * applied_torque < 0)
      if fight_angle or fight_applied:
        self._angle_paused = True
        self._angle_release_ns = 0
        self._applied_pause = self._applied_pause or fight_applied
      elif self._angle_paused:
        # An applied-torque pause stays latched until the driver releases
        # the wheel: applied torque is ~0 while paused, so the fight
        # signal alone would resume into 200 ms re-engagement pulses
        # for as long as the driver keeps opposing.
        if self._applied_pause and pressed:
          self._angle_release_ns = 0
        elif self._angle_release_ns == 0:
          self._angle_release_ns = now_ns
        elif now_ns - self._angle_release_ns >= self.settings.angle_resume_s * 1e9:
          self._angle_paused = False
          self._applied_pause = False
          self._angle_release_ns = 0
      angle_allowed = not self._angle_paused
    return bool(speed_allowed and angle_allowed)
