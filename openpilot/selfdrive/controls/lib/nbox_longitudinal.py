"""Muse Pilot X: N-BOX longitudinal flavour, in one place.

Only when openpilot itself controls longitudinal on the N-BOX: the
personality is locked to relaxed (selfdrived, the source, so the MPC
weights, accel boost and HUD bars all agree) and the planner asks the MPC
for a 3.0 s following time instead of the stock 1.45 s. With stock ACC
(alpha OFF) or on any other car nothing here applies, so the warning-only
plan and other cars keep the stock values. Safety limits, the gas table
and the 6.0 m stop distance are not touched.
"""

NBOX_CAR_FINGERPRINT = "HONDA_NBOX_2G"  # opendbc CAR.HONDA_NBOX_2G
NBOX_T_FOLLOW = 3.0  # s, legacy uniform value (superseded below)
# Drive+3 (2026-12-23 night, Mo request): personality following times.
# THW at 70 km/h = T_FOLLOW + STOP_DISTANCE/v = T_FOLLOW + 0.31 s, so
# relaxed lands on Mo's 2.65 s anchor (route 94 median headway was
# 3.27 s with the uniform 3.0 s). STOP_DISTANCE and danger-zone cost
# are untouched.
NBOX_T_FOLLOW_BY_PERSONALITY = {
  "relaxed": 2.34,     # THW ~2.65 s at 70 km/h
  "standard": 2.00,    # THW ~2.31 s
  "aggressive": 1.65,  # THW ~1.96 s
}


def nbox_t_follow(personality, v_ego=None):
  from openpilot.selfdrive.controls.lib.mpx_tune import tune_slewed as _tune_slewed
  base = NBOX_T_FOLLOW_BY_PERSONALITY.get(str(personality), 2.34) + _tune_slewed("TFollowOffset", 0.05)
  # Drive+7 Table B (Neon round-4): aggressive 1.65 s is fine at/below
  # 70 km/h but tight at 80-100; ramp to 1.85 s at 100 km/h so THW
  # stays ~2.0 s. Other personalities are speed-independent.
  if str(personality) == "aggressive" and v_ego is not None:
    v_kph = v_ego * 3.6
    if v_kph > 70.0:
      base += 0.20 * min((v_kph - 70.0) / 30.0, 1.0)
  return base


def nbox_openpilot_longitudinal(CP):
  return CP.carFingerprint == NBOX_CAR_FINGERPRINT and CP.openpilotLongitudinalControl
