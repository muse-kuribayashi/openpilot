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
NBOX_T_FOLLOW = 3.0  # s, nominal; stop distance comes on top in the MPC


def nbox_openpilot_longitudinal(CP):
  return CP.carFingerprint == NBOX_CAR_FINGERPRINT and CP.openpilotLongitudinalControl
