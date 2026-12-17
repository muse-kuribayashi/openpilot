# Muse Pilot X for N-BOX (unproven personal prototype)

Personal, unproven prototype based on openpilot 1.0 for one Honda N-BOX JF3.

Longitudinal control is chosen at startup only, never switched while driving:

- Default (alpha longitudinal OFF): lateral only, stock ACC/CMBS left alone.
- Alpha longitudinal ON (upstream warning toggle, non-release only):
  openpilot controls longitudinal at all speeds for that whole drive, with
  the personality locked to relaxed and a nominal 3.0 s following time on
  this car. The radar is disabled, so CMBS (automatic braking and the stock
  forward collision warning) is off for that drive, and stock ACC does not
  come back by disengaging. Stop-and-go here means following a lead car to
  a stop and resuming when the plan clears; it is not traffic-light control,
  and it is unproven on the real car.

Safety limits are unchanged and the N-BOX gas ceiling stays at 1300. Not
tested on a real car in this form. Do not install this on your car. See
LICENSE; openpilot is not a product and comes with no warranty.
