-- Drives a DeltaGlider through a range of angles of attack so the module's
-- aerodynamic check can compare the vehicle profile against what Orbiter
-- actually computes.
--
-- Development tool, not part of the shipped add-on.

local v = vessel.get_focusinterface()

oapi.set_tacc(4)

-- RCS must be armed for rotation: with RCSMODE OFF the prograde hold has no
-- authority and the vessel keeps whatever attitude the scenario gave it.
v:set_rcsmode(RCSMODE.ROT)
v:set_adcmode(ADCMODE.ON)

-- Point along the velocity vector first, so sideslip is near zero. The profile
-- table is generated for zero sideslip and any comparison at high slip is
-- measuring the fin, not the wing.
v:set_navmode(NAVMODE.PROGRADE)
proc.wait_simdt(40)

-- Release the attitude hold before touching the elevator. KILLROT actively
-- cancels the rotation the elevator is trying to produce, which pins the
-- vehicle at trim and makes the sweep look like it did nothing.
v:toggle_navmode(NAVMODE.PROGRADE)
v:set_rcsmode(RCSMODE.OFF)
proc.wait_simdt(5)

-- Sweep the elevator upwards to walk the trim angle of attack across the range
-- the entry guidance will use. Each hold is long enough for the short-period
-- oscillation to settle.
local levels = {0.0, 0.15, 0.3, 0.45, 0.6, 0.8, 1.0, 0.7, 0.4, 0.15, 0.0, -0.2}
for _, level in ipairs(levels) do
  v:set_adclevel(AIRCTRL.ELEVATOR, level)
  proc.wait_simdt(12)
end

v:set_adclevel(AIRCTRL.ELEVATOR, 0.0)
