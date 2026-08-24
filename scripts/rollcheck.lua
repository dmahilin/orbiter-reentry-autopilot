-- Measures DeltaGlider roll authority.
--
-- Development tool, not part of the shipped add-on.
--
-- The bank rate limit in the vehicle profile is a claim that the vehicle can
-- follow the commanded roll. This script steps the ailerons at a sequence of
-- deflections while the vehicle descends through a wide range of dynamic
-- pressure, so roll acceleration can be plotted against dynamic pressure and
-- the aileron and RCS regions of authority can be separated.

local v = vessel.get_focusinterface()

oapi.set_tacc(4)

-- Line up with the airflow first. Sideslip changes the fin loading and would
-- contaminate the roll response.
v:set_rcsmode(RCSMODE.ROT)
v:set_adcmode(ADCMODE.ON)
v:set_navmode(NAVMODE.PROGRADE)
proc.wait_simdt(40)

-- RCS off for the aileron measurement: with rotation jets armed the attitude
-- autopilot and the ailerons fight each other and neither authority is
-- measurable on its own.
v:toggle_navmode(NAVMODE.PROGRADE)
v:set_rcsmode(RCSMODE.OFF)
proc.wait_simdt(5)

-- Alternating steps rather than a ramp: each reversal gives a clean step
-- response from a known roll rate, and the alternation keeps the vehicle from
-- rolling away to an attitude where the measurement means nothing.
local levels = {0.25, -0.25, 0.5, -0.5, 1.0, -1.0, 0.5, -0.5, 1.0, -1.0}
for _, level in ipairs(levels) do
  v:set_adclevel(AIRCTRL.AILERON, level)
  proc.wait_simdt(8)
end

v:set_adclevel(AIRCTRL.AILERON, 0.0)
proc.wait_simdt(10)
