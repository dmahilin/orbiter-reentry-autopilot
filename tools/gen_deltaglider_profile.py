#!/usr/bin/env python3
"""Generates the DeltaGlider vehicle profile from Orbiter's own vessel source.

DeltaGlider ships as an SDK sample, so its aerodynamic coefficients are not
something to measure with a stopwatch: they are literal tables and formulas in
Orbitersdk/samples/DeltaGlider/DeltaGlider.cpp, evaluated by the same Orbiter
core that flies the vessel. This script reproduces those formulas exactly so the
profile can be regenerated and checked rather than trusted.

Provenance of every input is cited inline. Nothing here is estimated.

Usage:
    python tools/gen_deltaglider_profile.py > config/vehicles/DeltaGlider.cfg
"""

import math
import textwrap

# --- Inputs transcribed from Orbiter 2024, build 2024-12-31 -------------------

# DeltaGlider.cpp:1052
#   hwing = CreateAirfoil3(LIFT_VERTICAL, _V(0,0,-0.3), VLiftCoeff, 0, 5, 90, 1.5)
# VesselAPI.h documents the trailing arguments as chord, wing area, aspect ratio.
WING_AREA = 90.0
WING_ASPECT = 1.5

# DeltaGlider.cpp:1055
#   CreateAirfoil3(LIFT_HORIZONTAL, _V(0,0,-4), HLiftCoeff, 0, 5, 15, 1.5)
FIN_AREA = 15.0
FIN_ASPECT = 1.5

# DeltaGlider.cpp:107-127, VLiftCoeff
VLIFT_AOA_DEG = [-180.0, -60.0, -30.0, -2.0, 15.0, 20.0, 25.0, 60.0, 180.0]
VLIFT_CL = [0.0, 0.0, -0.4, 0.0, 0.7, 1.0, 0.8, 0.0, 0.0]
VLIFT_PROFILE_DRAG_BASE = 0.015
VLIFT_PROFILE_DRAG_SIN2 = 0.4
VLIFT_EFFICIENCY = 0.7  # oapiGetInducedDrag(*cl, 1.5, 0.7)

# DeltaGlider.cpp:132-149, HLiftCoeff. At zero sideslip the fin lift is zero, so
# only its zero-lift profile drag and wave drag survive.
HLIFT_PROFILE_DRAG = 0.015

# Wave drag parameters, identical for both airfoils:
#   oapiGetWaveDrag(M, 0.75, 1.0, 1.1, 0.04)
WAVE_M1, WAVE_M2, WAVE_M3, WAVE_CMAX = 0.75, 1.0, 1.1, 0.04

# DeltaGlider.cpp:1065-1069, CreateVariableDragElement scale factors. The drag
# force is d * factor * dynamic pressure, so the factor has units of area.
AIRBRAKE_DRAG_AREA = 4.0
GEAR_DRAG_AREA = 0.8

# DeltaGlider.h:133-139, damage parameters enforced by the vessel itself.
MAX_WING_LOAD = 16e3   # [N/m^2]
MAX_DYN_PRESSURE = 300e3  # [Pa]

# DeltaGlider.h:33, standard (non-scramjet) configuration.
EMPTY_MASS = 11000.0

# --- Roll authority ----------------------------------------------------------

# DeltaGlider.cpp:1023-1028, THGROUP_ATT_BANKLEFT and BANKRIGHT: two thrusters
# per direction at x = +-6 m, each MAX_RCS_THRUST = 2500 N (DeltaGlider.h:57).
RCS_ROLL_TORQUE = 2 * 2500.0 * 6.0  # [N m]

# DeltaGlider.cpp:891, SetPMI(_V(15.5, 22.1, 7.7)). Orbiter's PMI is the
# principal moment of inertia divided by mass, so the roll inertia about the
# forward axis is mass * 7.7.
ROLL_INERTIA_PER_MASS = 7.7  # [m^2]

# MEASURED. Roll acceleration per unit dynamic pressure at full aileron,
# converted to torque, from the step responses in the roll check run of
# 2026-08-24: median 2.841e-3 deg/s2/Pa at 15467 kg.
#
# Deriving it instead from DeltaGlider.cpp:1058-1059 (two ailerons, area 0.3,
# dCl 1.7, arm 7.5 m) gives 7.65 N m/Pa, 30 per cent higher. The gap is the
# 1 second actuator delay in the same CreateControlSurface3 call: the surface
# is still travelling when the step response is measured, which is also the
# authority the autopilot will actually get.
# MEASURED in Orbiter, SurfaceCheck of 2026-08-25, at entry dynamic pressure.
# The earlier 5.9 came from low rate step responses; this one includes the
# aerodynamic damping present at 5220 Pa, so it is a lower bound on the control
# moment rather than the moment itself. Used for the handover pressure as well
# as for the profile, so the two cannot disagree.
AILERON_ROLL_TORQUE_PER_PA = 3.97  # [N m / Pa] at full deflection

# --- Ground contact geometry -------------------------------------------------
#
# DeltaGlider.cpp:57-70, tdvtx_geardown. Vessel frame is x right, y up,
# z forward. Only the points that can reach the ground matter.
MAIN_GEAR = (3.5, -2.57, -1.0)
CONTACT_POINTS = [
    (0.0, -2.57, 10.0),     # nose gear
    (8.5, -0.3, -7.05),     # wing trailing tip
    (8.5, -0.4, -3.0),      # wing tip
    (8.85, 2.3, -5.05),     # fin
    (8.85, 2.3, -7.05),     # fin trailing
]


def landing_pitch_limit():
  """Nose-up rotation about the main gear until something behind it touches."""
  limit = math.pi / 2
  for x, y, z in CONTACT_POINTS:
    behind = MAIN_GEAR[2] - z
    above = y - MAIN_GEAR[1]
    if behind <= 0.0 or above <= 0.0:
      continue
    limit = min(limit, math.atan2(above, behind))
  return limit


def landing_bank_limit():
  """Roll about the down-going wheel until a tip touches."""
  limit = math.pi / 2
  for x, y, z in CONTACT_POINTS:
    outboard = abs(x) - abs(MAIN_GEAR[0])
    above = y - MAIN_GEAR[1]
    if outboard <= 0.0 or above <= 0.0:
      continue
    limit = min(limit, math.atan2(above, outboard))
  return limit


# --- Guidance parameters -----------------------------------------------------
#
# The reference profile shape is no longer written here. It is derived at run
# time from the vehicle itself: the equilibrium glide drag underneath, the load
# factor and dynamic pressure ceilings above, and one parameter saying where
# between them to sit.
#
# The previous version fitted two quadratics through six points chosen so the
# profile would peak at 1.4 g. That made every range prediction a consequence of
# a curve drawn by hand, and left anyone adding a vehicle with six numbers to
# invent. Deriving the shape removes both problems at once.
GUIDANCE = [
    ("preentry_drag_threshold", 0.5,
     "Closed loop starts once there is this much drag to steer with [m/s^2]."),
    ("profile_aggressiveness", 0.18,
     "Where the reference sits between the equilibrium glide drag and the load "
     "factor ceiling. 0 is the least drag the vehicle can usefully fly, 1 is "
     "the most it is allowed. This is the only shape parameter, and it is the "
     "one number a new vehicle needs tuned. TUNED in 3-DOF."),
    ("taem_velocity", 700.0, "Terminal area interface, roughly Mach 2.3 [m/s]."),
    ("drag_gain", 0.40,
     "Vertical L/D added per unit drag error [s^2/m]. TUNED in 3-DOF against a "
     "36 case dispersion grid with the load factor as a hard ceiling, not yet "
     "flown in Orbiter."),
    ("altrate_gain", 0.036,
     "Vertical L/D removed per unit altitude rate error [s/m]. Note the sign: "
     "climbing above the reference calls for less vertical lift, not more. "
     "SIZED against the phugoid measured in Orbiter on 2026-08-25, not tuned. "
     "The entry oscillates in altitude with a period of about 350 seconds, so "
     "0.018 rad/s. This gain acts on the vertical channel through the drag, "
     "which is of order one metre per second squared where it matters, so "
     "critical damping wants 2 zeta omega over D, about 0.036. The previous "
     "0.006 came from the 3-DOF model and left the oscillation undamped: the "
     "vehicle dipped to 73 km, ballooned back to 80, and the drag deficit grew "
     "to a metre per second squared with the bank already at eighty degrees."),
    ("azimuth_deadband_high_deg", 15.0, None),
    ("azimuth_deadband_low_deg", 5.0, None),
    ("azimuth_deadband_high_velocity", 6000.0, None),
    ("azimuth_deadband_low_velocity", 1000.0, None),
    ("min_profile_scale", 0.5, "How far range control may stretch the profile."),
    ("max_profile_scale", 1.8, None),
    ("profile_scale_rate", 0.01,
     "How fast range control may move the profile scale, per second. It is an "
     "outer loop and must be slower than the drag loop it drives."),
    ("crossrange_margin", 0.7,
     "Fraction of the crossrange bound the deorbit targeting may aim into. The "
     "bound assumes one ideal reversal at the midpoint; the lateral loop flies "
     "several smaller ones and each costs energy."),
]

# Reference landing mass used only to turn the stall speed into an approach
# speed. Empty mass plus a residual propellant load.
# DOCUMENTED. Orbiter's own DeltaGlider deorbit checklist, in
# Html/Scenarios/Default/Checklists/Checklist3.chm.
TOUCHDOWN_SPEED = 150.0  # [m/s]

# The same checklist: "You should reach 100km altitude about 4000km from the
# target". That is the entry interface the harness flies from, and the 3-DOF
# sweep independently landed on the same geometry.
DOCUMENTED_ENTRY_ALTITUDE = 100000.0  # [m]
DOCUMENTED_ENTRY_RANGE = 4000000.0    # [m]

# Perigee radius the checklist targets for the deorbit burn, which is the
# aim point the burn solver has to reproduce.
DOCUMENTED_DEORBIT_PERIGEE = 5.6e6  # [m]

REFERENCE_LANDING_MASS = 13000.0
SEA_LEVEL_DENSITY = 1.225  # Earth, Orbiter's own atmosphere model at h = 0

# --- Grid --------------------------------------------------------------------

# The angle of attack axis includes every VLiftCoeff breakpoint in range, so the
# piecewise-linear lift curve is reproduced exactly between grid points rather
# than smoothed across a corner. It extends below zero because DeltaGlider trims
# at a slightly negative angle of attack in cruising flight, measured at -2 to
# -5 deg in the aero check run; a table starting at zero would clamp there and
# report lift the vessel is not producing.
AOA_DEG = [-10, -8, -6, -4, -2, 0, 2, 5, 8, 10, 12, 15, 18, 20, 22, 25,
           30, 35, 40, 45, 50, 55, 60]

# The Mach axis includes the wave drag breakpoints for the same reason.
MACH = [0.2, 0.5, 0.75, 0.9, 1.0, 1.05, 1.1, 1.2, 1.4, 1.7, 2.0, 3.0, 4.0, 6.0,
        8.0, 12.0, 16.0, 20.0, 25.0]


def interpolate(xs, ys, x):
  """Reproduces the lookup in VLiftCoeff, including its end-of-table clamp."""
  n = len(xs)
  i = 0
  while i < n - 1 and xs[i + 1] < x:
    i += 1
  if i < n - 1:
    f = (x - xs[i]) / (xs[i + 1] - xs[i])
    return ys[i] + (ys[i + 1] - ys[i]) * f
  return ys[n - 1]


def induced_drag(cl, aspect, efficiency):
  """oapiGetInducedDrag: cd_i = cl^2 / (pi * A * e). OrbiterAPI.h:3512."""
  return cl * cl / (math.pi * aspect * efficiency)


def wave_drag(mach, m1, m2, m3, cmax):
  """oapiGetWaveDrag, the piecewise model documented at OrbiterAPI.h:3549."""
  if mach < m1:
    return 0.0
  if mach < m2:
    return cmax * (mach - m1) / (m2 - m1)
  if mach < m3:
    return cmax
  return cmax * math.sqrt(m3 * m3 - 1.0) / math.sqrt(mach * mach - 1.0)


def coefficients(mach, aoa_deg):
  """Total lift and drag coefficients referenced to WING_AREA."""
  aoa = math.radians(aoa_deg)

  cl = interpolate([math.radians(a) for a in VLIFT_AOA_DEG], VLIFT_CL, aoa)

  sin_aoa = math.sin(aoa)
  profile = VLIFT_PROFILE_DRAG_BASE + VLIFT_PROFILE_DRAG_SIN2 * sin_aoa * sin_aoa
  cd_wing = (profile
             + induced_drag(cl, WING_ASPECT, VLIFT_EFFICIENCY)
             + wave_drag(mach, WAVE_M1, WAVE_M2, WAVE_M3, WAVE_CMAX))

  # The fin carries no vertical lift, but its drag acts on the vehicle all the
  # same. Rescale it to the common reference area.
  cd_fin = HLIFT_PROFILE_DRAG + wave_drag(mach, WAVE_M1, WAVE_M2, WAVE_M3, WAVE_CMAX)

  return cl, cd_wing + cd_fin * FIN_AREA / WING_AREA


def stall_speed(mass):
  cl_max = max(VLIFT_CL)
  return math.sqrt(2.0 * mass * 9.81 / (SEA_LEVEL_DENSITY * WING_AREA * cl_max))


# MEASURED  tools/aoa_limit.py over 41823 trimmed samples from five recorded
#           flights. The dynamic pressure at which each angle of attack stops
#           being holdable, and the derivation needs no aerodynamic constant at
#           all.
#
#           In a trimmed sample the moments balance, so the pitch jets are
#           holding exactly the part of the aerodynamic moment the elevator
#           could not reach. The elevator is on its stop in 98 per cent of
#           samples above fifteen degrees, and its share scales with dynamic
#           pressure exactly as the moment it opposes does; the jets are a
#           constant torque. So the jets' share per pascal, j = T_rcs * level / q,
#           fixes the limit as q_hold = T_rcs / j, with T_rcs the vacuum figure
#           that no aerodynamics could have contaminated.
#
#           The curve is not monotonic and that is the point of having it. It
#           falls to a minimum near twenty degrees, where the wing's lift
#           coefficient peaks (DeltaGlider.cpp VLiftCoeff: CL is 1.0 at 20 deg
#           against 0.457 at 40) and so does the nose-down moment. The entry
#           schedule sweeps straight through that trough on its way from forty
#           degrees to ten.
#
#           The old single-number model assumed the limit RELAXES as the
#           attitude bleeds off, interpolating up to the structural figure. At
#           22.5 degrees that allowed 132 kPa where the measurement says 2038 Pa.
PITCH_AUTHORITY_NOTE = [
    "# MEASURED  tools/aoa_limit.py, 41823 trimmed samples from five flights.",
    "#           In trimmed flight the moments balance, so the pitch jets are",
    "#           holding exactly the part of the aerodynamic moment the elevator",
    "#           could not reach. The elevator is on its stop in 98 per cent of",
    "#           samples above fifteen degrees. Its share scales with dynamic",
    "#           pressure as the moment it opposes does; the jets are a constant",
    "#           torque. So j = T_rcs * level / q fixes q_hold = T_rcs / j, with",
    "#           T_rcs the vacuum measurement. No aerodynamic constant enters.",
    "#",
    "#           The curve is NOT monotonic. It falls to a minimum near twenty",
    "#           degrees, where the wing's lift coefficient peaks (VLiftCoeff:",
    "#           CL 1.0 at 20 deg against 0.457 at 40) and so does the nose-down",
    "#           moment. The entry schedule sweeps through that trough on its way",
    "#           from forty degrees to ten, and the model this replaces assumed",
    "#           the limit RELAXES there: it allowed 132 kPa at 22.5 degrees",
    "#           against a measured 2038 Pa.",
    "#",
    "#           Outside the listed angles the edge value holds. The first row is",
    "#           the weakest: 347 samples with a tenth to ninetieth percentile",
    "#           spread of 4643 to 16922 Pa. Everything from 17.5 degrees up is",
    "#           tight - the two rows carrying the entry attitude rest on 38171",
    "#           samples and span 3876 to 3908 Pa between them. A row at 7.5",
    "#           degrees was measured at 48571 Pa and is NOT listed: its spread",
    "#           was 20 kPa to 777 kPa, which is not a measurement.",
]

# aoa_deg, hold_pa, samples
PITCH_AUTHORITY = [
    (2.5, 22658, 9173),
    (7.5, 16546, 1687),
    (12.5, 5768, 347),
    (17.5, 3823, 2341),
    (22.5, 2038, 281),
    (32.5, 3017, 570),
    (37.5, 3903, 21541),
    (42.5, 3898, 16630),
]

def main():
  vs = stall_speed(REFERENCE_LANDING_MASS)

  print("# DeltaGlider profile for the reentry autopilot.")
  print("#")
  print("# GENERATED FILE. Regenerate with:")
  print("#   python tools/gen_deltaglider_profile.py > config/vehicles/DeltaGlider.cfg")
  print("#")
  print("# Provenance of every value is one of:")
  print("#   SOURCE    transcribed from Orbitersdk/samples/DeltaGlider, the vessel")
  print("#             implementation Orbiter itself flies")
  print("#   DERIVED   computed from SOURCE values by a stated rule")
  print("#   MEASURED  observed in the simulator, see doc/aero-verification.md")
  print("#   CANDIDATE a design choice that has NOT been flown yet. Every")
  print("#             CANDIDATE is a placeholder until the harness has scored it.")
  print("#")
  print("# The aero table was checked against Orbiter's own GetLift and GetDrag")
  print("# in flight: lift agrees to 1.2e-4, drag to 4.5 per cent with the table")
  print("# slightly pessimistic. See doc/aero-verification.md.")
  print()
  print("name = DeltaGlider")
  print()
  print("# SOURCE  DeltaGlider.cpp:1052, CreateAirfoil3 wing area argument.")
  print("reference_area = %.1f" % WING_AREA)
  print()
  print("# SOURCE  DeltaGlider.h:138, DYNP_MAX, the vessel's own damage limit.")
  print("max_dynamic_pressure = %.0f" % MAX_DYN_PRESSURE)
  print("# MEASURED  Entry run of 2026-08-25. Holding the fifty degree entry")
  print("#           attitude, the elevator and the pitch jets both reached their")
  print("#           stops at this dynamic pressure and the angle of attack fell")
  print("#           away to about fourteen degrees and stayed there.")
  print("#")
  print("#           This is a CONTROLLABILITY limit and has nothing to do with")
  print("#           the structural one above, which is sixty times larger. The")
  print("#           reference profile has to respect it or it will ask for drag")
  print("#           that can only be had where the nose will not stay up.")
  print("#")
  print("#           Confirmed at forty degrees on the entry of the same day: the")
  print("#           attitude was lost at about 4500 Pa, within a few per cent of")
  print("#           where fifty degrees lost it. The moment barely falls between")
  print("#           the two, so this is close to a flat limit across the entry")
  print("#           attitude range rather than something that relaxes as the")
  print("#           schedule bleeds off.")
  print("#")
  print("#           This is the LOSS point. The guidance applies its own margin")
  print("#           below it, because the drag loop overshoots the reference and")
  print("#           a limit set exactly at the loss point is reached by the")
  print("#           overshoot alone.")
  print("hold_dyn_pressure_at_entry_aoa = 4030")
  print("# SOURCE  DeltaGlider.h:134, WINGLOAD_MAX, the vessel's own damage limit.")
  print("max_wing_load = %.0f" % MAX_WING_LOAD)
  print("# CANDIDATE  Design limit on total aerodynamic acceleration, far below")
  print("#            the structural one: the wing load limit alone allows about")
  print("#            8 g at entry mass. This is a comfort and margin choice and")
  print("#            it binds late in the entry, where lift-to-drag is high.")
  print("max_load_factor = 2.5")
  print()
  print("# SOURCE  DeltaGlider.cpp:1069 and 1065, CreateVariableDragElement")
  print("#         scale factors, which have units of area.")
  print("speedbrake_drag_area = %.1f" % AIRBRAKE_DRAG_AREA)
  print("gear_drag_area = %.1f" % GEAR_DRAG_AREA)
  print()
  print("# MEASURED constraint, then chosen. 50 deg was the earlier choice and it")
  print("#       cannot be held: the pitching moment at fifty degrees exceeds the")
  print("#       elevator and the pitch jets together below 5800 m/s, and the entry")
  print("#       run of 2026-08-25 shows exactly that, both effectors on their stops")
  print("#       for 750 samples with the angle of attack down at fourteen degrees.")
  print("#       At forty it holds all the way to the terminal phase.")
  print("#")
  print("#       Forty glides further, and the objection to it was that the vehicle")
  print("#       could not then fly a short enough entry. That objection assumed the")
  print("#       entry interface was fixed. It is not: the deorbit solver places it,")
  print("#       so a vehicle that glides ten thousand kilometres is simply given an")
  print("#       interface ten thousand kilometres out and a slightly larger burn.")
  print("#")
  print("#       Superseded reasoning, kept because it is where 50 came from:")
  print("#       sweeping the entry attitude against a 36 case dispersion grid.")
  print("#       At 40 deg DeltaGlider has L/D %.2f at Mach 20, which is nearly"
        % (lambda c: c[0] / c[1])(coefficients(20.0, 40.0)))
  print("#       twice the Shuttle value and too much lift to hold the reference")
  print("#       profile: the required bank exceeds the limit and the vehicle")
  print("#       balloons. At 50 deg L/D is %.2f, and the worst case cost across"
        % (lambda c: c[0] / c[1])(coefficients(20.0, 50.0)))
  print("#       the grid is five times better than at 45 deg.")
  print("entry_aoa_deg = 40.0")
  print("entry_aoa_end_mach = 8.0")
  print("taem_aoa_deg = 10.0")
  print()
  print("# SOURCE  DeltaGlider.cpp:1023-1028 bank thruster group, 2 x 2500 N at")
  print("#         6 m, and DeltaGlider.cpp:891 SetPMI z component.")
  print("rcs_roll_torque = %.0f" % RCS_ROLL_TORQUE)
  print("roll_inertia_per_mass = %.1f" % ROLL_INERTIA_PER_MASS)
  print("# MEASURED  SurfaceCheck, entry run of 2026-08-25: full positive deflection")
  print("#           from rest at 5220 Pa gave +0.13937 rad/s2, so +3.97 N m per Pa.")
  print("#           The earlier figure of 5.9 came from low rate step responses")
  print("#           where damping was negligible; this one is taken at entry")
  print("#           dynamic pressure where it is not, so it is a LOWER BOUND on")
  print("#           the control moment rather than the moment itself.")
  print("aileron_roll_torque_per_pa = %.2f" % AILERON_ROLL_TORQUE_PER_PA)
  print("# MEASURED  SurfaceCheck, entry run of 2026-08-25. Each surface taken to")
  print("#           full positive deflection from rest, angular acceleration read")
  print("#           back and multiplied by the inertia GetPMI reports:")
  print("#             elevator  +0.018615 rad/s2 at  601 Pa  ->  +9.28 N m per Pa")
  print("#             rudder    -0.008658 rad/s2 at  833 Pa  ->  -4.44 N m per Pa")
  print("#           Both were geometric estimates before, area times lift factor")
  print("#           times moment arm from DeltaGlider.cpp:1058-1059, and both were")
  print("#           optimistic by about a factor of two.")
  print("#")
  print("#           The rudder figure is NEGATIVE and that is the point of it. A")
  print("#           positive rudder deflection yaws the vehicle the opposite way")
  print("#           to a positive reaction jet command on the same axis. The")
  print("#           adapter was handing both the same number, so they cancelled")
  print("#           each other in part, and on approach, where the rudder is the")
  print("#           stronger of the two, the vehicle went the wrong way.")
  print("#")
  print("#           Lower bounds, all three: measured at real dynamic pressure, so")
  print("#           aerodynamic damping is inside the number and opposes the")
  print("#           rotation being measured.")
  print("elevator_pitch_torque_per_pa = 9.28")
  print("rudder_yaw_torque_per_pa = -4.44")
  print("# MEASURED  RcsCheck, headless run of 2026-08-25. Each axis brought to rest,")
  print("#           then full level for six seconds, angular velocity read back and")
  print("#           multiplied by the inertia GetPMI reports:")
  print("#             pitch  +0.11101 rad/s2  ->  39936 N m   (was 22500, out by 1.77)")
  print("#             yaw    +0.05848 rad/s2  ->  29991 N m   (was 22500, out by 1.33)")
  print("#             roll   +0.16784 rad/s2  ->  29990 N m   (was 30000, right)")
  print("#           The old figures were counted off the thruster groups in")
  print("#           DeltaGlider.cpp:993-1017 and were wrong on two axes out of")
  print("#           three, which is what counting instead of measuring buys.")
  print("rcs_pitch_torque = 39936")
  print("rcs_yaw_torque = 29991")
  print("# DERIVED  Dynamic pressure at which full aileron matches the RCS bank")
  print("#          torque. Below it roll is an RCS job, above it an aileron one.")
  print("effector_handover_dynp = %.0f" % (RCS_ROLL_TORQUE / AILERON_ROLL_TORQUE_PER_PA))
  print()
  print("# DOCUMENTED  Orbiter ships a DeltaGlider deorbit checklist, Html/")
  print("#             Scenarios/Default/Checklists/Checklist3.chm, which says")
  print("#             outright: \"Due to the relatively high lift/drag ratio of")
  print("#             the glider you need very steep bank angles (90 deg)\".")
  print("#             The 3-DOF sweep had arrived at 82 to 86 deg on its own,")
  print("#             and 90 scores better still.")
  print("max_bank_deg = 90.0")
  print("max_bank_rate_dps = 5.0")
  print()
  print("# SOURCE  Computed from tdvtx_geardown, DeltaGlider.cpp:57-70. Rotating")
  print("#         nose up about the main gear, the wing trailing tip reaches the")
  print("#         ground first; rolling about the down-going wheel, the same")
  print("#         point does. Neither is a judgement call.")
  print("max_landing_pitch_deg = %.1f" % math.degrees(landing_pitch_limit()))
  print("max_landing_bank_deg = %.1f" % math.degrees(landing_bank_limit()))
  print()
  print("# CANDIDATE  Operational, not physical. Transport practice holds the")
  print("#            base-to-final turn to forty degrees on airframes that would")
  print("#            take far more, because a steep turn low down has no room to")
  print("#            be recovered from. The alignment turn here happens at two to")
  print("#            three kilometres, so it is the same turn and gets the same")
  print("#            ceiling. The guidance works down to it linearly from the")
  print("#            altitude below, rather than switching at it.")
  print("approach_bank_limit_deg = 40.0")
  print("approach_bank_limit_altitude = 30000.0")
  print()
  print("# DOCUMENTED  The deorbit checklist states \"Touchdown speed is 150")
  print("#             m/s\". Deriving it instead from the stall speed gives")
  print("#             %.0f m/s, which is wrong by a factor of three: the" % (1.15 * vs))
  print("#             stall calculation assumes the vehicle lands at CLmax,")
  print("#             at %.0f deg of angle of attack, which it cannot do on" %
        VLIFT_AOA_DEG[VLIFT_CL.index(max(VLIFT_CL))])
  print("#             its gear. DeltaGlider lands fast and nearly flat.")
  print("touchdown_speed = %.1f" % TOUCHDOWN_SPEED)
  print("# DERIVED  Approach speed, 20 per cent above the documented touchdown")
  print("#          speed. The margin is a choice; the speed it is measured")
  print("#          from is not.")
  print("approach_speed = %.1f" % (1.20 * TOUCHDOWN_SPEED))
  print()
  print("# CANDIDATE  Procedural choice: how high to put the gear down.")
  print("gear_down_altitude = 200.0")
  print("#")
  print("# The glide slopes, the heading alignment radius and the flare altitude")
  print("# used to be listed here as invented numbers. They are now derived by")
  print("# the terminal phase from this vehicle's drag polar, speedbrake area")
  print("# and turn performance, so there is nothing to write down.")
  print()
  print("# CANDIDATE  Guidance reference profile and gains. None of this has")
  print("#            been flown. The harness rewrites this section when it")
  print("#            optimises, so keep it last and keep it machine-editable.")
  print("[guidance]")
  for key, value, note in GUIDANCE:
    if note:
      for line in textwrap.wrap(note, 70):
        print("# %s" % line)
    print("%s = %s" % (key, repr(value)))
  print()
  for line in PITCH_AUTHORITY_NOTE:
    print(line)
  print("[pitch_authority]")
  print("# aoa_deg   hold_pa      # samples the row rests on")
  for aoa_deg, q, n in PITCH_AUTHORITY:
    print("  %5.1f %9.0f    # %d" % (aoa_deg, q, n))
  print()
  print("# SOURCE  Evaluated from VLiftCoeff and HLiftCoeff (DeltaGlider.cpp:107")
  print("#         and 132) with oapiGetInducedDrag and oapiGetWaveDrag as")
  print("#         documented in OrbiterAPI.h. Coefficients are referenced to")
  print("#         reference_area and include the fin drag contribution.")
  print("#         Sideslip is assumed zero, which is what the autopilot flies.")
  print("[aero]")
  print("# mach   aoa_deg      cl        cd")
  for aoa_deg in AOA_DEG:
    for mach in MACH:
      cl, cd = coefficients(mach, aoa_deg)
      print("%6.2f   %6.1f   %8.5f  %8.5f" % (mach, aoa_deg, cl, cd))


if __name__ == "__main__":
  main()
