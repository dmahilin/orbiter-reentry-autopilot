"""What holds the nose up, and how much of the elevator it costs.

Every number here is transcribed from the vessel Orbiter actually flies,
Orbitersdk/samples/DeltaGlider/DeltaGlider.cpp, and from the force model the
API reference documents for CreateAirfoil3, CreateControlSurface3 and
oapiGetInducedDrag / oapiGetWaveDrag. Nothing is fitted and nothing is guessed.

The question it answers: at a given angle of attack, what fraction of the
elevator is spent simply keeping the nose there, leaving the rest for control.
"""
import math

# SOURCE DeltaGlider.cpp:1052  CreateAirfoil3(LIFT_VERTICAL, (0,0,-0.3), VLiftCoeff, 0, 5, 90, 1.5)
WING_COP_Z = -0.3
WING_CHORD = 5.0
WING_AREA = 90.0
WING_ASPECT = 1.5
WING_EFF = 0.7           # VLiftCoeff: oapiGetInducedDrag(cl, 1.5, 0.7)

# SOURCE DeltaGlider.cpp:1058  CreateControlSurface3(AIRCTRL_ELEVATOR, 1.4, 1.7, (0,0,-7.2), XPOS)
ELEV_AREA, ELEV_DCL, ELEV_Z = 1.4, 1.7, -7.2
# SOURCE DeltaGlider.cpp:1062  CreateControlSurface3(AIRCTRL_ELEVATORTRIM, 0.3, 1.7, (0,0,-7.2), XPOS)
TRIM_AREA, TRIM_DCL, TRIM_Z = 0.3, 1.7, -7.2

# SOURCE DeltaGlider.cpp:1044 (VLiftCoeff table)
AOA = [-180.0, -60.0, -30.0, -2.0, 15.0, 20.0, 25.0, 60.0, 180.0]
CL = [0.0, 0.0, -0.4, 0.0, 0.7, 1.0, 0.8, 0.0, 0.0]
CM = [0.0, 0.0, 0.014, 0.0039, -0.006, -0.008, -0.010, 0.0, 0.0]


def table(deg, col):
    for i in range(len(AOA) - 1):
        if AOA[i] <= deg <= AOA[i + 1]:
            f = (deg - AOA[i]) / (AOA[i + 1] - AOA[i])
            return col[i] + (col[i + 1] - col[i]) * f
    return col[-1]


def wave_drag(M, M1=0.75, M2=1.0, M3=1.1, cmax=0.04):
    if M < M1:
        return 0.0
    if M < M2:
        return cmax * (M - M1) / (M2 - M1)
    if M < M3:
        return cmax
    return cmax * math.sqrt((M3 * M3 - 1.0) / (M * M - 1.0))


def coeffs(deg, mach):
    cl = table(deg, CL)
    cm = table(deg, CM)
    induced = cl * cl / (math.pi * WING_ASPECT * WING_EFF)
    s = math.sin(math.radians(deg))
    cd = 0.015 + 0.4 * s * s + induced + wave_drag(mach)
    return cl, cm, cd


def nose_down_per_pa(deg, mach, normal_to_flow=True):
    """Aerodynamic nose-down pitching moment, in N m per pascal of q.

    Two contributions, both about the centre of mass, which is the vessel
    origin because DeltaGlider never calls ShiftCG:

      * the moment coefficient itself, M = cm q S c, negative cm being nose
        down by the convention the API reference states for CreateAirfoil;
      * the wing force, applied at the centre of pressure 0.3 m aft of the
        origin. Aft of the CoM, an upward force is nose down.
    """
    cl, cm, cd = coeffs(deg, mach)
    a = math.radians(deg)
    lift, drag = cl * WING_AREA, cd * WING_AREA
    fy = lift * math.cos(a) + drag * math.sin(a)
    couple = -cm * WING_AREA * WING_CHORD
    arm = -WING_COP_Z * fy
    return couple + arm, couple, arm


def elevator_per_pa(normal_to_flow, deg):
    """Nose-up moment per pascal at full elevator.

    The uncertainty is whether Orbiter applies a control surface force along
    the body axis or perpendicular to the airflow. At small angles it does not
    matter; at forty degrees it is a factor of cos(aoa), so both are reported
    and the pessimistic one is used for any conclusion.
    """
    f = ELEV_DCL * ELEV_AREA
    if normal_to_flow:
        f *= math.cos(math.radians(deg))
    return f * -ELEV_Z


print("DeltaGlider pitch trim, from the vessel source, per pascal of dynamic pressure")
print()
print("  %5s %7s %7s %7s %7s   %9s %9s %9s   %7s %7s" %
      ("aoa", "cl", "cd", "L/D", "cm", "couple", "wingarm", "TOTAL", "elev%", "elev%'"))
for deg in (5, 10, 15, 20, 25, 30, 35, 37, 40, 45, 50):
    cl, cm, cd = coeffs(deg, 20.0)
    total, couple, arm = nose_down_per_pa(deg, 20.0)
    e_axis = elevator_per_pa(False, deg)
    e_flow = elevator_per_pa(True, deg)
    print("  %5.0f %7.3f %7.3f %7.2f %7.4f   %9.2f %9.2f %9.2f   %6.0f%% %6.0f%%" %
          (deg, cl, cd, cl / cd, cm, couple, arm, total,
           100.0 * total / e_axis, 100.0 * total / e_flow))
print()
print("  elevator at full travel: %.2f N m/Pa along the body axis, "
      "%.2f perpendicular to the flow at 40 deg" %
      (elevator_per_pa(False, 40), elevator_per_pa(True, 40)))
print("  elevator trim adds      : %.2f N m/Pa (area %.1f, dCl %.1f, arm %.1f) - "
      "a further %.0f%% of the elevator's own authority" %
      (TRIM_DCL * TRIM_AREA * -TRIM_Z, TRIM_AREA, TRIM_DCL, -TRIM_Z,
       100.0 * (TRIM_DCL * TRIM_AREA) / (ELEV_DCL * ELEV_AREA)))
