// The alignment path, as a number of metres rather than as code.
//
// It lives in its own header because two parties have to agree on it and
// neither can own it. The terminal guidance derives it from the vehicle and
// then flies it; the approach selection scores four candidate approaches
// against it before the terminal guidance is running at all. Defining it in
// either one would make the other depend on a strategy it has no business
// knowing about.

#ifndef DEORB_CORE_TERMINAL_HACGEOMETRY_H
#define DEORB_CORE_TERMINAL_HACGEOMETRY_H

#include <algorithm>
#include <cmath>

namespace deorb {
namespace terminal {

struct HacGeometry {
  double radius = 0.0;         // at rollout [m]
  double radiusGain = 0.0;     // opening of the spiral per radian of turn [m]
  double finalDistance = 0.0;  // threshold to the alignment tangency point [m]
  double outerGlideSlope = 0.0;
  double innerGlideSlope = 0.0;
  double approachSpeed = 0.0;

  // The vertical path, in full.
  //
  // These four used to live only inside the terminal strategy, and the selection
  // had to guess the shape from the two slopes and a flare height. It guessed a
  // shallow segment 30.5 km long out of flareAltitude / tan(1.5 deg) and dropped
  // both aim points, which made its answer a constant
  //
  //     flareEntry - flareEntry/tan(inner)*tan(outer) + steepAim*tan(outer)
  //         = 800 - 11116.6 + 727.9 = -9591.6 m
  //
  // below the path the terminal actually flies, at every range beyond 30.5 km.
  // Measured on 2026-08-25: the selection reported 22250 m of surplus energy at
  // the same instant the terminal reported 12658. The difference was 9592.
  //
  // They are here so that there is one path and not two.
  double steepAim = 0.0;       // steep line aims this far SHORT of the threshold [m]
  double touchdownAim = 0.0;   // shallow line aims this far PAST it [m]
  double flareEntry = 0.0;     // height the arc leaves the steep line at [m]
  double flareStart = 0.0;     // range the arc begins at [m]
  double flareEnd = 0.0;       // range it rejoins the shallow line at [m]

  // The dynamic pressure the outer slope is flown at.
  //
  // Here rather than only inside TaemTerminal because it is what splits the
  // reference energy between height and speed, and a boundary that states an
  // energy without stating that split says nothing about how fast the vehicle
  // will be going. Every terminal boundary reported the same 180 m/s until this
  // moved out, because the split was being taken as a fixed velocity head - true
  // on the final straight and plainly false at the corridor entry.
  double referenceDynPressure = 0.0;  // [Pa]

  bool valid() const { return radius > 0.0 && finalDistance > 0.0; }
};

// Height of the reference path at a range to the threshold, positive short of
// it. THE definition, called both by the strategy that flies the path and by the
// selection that prices it, because two definitions of one path is what the
// comment above is about.
inline double referenceHeight(const HacGeometry &g, double range) {
  const double r = range;

  if (r >= g.flareStart) {
    // The steep line, aimed short of the runway.
    return (r - g.steepAim) * std::tan(g.outerGlideSlope);
  }
  if (r <= g.flareEnd) {
    // The shallow line, aimed past the threshold, where the VASI stands.
    return std::max((r + g.touchdownAim) * std::tan(g.innerGlideSlope), 0.0);
  }

  // On the arc. The path angle is interpolated linearly in range between the
  // two tangent points, which is the same curve to within the small angle the
  // difference subtends and cannot produce the step in slope that an arc
  // written with an independent radius can when the tangency drifts.
  const double span = std::max(g.flareStart - g.flareEnd, 1.0);
  const double f = (r - g.flareEnd) / span;
  const double hEnd = std::max((g.flareEnd + g.touchdownAim) * std::tan(g.innerGlideSlope), 0.0);
  const double meanSlope =
      std::tan(g.innerGlideSlope) +
      0.5 * f * (std::tan(g.outerGlideSlope) - std::tan(g.innerGlideSlope));
  return hEnd + (r - g.flareEnd) * meanSlope;
}

// Slope of that path in RANGE, which is a tangent. The sink rate of a vehicle
// flying it is this times its ground speed, and the two are not the same thing:
// -V sin(gamma) is the sink of a vehicle already on the path, and using it in
// place of the path's own gradient confuses the reference with the state.
inline double referenceSlope(const HacGeometry &g, double range) {
  // Past the shallow line's own aim point the height is floored at zero, so its
  // gradient is zero too. referenceHeight applies that floor and this did not,
  // so beyond the aim point the published height sat flat on the ground while
  // the published gradient still claimed a degree and a half of descent - a
  // reference that asks a vehicle already at zero to keep going down. It is the
  // exact derivative of the clamped expression, which is what a slope function
  // owes its height function.
  if (range <= g.flareEnd) {
    return (range + g.touchdownAim) > 0.0 ? std::tan(g.innerGlideSlope) : 0.0;
  }
  if (range >= g.flareStart) return std::tan(g.outerGlideSlope);
  const double span = std::max(g.flareStart - g.flareEnd, 1.0);
  const double f = (range - g.flareEnd) / span;
  return std::tan(g.innerGlideSlope) +
         f * (std::tan(g.outerGlideSlope) - std::tan(g.innerGlideSlope));
}

}  // namespace terminal
}  // namespace deorb

#endif  // DEORB_CORE_TERMINAL_HACGEOMETRY_H
