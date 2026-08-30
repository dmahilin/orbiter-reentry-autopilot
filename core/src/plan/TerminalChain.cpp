#include "deorb/core/plan/TerminalChain.h"

#include <cmath>

#include "deorb/core/nav/Nav.h"
#include "deorb/core/terminal/ApproachSelector.h"

namespace deorb {
namespace plan {

namespace {

// Energy over weight along the reference, the same definition the terminal area
// uses: the reference height plus the velocity head the approach speed is worth.
double referenceEnergyAt(const terminal::HacGeometry &hac, double planetRadius, double mu,
                         double range) {
  const double g0 = planetRadius > 0.0 ? mu / (planetRadius * planetRadius) : 9.81;
  return terminal::glideSlopeAltitude(hac, range) +
         hac.approachSpeed * hac.approachSpeed / (2.0 * g0);
}

double referenceDensity(const PlanetModel &planet, double height) {
  return planet.density(height);
}

BoundaryState place(Milestone m, const terminal::HacGeometry &hac, const PlanetModel &planet,
                    double range) {
  const double planetRadius = planet.meanRadius;
  const double mu = planet.mu;
  BoundaryState b;
  b.milestone = m;
  b.rangeToGo = range;
  b.height = terminal::glideSlopeAltitude(hac, range);
  b.energyHeight = referenceEnergyAt(hac, planetRadius, mu, range);

  // The height and the speed the reference energy actually splits into.
  //
  // Not the glide slope height with a fixed velocity head taken off it. That
  // assumption gave every terminal boundary the same 180 m/s - true on the
  // final straight, and plainly false at the corridor entry, where the vehicle
  // arrives far faster. A boundary that states an energy without stating how it
  // divides says nothing about how fast the vehicle will be going, which is
  // half of what a handover has to name.
  //
  // The split is one equation in one unknown: on the reference the vehicle
  // flies at the reference dynamic pressure, so height and speed are not free.
  //
  //     h + q_ref / (rho(h) g) = E_ref(r)
  //
  // The left side rises monotonically in h - height directly, and the velocity
  // head too, because thinner air needs more speed for the same pressure - so a
  // bisection cannot miss and needs no derivative. Lifted out of TaemTerminal,
  // where it has been since 2026-08-26, so the plan and the flown reference are
  // the same arithmetic rather than two implementations of it.
  const double g0 = planetRadius > 0.0 ? mu / (planetRadius * planetRadius) : 9.81;
  if (hac.referenceDynPressure > 0.0 && g0 > 0.0) {
    double low = 0.0;
    double high = b.energyHeight > 1.0 ? b.energyHeight : 1.0;
    for (int i = 0; i < 60; ++i) {
      const double mid = 0.5 * (low + high);
      const double rho = referenceDensity(planet, mid);
      const double total = rho > 0.0 ? mid + hac.referenceDynPressure / (rho * g0) : mid;
      if (total > b.energyHeight) high = mid; else low = mid;
    }
    b.height = 0.5 * (low + high);
    const double rho = referenceDensity(planet, b.height);
    b.speed = rho > 0.0 ? std::sqrt(2.0 * hac.referenceDynPressure / rho) : hac.approachSpeed;
  } else {
    const double head = b.energyHeight - b.height;
    b.speed = head > 0.0 ? std::sqrt(2.0 * g0 * head) : 0.0;
  }

  b.stated = true;
  return b;
}

}  // namespace

double approachDetour(const nav::Runway &runway, int end, int hacSide,
                      const terminal::HacGeometry &hac, double lat, double lon,
                      double planetRadius, double &turnAngle) {
  turnAngle = 0.0;
  const Target target = runway.target(end);
  if (!target.valid || planetRadius <= 0.0) return 0.0;

  double turnRadius = hac.radius;
  const double path = terminal::groundTrackRange(target, hacSide, hac, lat, lon, planetRadius,
                                                 turnAngle, turnRadius);
  const double straight = nav::greatCircleRange(lat, lon, target.lat, target.lon, planetRadius);
  return path - straight;
}

TerminalChain buildTerminalChain(const terminal::HacGeometry &hac, const PlanetModel &planet,
                                double decel, double interfaceRange) {
  TerminalChain chain;
  if (!hac.valid()) {
    chain.refusal.name = "alignment geometry";
    chain.refusal.units = "m";
    chain.refusal.stated = true;
    chain.refusal.margin = -1.0;
    return chain;
  }

  const double radius = planet.meanRadius;
  const double mu = planet.mu;

  // Backwards from wheel stop, which is the only end of the flight whose state
  // is known without reference to anything else: stopped, on the runway.
  //
  // Ranges are to the THRESHOLD and positive short of it, which is the datum
  // HacGeometry and every reference in the terminal area already use. Touchdown
  // and wheel stop are therefore at negative range, and that is not a quirk to
  // be tidied away - mixing datums is the class of defect this whole rework
  // exists to remove, so the chain adopts the one that is already there.
  // Wheel stop is a real distance past touchdown, not a metre.
  //
  // It was a metre until 2026-08-29, chosen only to keep the chain strictly
  // decreasing, and a boundary placed to satisfy an ordering check rather than
  // to describe the vehicle is not a boundary. The rollout distance follows
  // from the touchdown speed and what the brakes and the drag deliver, both of
  // which the profile states: v^2 / 2a. Measured against it on the Habana
  // landing of 2026-08-28 - 129 m/s to a stop in 890 m, a mean of 9.40 m/s2.
  const double touchdownSpeed = hac.approachSpeed;
  const double rollout = decel > 0.0 ? touchdownSpeed * touchdownSpeed / (2.0 * decel) : 1.0;

  BoundaryState stop;
  stop.milestone = Milestone::WheelStop;
  stop.rangeToGo = -(hac.touchdownAim + rollout);
  stop.stated = true;
  chain.boundaries.push_back(stop);

  BoundaryState touchdown;
  touchdown.milestone = Milestone::Touchdown;
  touchdown.rangeToGo = -hac.touchdownAim;
  touchdown.speed = hac.approachSpeed;
  touchdown.stated = true;
  chain.boundaries.push_back(touchdown);

  // The two straight segments and the arc that joins them. flareEnd is where
  // the path rejoins the shallow line and flareStart is where it leaves the
  // steep one, so the transition is a stretch of the reference rather than a
  // mode the guidance has to notice.
  chain.boundaries.push_back(place(Milestone::SlopeTransition, hac, planet, hac.flareEnd));
  chain.boundaries.push_back(place(Milestone::SlopeCapture, hac, planet, hac.flareStart));

  // Where the final straight begins, which is the tangency point of the
  // alignment turn. Everything before this is the turn; everything after is a
  // straight line to the threshold.
  // Placed where the terminal phase TAKES OVER, on the ground track it will
  // actually fly, and not on finalDistance. Those two differ by the whole
  // approach - 27 to 60 km at Habana depending on which of the four is chosen -
  // and a boundary at finalDistance states that the vehicle arrives already on
  // the centreline, which is true of exactly one approach out of four.
  const double takeover = interfaceRange > hac.finalDistance ? interfaceRange : hac.finalDistance;
  chain.boundaries.push_back(place(Milestone::CorridorEntry, hac, planet, takeover));

  chain.closed = true;
  return chain;
}

}  // namespace plan
}  // namespace deorb
