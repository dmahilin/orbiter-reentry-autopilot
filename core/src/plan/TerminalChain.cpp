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

BoundaryState place(Milestone m, const terminal::HacGeometry &hac, double planetRadius,
                    double mu, double range) {
  BoundaryState b;
  b.milestone = m;
  b.rangeToGo = range;
  b.height = terminal::glideSlopeAltitude(hac, range);
  b.energyHeight = referenceEnergyAt(hac, planetRadius, mu, range);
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

TerminalChain buildTerminalChain(const terminal::HacGeometry &hac, const PlanetModel &planet) {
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
  BoundaryState stop;
  stop.milestone = Milestone::WheelStop;
  stop.rangeToGo = -(hac.touchdownAim + 1.0);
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
  chain.boundaries.push_back(place(Milestone::SlopeTransition, hac, radius, mu, hac.flareEnd));
  chain.boundaries.push_back(place(Milestone::SlopeCapture, hac, radius, mu, hac.flareStart));

  // Where the final straight begins, which is the tangency point of the
  // alignment turn. Everything before this is the turn; everything after is a
  // straight line to the threshold.
  chain.boundaries.push_back(place(Milestone::CorridorEntry, hac, radius, mu, hac.finalDistance));

  chain.closed = true;
  return chain;
}

}  // namespace plan
}  // namespace deorb
