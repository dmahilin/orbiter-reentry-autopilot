#include "deorb/core/terminal/ApproachSelector.h"

#include <algorithm>
#include <cmath>

#include "deorb/core/nav/Nav.h"

namespace deorb {
namespace terminal {

namespace {

constexpr double kPi = 3.14159265358979323846;

// Where in the corridor to aim, as a fraction of its half width. Positive is
// high. Arriving slightly high is the whole point: the speedbrake and the
// alignment turn can both spend energy, and neither can create it.
constexpr double kAimHigh = 0.30;

// Weights. These say what the choice is for, and they are meant to be argued
// with rather than tuned.
//
// Energy fit dominates, because getting it wrong is unrecoverable in one
// direction. Wind matters next: a tailwind landing is longer, faster and
// hotter on the brakes. Crossing the centreline to reach the far side is a
// real cost in turning and therefore in energy, but a small one.
constexpr double kEnergyWeight = 1.0;
constexpr double kTailwindWeight = 0.06;   // per m/s of tailwind
constexpr double kCrosswindWeight = 0.02;  // per m/s
constexpr double kCrossoverPenalty = 0.35;

}  // namespace

double glideSlopeAltitude(const HacGeometry &hac, double range) {
  if (hac.innerGlideSlope <= 0.0 || hac.outerGlideSlope <= 0.0) return 0.0;
  const double flareRange = hac.flareAltitude / std::tan(hac.innerGlideSlope);
  if (range <= flareRange) return range * std::tan(hac.innerGlideSlope);
  return hac.flareAltitude + (range - flareRange) * std::tan(hac.outerGlideSlope);
}

double groundTrackRange(const Target &target, int hacSide, const HacGeometry &hac, double lat,
                        double lon, double planetRadius, double &turnAngle,
                        double &turnRadius) {
  turnAngle = 0.0;
  turnRadius = hac.radius;
  if (!target.valid || planetRadius <= 0.0) return 0.0;

  // Position in the runway frame: x along the landing direction, so an
  // approaching vehicle has negative x; y to the right.
  const double range = nav::greatCircleRange(lat, lon, target.lat, target.lon, planetRadius);
  const double bearing = nav::greatCircleBearing(lat, lon, target.lat, target.lon);
  const double fromThreshold = nav::wrapPi(bearing + kPi - target.heading);
  const double x = range * std::cos(fromThreshold);
  const double y = range * std::sin(fromThreshold);

  const double centreX = -hac.finalDistance;
  const double centreY = hacSide * hac.radius;
  const double toCentreX = centreX - x;
  const double toCentreY = centreY - y;
  const double distanceToCentre = std::sqrt(toCentreX * toCentreX + toCentreY * toCentreY);

  // Sweep still to fly around the spiral, measured the way the vehicle turns.
  const double vehicleRadial = std::atan2(y - centreY, x - centreX);
  const double rolloutRadial = std::atan2(-centreY, -hac.finalDistance - centreX);
  double sweep = hacSide > 0 ? vehicleRadial - rolloutRadial : rolloutRadial - vehicleRadial;
  sweep = nav::wrapTwoPi(sweep);

  turnAngle = sweep;
  turnRadius = hac.radius + hac.radiusGain * sweep;

  const double aroundSpiral = hac.radius * sweep + 0.5 * hac.radiusGain * sweep * sweep;
  const double toSpiral = std::max(distanceToCentre - turnRadius, 0.0);
  return toSpiral + aroundSpiral + hac.finalDistance;
}

void ApproachSelector::configure(const VehicleProfile &profile, const PlanetModel &planet,
                                 const HacGeometry &hac) {
  vehicle_ = profile;
  planet_ = planet;
  hac_ = hac;
}

ApproachOption ApproachSelector::evaluate(const nav::Runway &runway, int end, int hacSide,
                                          const VehicleState &state,
                                          const nav::WindModel &wind) const {
  ApproachOption option;
  option.runwayEnd = end;
  option.hacSide = hacSide;
  option.target = runway.target(end);
  if (!option.target.valid) {
    option.rejection = "runway end invalid";
    return option;
  }

  const double planetRadius = planet_.meanRadius + option.target.elevation;
  const double g0 = planet_.meanRadius > 0.0
                        ? planet_.mu / (planet_.meanRadius * planet_.meanRadius)
                        : 9.81;

  double turnRadius = hac_.radius;
  option.requiredRange = groundTrackRange(option.target, hacSide, hac_, state.lat, state.lon,
                                          planetRadius, option.turnAngle, turnRadius);

  // Wind at the runway, not at the vehicle. This is the reason the wind model
  // is queried by position: the decision is about a place the vehicle has not
  // reached.
  const nav::Wind w = wind.at(option.target.lat, option.target.lon, option.target.elevation);
  const double alongLanding =
      w.north * std::cos(option.target.heading) + w.east * std::sin(option.target.heading);
  option.headwind = -alongLanding;
  option.crosswind = std::fabs(-w.north * std::sin(option.target.heading) +
                               w.east * std::cos(option.target.heading));

  // Energy this approach needs, and what the vehicle has. Both as energy over
  // weight, which is a height and therefore directly comparable.
  const double head = hac_.approachSpeed * hac_.approachSpeed / (2.0 * g0);
  option.requiredEnergy = glideSlopeAltitude(hac_, option.requiredRange) + head;

  const double available = (state.altitude - option.target.elevation) +
                           state.groundSpeed * state.groundSpeed / (2.0 * g0);
  option.energyMargin = available - option.requiredEnergy;

  // Corridor half width: what the approach can still spend, which is the extra
  // drag of the speedbrake over the run home. Symmetric for scoring, though the
  // consequences of the two sides are not.
  const double brakeCd = vehicle_.referenceArea > 0.0
                             ? vehicle_.speedbrakeDragArea / vehicle_.referenceArea
                             : 0.0;
  const double sound = planet_.speedOfSoundSL > 0.0 ? planet_.speedOfSoundSL : 340.0;
  const double cdClean = vehicle_.aero.drag(hac_.approachSpeed / sound, vehicle_.taemAoa);
  const double spendFraction = cdClean > 0.0 ? brakeCd / (cdClean + brakeCd) : 0.2;
  option.corridorHalfWidth =
      std::max(spendFraction * option.requiredRange * std::tan(hac_.outerGlideSlope), 1.0);

  // Feasibility. Low is fatal: an unpowered vehicle cannot make energy. High is
  // survivable only while the turn can still absorb it, and the turn shrinks as
  // the alignment angle is used up.
  if (option.energyMargin < -option.corridorHalfWidth) {
    option.rejection = "not enough energy to reach";
    option.feasible = false;
  } else if (option.energyMargin > 2.0 * option.corridorHalfWidth) {
    option.rejection = "too much energy to lose";
    option.feasible = false;
  } else {
    option.feasible = true;
  }

  // Cost. Distance from the aim point in the corridor, plus wind, plus the cost
  // of crossing the centreline to reach the far side.
  const double aim = kAimHigh * option.corridorHalfWidth;
  const double miss = std::fabs(option.energyMargin - aim) / option.corridorHalfWidth;

  double cost = kEnergyWeight * miss;
  if (option.headwind < 0.0) cost += kTailwindWeight * (-option.headwind);
  cost += kCrosswindWeight * option.crosswind;

  // Which side of the extended centreline the vehicle is on now. Putting the
  // alignment circle on the other side means crossing it.
  const double bearing =
      nav::greatCircleBearing(state.lat, state.lon, option.target.lat, option.target.lon);
  const double range =
      nav::greatCircleRange(state.lat, state.lon, option.target.lat, option.target.lon,
                            planetRadius);
  const double fromThreshold = nav::wrapPi(bearing + kPi - option.target.heading);
  const double y = range * std::sin(fromThreshold);
  const int vehicleSide = y >= 0.0 ? 1 : -1;
  if (vehicleSide != hacSide) cost += kCrossoverPenalty;

  option.cost = option.feasible ? cost : cost + 1000.0;
  return option;
}

ApproachOption ApproachSelector::select(const nav::Runway &runway, const VehicleState &state,
                                        const nav::WindModel &wind,
                                        std::vector<ApproachOption> *options) const {
  ApproachOption best;
  bool haveBest = false;

  for (int end = 0; end < 2; ++end) {
    for (int side = -1; side <= 1; side += 2) {
      const ApproachOption option = evaluate(runway, end, side, state, wind);
      if (options) options->push_back(option);
      if (!haveBest || option.cost < best.cost) {
        best = option;
        haveBest = true;
      }
    }
  }
  return best;
}

}  // namespace terminal
}  // namespace deorb
