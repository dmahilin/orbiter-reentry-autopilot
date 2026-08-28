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
// Ground track dominates, then the energy fit, then the wind. Nothing here
// charges for a cost the geometry has already counted.
// Ground track, in units of the shortest approach the runway offers. This is
// the primary term: an approach twice as long costs two, which no energy fit
// can outweigh. It exists because the energy term alone cannot distinguish a
// good long approach from an absurd one, and at the terminal interface it
// always prefers the absurd one.
constexpr double kRangeWeight = 1.0;
constexpr double kEnergyWeight = 1.0;
constexpr double kTailwindWeight = 0.06;   // per m/s of tailwind
constexpr double kCrosswindWeight = 0.02;  // per m/s

}  // namespace

double glideSlopeAltitude(const HacGeometry &hac, double range) {
  // Kept as a name because callers use it; the definition now lives in
  // HacGeometry and is the same one the terminal phase flies.
  //
  // This function used to build its own two-segment path out of the two slopes
  // and a flare height, inventing a shallow segment flareEntry / tan(1.5 deg) =
  // 30.5 km long and ignoring both aim points. It therefore priced every long
  // approach 9591.6 m cheaper than the path the vehicle would actually be asked
  // to fly, and that number is not an estimate: measured on 2026-08-25 the
  // selection reported 22250 m of surplus against the terminal's 12658, a
  // difference of 9592, at the same instant.
  return referenceHeight(hac, range);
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
  // Direction matters and getting it backwards costs the complement of the
  // turn, not a small error.
  //
  // At the rollout point the vehicle is at radial -pi/2 from the centre and
  // heading along the runway. Differentiating the circle there shows the
  // heading points along +x when the radial angle is INCREASING, so flying
  // forward means the radial increases and a vehicle still to arrive sits at a
  // smaller angle. The turn remaining is therefore rollout minus vehicle for a
  // right-hand cone, and the reverse for a left-hand one.
  //
  // Written the other way round it returns 270 degrees where the answer is 90,
  // which inflates the predicted range by tens of kilometres and quietly
  // corrupts every reference downstream of it.
  double sweep = hacSide > 0 ? rolloutRadial - vehicleRadial : vehicleRadial - rolloutRadial;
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
  // Only a deficit rejects. A surplus is what the approach is built to absorb.
  //
  // This used to reject a surplus larger than twice the corridor, which
  // contradicts the paragraph above it: being high is recoverable with the
  // speedbrake and the alignment turn, being low is not recoverable at all. It
  // also fires every single time. At the terminal interface the vehicle is
  // doing 650 m/s, which is twenty-one kilometres of energy height on its own,
  // while requiredEnergy assumes it arrives at approach speed. The surplus is
  // therefore structural, not exceptional.
  //
  // Measured on 2026-08-25, the four candidates at handover:
  //
  //   end 0, 71 km, 75 deg of turn, surplus 19.5 km   REJECTED
  //   end 0, 71 km, 93 deg of turn, surplus 19.5 km   REJECTED
  //   end 1, 121 km, 268 deg of turn, surplus 1.1 km  chosen
  //
  // Both sensible approaches were thrown out for having the energy the spiral
  // and the speedbrake exist to spend, and the vehicle was sent to the far
  // threshold the long way round. It crashed twenty-four kilometres short.
  if (option.energyMargin < -option.corridorHalfWidth) {
    option.rejection = "not enough energy to reach";
    option.feasible = false;
  } else {
    option.feasible = true;
  }

  // Cost. Distance from the aim point in the corridor, plus wind, plus the cost
  // of crossing the centreline to reach the far side.
  const double aim = kAimHigh * option.corridorHalfWidth;
  const double miss = std::fabs(option.energyMargin - aim) / option.corridorHalfWidth;

  // Range first, energy second.
  //
  // Scoring on the energy miss alone picks the longest approach available
  // whenever the vehicle has energy to spare, and at the terminal interface it
  // always has: it arrives at 650 m/s, which is twenty-one kilometres of energy
  // height, against a reference profile that is a pure altitude line and has
  // nowhere to put it. Worse, the miss is divided by a corridor that is itself
  // proportional to the required range, so a longer approach is scored against
  // a wider corridor and wins BECAUSE it is longer.
  //
  // Measured on 2026-08-25: an approach needing 116 km of ground track scored
  // 0.17 against 1.18 for the one needing 72, and the vehicle was sent to the
  // far threshold and round the back of its own alignment cone. It crashed
  // twenty-four kilometres short.
  //
  // Surplus energy at the interface is not a reason to fly to the far end of
  // the runway. It is what the alignment spiral and the speedbrake exist to
  // absorb, and both are sized for it. So the primary term is the ground track
  // itself, normalised by the shortest approach this runway offers, and the
  // energy fit is what breaks ties between approaches of similar length.
  const double shortest = std::max(hac_.finalDistance + 2.0 * hac_.radius, 1.0);
  double cost = kRangeWeight * (option.requiredRange / shortest) + kEnergyWeight * miss;
  if (option.headwind < 0.0) cost += kTailwindWeight * (-option.headwind);
  cost += kCrosswindWeight * option.crosswind;

  // No penalty for being on the far side of the centreline.
  //
  // There used to be one, a flat 0.35, on the reasoning that reaching a cone on
  // the other side costs extra turning. It does, and groundTrackRange has
  // already charged for it: that function walks the actual path to that cone,
  // across the centreline and round the circle, and returns its length. Adding
  // a constant on top counts the same cost twice, the second time with an
  // invented coefficient.
  //
  // It was not a small distortion either. On 2026-08-25 the two candidates for
  // the near threshold scored 5.497 and 5.144, a difference of 0.353, so the
  // penalty and nothing else decided which cone the vehicle flew to.

  option.cost = option.feasible ? cost : cost + 1000.0;
  return option;
}

ApproachOption ApproachSelector::select(const nav::Runway &runway, const VehicleState &state,
                                        const nav::WindModel &wind,
                                        std::vector<ApproachOption> *options,
                                        int preferredEnd, const bool *reachable) const {
  // All four, always. The preference decides between them afterwards; it never
  // decides which ones get looked at.
  ApproachOption all[4];
  int count = 0;
  for (int end = 0; end < 2; ++end) {
    for (int side = -1; side <= 1; side += 2) {
      all[count] = evaluate(runway, end, side, state, wind);
      all[count].reachable = reachable ? reachable[optionIndex(end, side)] : true;
      if (options) options->push_back(all[count]);
      ++count;
    }
  }

  // Four passes, in order of what the pilot would want, hardest constraint
  // first:
  //
  //   named end, reachable, flyable   what was asked for
  //   reachable and flyable           the instruction yields rather than the
  //                                   landing - the other way round is a
  //                                   disappointment, not landing is not
  //   reachable                       the terminal phase dislikes what it will
  //                                   arrive with, but the vehicle can at least
  //                                   be flown there, which beats anywhere it
  //                                   cannot
  //   any at all                      nothing survives and the cheapest bad
  //                                   option is still the one to report
  //
  // Written as passes rather than as a weighted penalty, because a penalty has
  // to be a number and any number is either large enough to override the
  // constraint below it or small enough to be overridden by rounding. The rule
  // here has no number in it.
  const bool wantEnd = preferredEnd == 0 || preferredEnd == 1;
  for (int pass = 0; pass < 4; ++pass) {
    ApproachOption best;
    bool haveBest = false;
    for (int i = 0; i < count; ++i) {
      if (pass == 0 &&
          (!wantEnd || all[i].runwayEnd != preferredEnd || !all[i].reachable || !all[i].feasible))
        continue;
      if (pass == 1 && (!all[i].reachable || !all[i].feasible)) continue;
      if (pass == 2 && !all[i].reachable) continue;
      if (!haveBest || all[i].cost < best.cost) {
        best = all[i];
        haveBest = true;
      }
    }
    if (haveBest) return best;
  }

  return ApproachOption{};
}

}  // namespace terminal
}  // namespace deorb
