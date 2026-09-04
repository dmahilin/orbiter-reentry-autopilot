#include "deorb/core/terminal/RouteTracker.h"

#include <algorithm>
#include <cmath>

#include "deorb/core/plan/CircleTangent.h"

namespace deorb {
namespace terminal {

namespace {

constexpr double kPi = 3.14159265358979323846;

// How far the cross-track error is looked ahead, as a time.
//
// The law is cross-track plus its rate, and the ratio between the two gains is
// a time: the horizon over which the offset is asked to close. Six seconds is
// long enough that the vehicle does not chase noise and short enough that a
// kilometre of offset at three hundred metres a second is a demand the bank
// limit can actually meet.
//
// CANDIDATE. It is the only tuning number in this file and the harness should
// sweep it; everything else is geometry.
constexpr double kLookAhead = 6.0;  // [s]

// The offset at which the tracker is willing to spend its whole bank margin.
//
// Inside it the correction is proportional and gentle; outside it the demand
// saturates at the margin and the vehicle simply turns as hard as it is allowed
// until it is back. Stated as a distance rather than as a gain so that it can
// be reasoned about: five hundred metres is about the width the final approach
// has to hold anyway.
//
// CANDIDATE.
constexpr double kSaturationOffset = 500.0;  // [m]

double wrapPi(double a) {
  while (a > kPi) a -= 2.0 * kPi;
  while (a < -kPi) a += 2.0 * kPi;
  return a;
}

}  // namespace

void RouteTracker::configure(const VehicleProfile &profile, const PlanetModel &planet) {
  vehicle_ = profile;
  gravity_ = planet.meanRadius > 0.0 ? planet.mu / (planet.meanRadius * planet.meanRadius)
                                     : 9.81;
  ready_ = vehicle_.approachBankLimit > 0.0 && gravity_ > 0.0;
}

RouteTrackerState RouteTracker::update(const plan::Route &route, double x, double y,
                                       double heading, double speed) const {
  RouteTrackerState s;
  if (!ready_ || !route.valid || route.legs.empty()) return s;

  // WHICH LEG. By geometry, not by a condition: the leg whose own segment the
  // vehicle is nearest to, taken in order so that a route which passes close to
  // itself - a full loop does exactly that - advances rather than jumping back.
  //
  // The old machinery decided this with tests on heading and offset, and that
  // is how it came to believe it was on a circle it had never joined.
  double bestDistance = 0.0;
  bool haveBest = false;
  double bestAlong = 0.0;
  double bestCross = 0.0;
  double bestTangentX = 1.0, bestTangentY = 0.0;
  double bestCurvature = 0.0;  // signed: positive turns left
  std::size_t bestLeg = 0;

  for (std::size_t i = 0; i < route.legs.size(); ++i) {
    const plan::RouteLeg &leg = route.legs[i];
    if (leg.length <= 0.0) continue;

    double along = 0.0, cross = 0.0, tx = 1.0, ty = 0.0, curvature = 0.0;

    if (leg.kind == plan::RouteLeg::Kind::Line) {
      const double dx = leg.endX - leg.startX;
      const double dy = leg.endY - leg.startY;
      const double n = std::sqrt(dx * dx + dy * dy);
      if (!(n > 0.0)) continue;
      tx = dx / n;
      ty = dy / n;
      const double rx = x - leg.startX;
      const double ry = y - leg.startY;
      along = rx * tx + ry * ty;
      // Left of the direction of travel is positive, which is the convention
      // nav::crossTrackToLine states and the lateral loop already uses.
      cross = -rx * ty + ry * tx;
    } else {
      const plan::OrientedCircle circle{leg.centreX, leg.centreY, leg.radius, leg.direction};
      const double rx = x - leg.centreX;
      const double ry = y - leg.centreY;
      const double n = std::sqrt(rx * rx + ry * ry);
      if (!(n > 0.0)) continue;

      // Outside the circle is further from the centre; whether that is left or
      // right of the path depends on which way the arc is flown.
      cross = leg.direction > 0 ? (leg.radius - n) : (n - leg.radius);

      // The nearest point of the circle, and how far round the arc it is.
      const double px = leg.centreX + leg.radius * rx / n;
      const double py = leg.centreY + leg.radius * ry / n;
      along = plan::arcSweep(circle, leg.startX, leg.startY, px, py) * leg.radius;

      plan::circleHeadingAt(circle, px, py, tx, ty);
      curvature = leg.direction > 0 ? 1.0 / leg.radius : -1.0 / leg.radius;
    }

    // Past the end of a leg is not a candidate for it; before the start is,
    // because a vehicle joining the route from outside is legitimately short of
    // the first leg's beginning.
    if (along > leg.length) continue;

    const double distance = std::fabs(cross) + (along < 0.0 ? -along : 0.0);
    if (!haveBest || distance < bestDistance) {
      haveBest = true;
      bestDistance = distance;
      bestLeg = i;
      bestAlong = std::max(0.0, along);
      bestCross = cross;
      bestTangentX = tx;
      bestTangentY = ty;
      bestCurvature = curvature;
    }
  }

  if (!haveBest) {
    // Past the end of everything: hold the LAST LEG'S OWN DIRECTION, with real
    // cross-track to its extension, so the vehicle is still given a heading
    // rather than nothing at all.
    //
    // The Line branch below existed only for arcs until 2026-09-02, and for
    // the final straight the tangent stayed at its (1, 0) initialiser - due
    // east in the plane - so the cross rate was a fiction of the runway's
    // compass direction. On the Edwards flight the vehicle crossed the
    // threshold on the centreline at 13 m and was commanded a saturated forty
    // degrees of bank from exactly this code. The touchdown stage no longer
    // listens to the route at all, but whatever still reads this fallback gets
    // the geometry of the leg, not an initialiser.
    bestLeg = route.legs.size() - 1;
    const plan::RouteLeg &leg = route.legs[bestLeg];
    bestAlong = leg.length;
    bestCross = 0.0;
    if (leg.kind == plan::RouteLeg::Kind::Arc) {
      const plan::OrientedCircle circle{leg.centreX, leg.centreY, leg.radius, leg.direction};
      plan::circleHeadingAt(circle, leg.endX, leg.endY, bestTangentX, bestTangentY);
      bestCurvature = leg.direction > 0 ? 1.0 / leg.radius : -1.0 / leg.radius;
    } else {
      const double dx = leg.endX - leg.startX;
      const double dy = leg.endY - leg.startY;
      const double n = std::sqrt(dx * dx + dy * dy);
      if (n > 0.0) {
        bestTangentX = dx / n;
        bestTangentY = dy / n;
        const double rx = x - leg.startX;
        const double ry = y - leg.startY;
        bestCross = -rx * bestTangentY + ry * bestTangentX;
      }
      bestCurvature = 0.0;
    }
  }

  s.valid = true;
  s.leg = bestLeg;
  s.alongLeg = bestAlong;
  s.crossTrack = bestCross;

  // The legs now carry the whole path, final straight included, so the
  // remaining distance is their sum and nothing else; seeding it with
  // joinDistance, as this did while the straight was a scalar, would count
  // those metres twice.
  double left = 0.0;
  for (std::size_t i = bestLeg; i < route.legs.size(); ++i) {
    left += route.legs[i].length - (i == bestLeg ? bestAlong : 0.0);
  }
  s.remaining = left;

  // The vehicle is on the final turn once it is tracking the LAST ARC - the
  // join arc - or anything after it. The planner reads this and stops moving
  // the join circle: a circle that shifts under a vehicle already flying it is
  // a step in the error with no cause the tracker can see. Counted from the
  // last arc rather than the last leg, because the final straight is a leg now
  // and the freeze must hold on it too.
  std::size_t lastArc = route.legs.size();
  for (std::size_t i = route.legs.size(); i-- > 0;) {
    if (route.legs[i].kind == plan::RouteLeg::Kind::Arc) {
      lastArc = i;
      break;
    }
  }
  s.onFinalTurn = lastArc < route.legs.size() && bestLeg >= lastArc;

  // The rate the offset is changing at, which is the along-track velocity
  // resolved onto the leg's own left normal. Positive means opening.
  const double hx = std::sin(heading);
  const double hy = std::cos(heading);
  s.crossRate = speed * (-hx * bestTangentY + hy * bestTangentX);

  // FEED FORWARD. An arc needs bank even when flown exactly, and it is not an
  // error: tan(bank) = v^2 / (g R), signed by which way the arc turns. Without
  // this every arc is flown wide by precisely the bank the arc needed, and the
  // cross-track term then has to earn it back - which is a lag, not a loop.
  //
  // THE TWO SIGN CONVENTIONS ARE OPPOSITE, AND THAT IS WHAT THE MINUS IS FOR.
  // In the plan a positive direction is anticlockwise, which turns LEFT. In the
  // vehicle a positive bank is right wing down, which turns RIGHT. Written
  // without the negation - as it was until 2026-09-01 - the tracker banks away
  // from every arc it is handed. Seen on the Habana entry at 9711 s: the route
  // turned left towards a threshold 380 km to the left and the vehicle held a
  // right bank through the whole arc. Straight legs were unaffected, because a
  // line has no curvature and only the cross-track term acts there, which is
  // exactly why the final approach looked right while nothing above it did.
  s.feedForwardBank = std::atan(-bestCurvature * speed * speed / gravity_);

  // THE CORRECTION. Cross-track plus its rate, over a horizon: the quantity
  // that has to go to zero is the offset the vehicle will HAVE in kLookAhead
  // seconds, not the one it has now.
  const double predicted = s.crossTrack + kLookAhead * s.crossRate;

  // Turned into a bank the same way the feed forward is, so the two are in the
  // same units and simply add. Left of the path means turn right, which is a
  // positive bank in this project's convention, hence the sign.
  // THE CLAMP BELONGS TO THE LEG, not to the whole route.
  //
  // approach_bank_limit_deg is an operational ceiling for the alignment turn at
  // two or three kilometres, taken from transport practice, and it was applied
  // flat from the terminal interface to touchdown - so a turn planned at the
  // load ceiling could never be flown. The last arc and the final straight keep
  // it; everything before them is limited by what the vehicle has.
  const bool nearTheGround = s.onFinalTurn;
  const double bankLimit =
      nearTheGround ? vehicle_.approachBankLimit
                    : std::max(vehicle_.approachBankLimit,
                               vehicle_.maxLoadFactor > 1.0
                                   ? std::acos(1.0 / vehicle_.maxLoadFactor)
                                   : vehicle_.approachBankLimit);
  const double margin = std::max(bankLimit - std::fabs(s.feedForwardBank), 0.0);
  const double fraction =
      std::clamp(predicted / kSaturationOffset, -1.0, 1.0);
  const double correction = fraction * margin;

  s.commandedBank = std::clamp(s.feedForwardBank + correction, -bankLimit, bankLimit);

  // The heading error is not used to command anything - the offset already
  // contains it through crossRate - but a vehicle pointing backwards is a state
  // the offset alone reads as small, so it is worth having the number.
  (void)wrapPi(heading);
  return s;
}

}  // namespace terminal
}  // namespace deorb
