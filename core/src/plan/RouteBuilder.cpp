#include "deorb/core/plan/RouteBuilder.h"

#include <algorithm>
#include <cmath>

#include "deorb/core/nav/Nav.h"
#include "deorb/core/plan/CircleTangent.h"
#include "deorb/core/terminal/ApproachSelector.h"

namespace deorb {
namespace plan {

namespace {

// The bank the turns are PLANNED at.
//
// Not the limit. approach_bank_limit_deg is 40 degrees and that is where the
// vehicle runs out of authority; planning every circle there would leave the
// tracking loop nothing to hold the radius with, and a route the vehicle can
// only fly by being perfect is a route it cannot fly. Thirty degrees keeps
// about a third of the turn rate in reserve.
//
// CANDIDATE. It sets the radius of every circle in the plan, so the harness
// should sweep it; what it must not be is equal to the limit.
constexpr double kNominalBank = 30.0 * 3.14159265358979323846 / 180.0;

// Where along the glide slope a direct join is allowed to finish, as a distance
// from the threshold.
//
// Below the cone point the route can join the slope closer in, which is how a
// vehicle short of energy saves track. The floor is not geometric but a
// stabilisation margin: the vehicle has to leave the turn, settle its heading
// and its speed, and only then meet the flare. At this distance the slope is
// about 1.6 km up and the flare begins at 800 m, so the floor leaves roughly
// two and a half kilometres of straight.
//
// CANDIDATE, and the owner named the quantity it has to buy rather than the
// number: enough final to stabilise on.
constexpr double kJoinFloor = 6500.0;  // [m] from the threshold

// How finely the join point is searched along the axis.
//
// Coarse on purpose. This runs once per plan and the answer is smooth in the
// join distance, so the scan is a bracket rather than a solution; nothing here
// needs the precision that would cost frames. Forty steps over the eight and a
// half kilometres between the floor and the cone point is 210 m of resolution,
// which is far below what the energy band can distinguish.
constexpr int kJoinSteps = 40;

// Where in its band the selection wants the requirement to sit.
//
// Zero is the clean end, where the speedbrake is not needed at all and any
// shortfall is unrecoverable; one is the braked end, where the brake is out the
// whole way and any surplus is unrecoverable. The owner chose BELOW the middle:
// near the clean side, because surplus can be absorbed and deficit cannot, but
// not against the wall.
constexpr double kBandTarget = 0.30;

}  // namespace

void RouteBuilder::configure(const VehicleProfile &profile, const PlanetModel &planet,
                             const GuidanceParams &guidance, const terminal::HacGeometry &hac,
                             const nav::Runway &runway) {
  ready_ = false;
  vehicle_ = profile;
  planet_ = planet;
  guidance_ = guidance;
  hac_ = hac;
  profile_.configure(guidance, planet, profile);
  if (!runway.valid || !hac.valid()) return;

  const Target ends[2] = {runway.target(0), runway.target(1)};
  if (!ends[0].valid || !ends[1].valid) return;

  elevation_ = runway.elevation;
  const double radius = planet_.meanRadius + elevation_;
  if (radius <= 0.0) return;
  gravity_ = planet_.meanRadius > 0.0 ? planet_.mu / (planet_.meanRadius * planet_.meanRadius)
                                      : 9.81;

  // Anchored at the runway midpoint, the same frame the capture zone uses, so
  // that a route and a window can be compared without a second projection.
  lat0_ = 0.5 * (ends[0].lat + ends[1].lat);
  lon0_ = ends[0].lon + 0.5 * nav::wrapPi(ends[1].lon - ends[0].lon);
  metresPerRadLat_ = radius;
  metresPerRadLon_ = radius * std::cos(lat0_);
  if (std::fabs(metresPerRadLon_) < 1.0) return;  // a runway at a pole

  int n = 0;
  for (int end = 0; end < 2; ++end) {
    double tx = 0.0, ty = 0.0, ox = 0.0, oy = 0.0;
    toPlane(ends[end].lat, ends[end].lon, tx, ty);
    toPlane(ends[1 - end].lat, ends[1 - end].lon, ox, oy);

    // Outward along the approach, taken from the chord rather than from the
    // stated heading so the two ends are exactly anti-parallel in the plane.
    const double dx = tx - ox;
    const double dy = ty - oy;
    const double len = std::sqrt(dx * dx + dy * dy);
    if (len < 1.0) return;

    for (int side = -1; side <= 1; side += 2) {
      Approach &a = approaches_[n++];
      a.end = end;
      a.side = side;
      a.thresholdX = tx;
      a.thresholdY = ty;
      a.outX = dx / len;
      a.outY = dy / len;
    }
  }

  ready_ = true;
}

void RouteBuilder::toPlane(double lat, double lon, double &x, double &y) const {
  x = nav::wrapPi(lon - lon0_) * metresPerRadLon_;
  y = (lat - lat0_) * metresPerRadLat_;
}

void RouteBuilder::fromPlane(double x, double y, double &lat, double &lon) const {
  lat = lat0_ + y / metresPerRadLat_;
  lon = nav::wrapPi(lon0_ + x / metresPerRadLon_);
}

double RouteBuilder::seamSpeed(double joinDistance) const {
  // The speed the glide slope is flown at where the route meets it.
  //
  // The slope holds a constant dynamic pressure, so its true airspeed rises
  // with height, and the height is the slope's own at this distance. This is
  // what makes the join seamless in speed as well as in position and heading -
  // the owner's requirement that nothing sudden touch the energy at the seam.
  const double h = terminal::glideSlopeAltitude(hac_, joinDistance);
  const double rho = planet_.density(h + elevation_);
  if (!(rho > 0.0) || !(hac_.referenceDynPressure > 0.0)) return hac_.approachSpeed;
  return std::sqrt(2.0 * hac_.referenceDynPressure / rho);
}

double RouteBuilder::joinRadius(double joinDistance) const {
  const double v = seamSpeed(joinDistance);
  const double t = std::tan(kNominalBank);
  if (!(t > 0.0) || !(gravity_ > 0.0)) return hac_.radius;
  return v * v / (gravity_ * t);
}

double RouteBuilder::requiredEnergy(double trackLength) const {
  const double head = hac_.approachSpeed * hac_.approachSpeed / (2.0 * gravity_);
  return terminal::glideSlopeAltitude(hac_, trackLength) + head;
}

double RouteBuilder::bandHalfWidth(double trackLength) const {
  return terminal::corridorHalfWidth(vehicle_, planet_, hac_, trackLength);
}

void RouteBuilder::glideBand(double trackLength, double &least, double &most) const {
  const double need = requiredEnergy(trackLength);
  const double half = bandHalfWidth(trackLength);
  least = need - half;
  most = need + half;
}

void RouteBuilder::entryRangeBand(double fromSpeed, double altitude, double &shortest,
                                  double &longest) const {
  shortest = 0.0;
  longest = 0.0;
  if (!(planet_.meanRadius > 0.0)) return;
  const double radius = planet_.meanRadius + std::max(altitude, 0.0);

  // The footprint, which is the same object the deorbit burn is accepted
  // against, so the route cannot disagree with the burn about what the entry
  // can fly. Its edges ARE the two ends of the profile scale: minRange at the
  // maximum scale, where most drag covers least ground, and maxRange at the
  // minimum.
  //
  // It integrates down to the terminal interface Mach, which is the only place
  // survives, and it survives as the bottom of the drag profile's own validity
  // rather than as a handover: below it the profile is not a description of
  // anything. The glide slope covers the rest, and the route charges the whole
  // path to the entry because there is nobody else to charge it to.
  const guidance::Footprint fp = profile_.footprint(fromSpeed, radius);
  shortest = fp.minRange;
  longest = fp.maxRange;
}

void RouteBuilder::joinCircle(const Approach &a, double joinDistance, double &cx, double &cy,
                              double &radius, int &direction, double &exitX,
                              double &exitY) const {
  radius = joinRadius(joinDistance);

  // The point on the axis the circle touches, and where the vehicle leaves it.
  exitX = a.thresholdX + joinDistance * a.outX;
  exitY = a.thresholdY + joinDistance * a.outY;

  // Beside the centreline, on the right of the LANDING direction for side +1.
  // Landing runs against outward, so a quarter turn anticlockwise from outward
  // points at the circle on that side.
  cx = exitX + a.side * radius * (-a.outY);
  cy = exitY + a.side * radius * (a.outX);

  // A circle on the right is flown clockwise: the vehicle comes off it at the
  // touch point already pointing down the runway. That is the whole reason the
  // exit is seamless in heading.
  direction = -a.side;
}

void RouteBuilder::addCandidates(const Approach &a, double joinDistance, double px, double py,
                                 double hx, double hy, double speed, double energy,
                                 double shortest, double longest,
                                 std::vector<Route> &out) const {
  double cx = 0.0, cy = 0.0, r2 = 0.0, ex = 0.0, ey = 0.0;
  int d2 = 1;
  joinCircle(a, joinDistance, cx, cy, r2, d2, ex, ey);

  const OrientedCircle join{cx, cy, r2, d2};

  // The vehicle's own turn circle. Its radius is the one the speed it HAS
  // needs, which is exact: this arc is flown first, and flown while the vehicle
  // is still at that speed. It decelerates along the arc, so the radius drawn
  // is the largest the vehicle will need - it can always turn tighter than the
  // plan, never wider.
  // THE TURNING ARC IS BANKED AS HARD AS THE LOAD LIMIT ALLOWS.
  //
  // The owner's decision of 2026-09-01: thirty degrees belongs to the LAST arc,
  // the one that rolls out on the landing straight, where precision matters
  // more than dissipation. Every arc before it exists to lose energy and to
  // turn, and both are bought with bank.
  //
  // Planned at the load ceiling - 3 g, so acos(1/3) = 70.5 degrees. What thirty
  // degrees cost, measured on the Atlantis flight of 2026-09-04: at Mach 1 the
  // vehicle's own turn circle came out at 18 km radius with the runway 25 km
  // away, so no candidate could turn tightly enough to line up and the planner
  // sent a vehicle that could plainly have flown straight in around a 53 km
  // loop it had no energy for. At the load ceiling that circle is 3.7 km.
  const double loadBank =
      vehicle_.maxLoadFactor > 1.0
          ? std::min(std::acos(1.0 / vehicle_.maxLoadFactor), vehicle_.maxBankAngle)
          : kNominalBank;
  const double t = std::tan(loadBank);
  const double r1 = (t > 0.0 && gravity_ > 0.0) ? speed * speed / (gravity_ * t) : 0.0;
  if (!(r1 > 0.0)) return;

  for (int d1 = -1; d1 <= 1; d1 += 2) {
    // d1 = +1 puts the centre to the left and the vehicle runs anticlockwise.
    const OrientedCircle start{px - d1 * r1 * hy, py + d1 * r1 * hx, r1, d1};

    CircleTangent tangents[2];
    const int found = orientedTangents(start, join, tangents);
    for (int i = 0; i < found; ++i) {
      const CircleTangent &tg = tangents[i];

      const double sweep1 = arcSweep(start, px, py, tg.fromX, tg.fromY);
      const double sweep2 = arcSweep(join, tg.toX, tg.toY, ex, ey);
      const double length = sweep1 * r1 + tg.length + sweep2 * r2;

      Route route;
      route.valid = true;
      route.runwayEnd = a.end;
      route.coneSide = a.side;
      route.firstTurn = d1;
      route.joinDistance = joinDistance;

      RouteLeg arc1;
      arc1.kind = RouteLeg::Kind::Arc;
      arc1.startX = px;
      arc1.startY = py;
      arc1.endX = tg.fromX;
      arc1.endY = tg.fromY;
      arc1.centreX = start.x;
      arc1.centreY = start.y;
      arc1.radius = r1;
      arc1.direction = d1;
      arc1.length = sweep1 * r1;
      arc1.entrySpeed = speed;
      route.legs.push_back(arc1);

      RouteLeg line;
      line.kind = RouteLeg::Kind::Line;
      line.startX = tg.fromX;
      line.startY = tg.fromY;
      line.endX = tg.toX;
      line.endY = tg.toY;
      line.length = tg.length;
      line.entrySpeed = speed;
      route.legs.push_back(line);

      RouteLeg arc2;
      arc2.kind = RouteLeg::Kind::Arc;
      arc2.startX = tg.toX;
      arc2.startY = tg.toY;
      arc2.endX = ex;
      arc2.endY = ey;
      arc2.centreX = cx;
      arc2.centreY = cy;
      arc2.radius = r2;
      arc2.direction = d2;
      arc2.length = sweep2 * r2;
      arc2.entrySpeed = seamSpeed(joinDistance);
      route.legs.push_back(arc2);

      // THE FINAL STRAIGHT IS A LEG, not a scalar. Until 2026-09-01 the route
      // ended at the join-arc exit and the 6.5 km to the threshold existed only
      // as joinDistance. One metre past that exit the tracker's past-the-end
      // fallback held the ARC's curvature with the cross-track pinned to zero,
      // and since the terminal branch flies the tracker's bank to touchdown,
      // the vehicle was commanded a standing turn through the whole final and
      // the flare. Found by the review of this date. With the straight a real
      // leg, the tracker measures genuine cross-track to the centreline and
      // the feed-forward on final is zero because a line has no curvature.
      RouteLeg finalLeg;
      finalLeg.kind = RouteLeg::Kind::Line;
      finalLeg.startX = ex;
      finalLeg.startY = ey;
      finalLeg.endX = a.thresholdX;
      finalLeg.endY = a.thresholdY;
      finalLeg.length = joinDistance;
      finalLeg.entrySpeed = seamSpeed(joinDistance);
      route.legs.push_back(finalLeg);

      route.totalLength = length + joinDistance;

      // THE ROUTE IS PRICED IN TWO PIECES, joined at the terminal interface.
      //
      // The owner found the need for this by asking what happens at Mach 7 and
      // 30 km: the vehicle carries 257 km of energy height there, and the glide
      // slope prices even a 300 km track at 110, so the planner refused a state
      // it had just been given responsibility for. Measured against flown
      // entries, the real trajectory sheds about one and a half times what a 20
      // degree glide would over the same ground - the glide slope is simply the
      // wrong model above roughly Mach 3.
      //
      // The TERMINAL part is the last turn and the glide slope. The vehicle
      // arrives at the start of it on the reference, so its energy is settled
      // by construction and it offers no freedom. The ENTRY part is everything
      // above - the first arc and the tangent - and that is where the choosing
      // happens, because the profile scale is the entry's own lever and the
      // route length is what has to fit inside what that lever can fly.
      // THE SPLIT HAS TO BE THE SAME PLACE FOR BOTH MODELS, and it was not.
      //
      // The entry band is the ground the drag profile can cover getting from
      // this speed down to the terminal interface. At that interface the
      // vehicle is around thirty kilometres up, and descending from there on a
      // twenty degree slope takes 84 km of ground. The terminal part of the
      // route as drawn - the last arc plus the glide slope - is 23 to 33 km.
      // So the entry was being charged with everything except thirty
      // kilometres of a path that actually needs eighty, and came out fifty to
      // sixty kilometres too long for its own band. That is why no route ever
      // closed, and why the owner could fly the same descent by hand and land:
      // the vehicle was fine, the arithmetic was not.
      //
      // The terminal part is therefore what the terminal phase actually walks -
      // its own consumedRange for the height it starts at, the same number the
      // guidance is given for its range control - and the entry gets the rest.
      // The owner's wider point stands and is the end state this is a step
      // towards: the terminal phase is ours to shape, so the right model is one
      // energy equation over the whole path rather than two bands spliced at a
      // seam nobody checks.
      // THE WHOLE ROUTE IS THE ENTRY'S, because there is no handover any more.
      //
      // The owner: those seven hundred metres a second should have been gone
      // long ago. TAEM begins at Mach 9, where the attitude stops being thermal
      // protection, and the route is flown from there to the wheels by one law.
      // Splitting it at 700 was the last place that number still divided
      // anything, and it was doing real damage: the band was the ground the
      // profile covers down to 700, the vehicle is thirty kilometres up when it
      // gets there, descending from thirty kilometres on a twenty degree slope
      // takes 84 km of ground, and the route allowed 23 to 33. The entry came
      // out fifty to sixty kilometres too long for its own band and no route
      // ever closed - while the owner flew the same descent by hand and landed,
      // which is what proved the arithmetic wrong rather than the vehicle.
      route.terminalLength = 0.0;
      route.entryLength = route.totalLength;

      route.energyAvailable = energy;
      route.pricedAsEntry = longest > shortest;

      if (route.pricedAsEntry) {
        // The band is in GROUND TRACK rather than in energy, because that is
        // the quantity the profile scale moves and the one the route has.
        route.dissipationLeast = shortest;
        route.dissipationMost = longest;
        route.admissible = route.entryLength >= shortest && route.entryLength <= longest;
        // Zero at the clean end and one at full drag, the same orientation the
        // glide-slope band uses: a route as long as the stretched profile can
        // fly leaves nothing for a shortfall, and one as short as full drag can
        // fly leaves nothing for a surplus.
        route.bandPosition = (longest - route.entryLength) / (longest - shortest);
      } else {
        // Already below the interface, and then the glide slope is the whole
        // story and prices it the way it always did.
        const double need = requiredEnergy(route.totalLength);
        const double half = bandHalfWidth(route.totalLength);
        route.dissipationLeast = need - half;
        route.dissipationMost = need + half;
        route.admissible = energy >= route.dissipationLeast && energy <= route.dissipationMost;
        route.bandPosition = half > 0.0 ? (energy - route.dissipationLeast) / (2.0 * half) : 0.0;
      }

      out.push_back(route);
    }
  }
}

std::vector<Route> RouteBuilder::candidates(double lat, double lon, double heading,
                                            double speed, double altitude,
                                            int preferredEnd) const {
  std::vector<Route> out;
  if (!ready_ || !(speed > 0.0)) return out;

  double px = 0.0, py = 0.0;
  toPlane(lat, lon, px, py);
  const double hx = std::sin(heading);
  const double hy = std::cos(heading);

  // Energy above the runway, as a height: what is there to be spent.
  //
  // THE ARGUMENT IS A HEIGHT ABOVE THE SURFACE, NOT A RADIUS FROM THE CENTRE.
  // It is Orbiter's GetAltitude, straight through Autopilot::updateRoute. Both
  // lines below read it as a radius until 2026-09-01 and both were wrong by the
  // size of the planet:
  //
  //   The energy subtracted the mean radius from an altitude, so the energy
  //   "available" came out at about minus 6357 km. Every band position the
  //   planner has ever reported below the interface was that number divided by
  //   the band width, which is why the MFD showed -72 on a vehicle whose real
  //   shortfall was one band. Reproduced exactly from the recording of
  //   2026-09-01: computed -72.005 against -72.006 recorded.
  //
  //   The radius handed an altitude to the drag profile, which asks gravity for
  //   mu/r^2. At 12.7 km that is 2 486 262 m/s^2 instead of 9.781, a factor of
  //   254 184. The reference drag follows it, the range integral of V/D
  //   collapses, and the entry band came back [0, 0]. That is why no route was
  //   ever admissible above the terminal interface at any Mach, and why the
  //   recorded band positions there read -400 131 and -1 737 612.
  const double energy = (altitude - elevation_) + speed * speed / (2.0 * gravity_);

  // ONCE, not once per candidate. See the note on addCandidates.
  double shortest = 0.0, longest = 0.0;
  entryRangeBand(speed, altitude, shortest, longest);

  for (int i = 0; i < 4; ++i) {
    const Approach &a = approaches_[i];
    if (preferredEnd >= 0 && a.end != preferredEnd) continue;

    // The cone point first, then the joins sliding in towards the threshold.
    // The two families meet exactly at the cone point: at that distance the
    // join circle IS the cone, so there is no seam in the candidate set and the
    // selection can slide from one to the other without a discontinuity.
    for (int step = 0; step <= kJoinSteps; ++step) {
      const double joinDistance =
          hac_.finalDistance - (hac_.finalDistance - kJoinFloor) * step / kJoinSteps;
      if (joinDistance < kJoinFloor - 1.0) break;
      addCandidates(a, joinDistance, px, py, hx, hy, speed, energy, shortest, longest,
                    out);
    }
  }
  return out;
}

Route RouteBuilder::resolveJoin(const Route &frozen, double lat, double lon, double heading,
                                double speed, double altitude) const {
  if (!frozen.valid) return frozen;

  const std::vector<Route> all =
      candidates(lat, lon, heading, speed, altitude, frozen.runwayEnd);

  const Route *best = nullptr;
  double bestScore = 0.0;
  for (const Route &r : all) {
    // The discrete choices are the frozen ones and nothing else is considered.
    if (r.coneSide != frozen.coneSide || r.firstTurn != frozen.firstTurn) continue;
    if (!r.admissible) continue;
    const double score = std::fabs(r.bandPosition - kBandTarget);
    if (!best || score < bestScore) {
      best = &r;
      bestScore = score;
    }
  }
  if (best) return *best;

  // Nothing admissible on this plan any more. The nearest one is still returned
  // so the vehicle keeps a path, and admissible false is the signal the plan
  // has become unflyable - which is the only thing that justifies a full
  // replan of the discrete choices, as a named event rather than a per-cycle
  // habit.
  const Route *nearest = nullptr;
  double nearestMiss = 0.0;
  for (const Route &r : all) {
    if (r.coneSide != frozen.coneSide || r.firstTurn != frozen.firstTurn) continue;
    const double value = r.pricedAsEntry ? r.entryLength : r.energyAvailable;
    const double miss = value < r.dissipationLeast ? r.dissipationLeast - value
                                                   : value - r.dissipationMost;
    if (!nearest || miss < nearestMiss) {
      nearest = &r;
      nearestMiss = miss;
    }
  }
  if (nearest) {
    Route out = *nearest;
    out.admissible = false;
    return out;
  }
  return frozen;
}

Route RouteBuilder::build(double lat, double lon, double heading, double speed,
                          double altitude, int preferredEnd) const {
  const std::vector<Route> all =
      candidates(lat, lon, heading, speed, altitude, preferredEnd);

  const Route *best = nullptr;
  double bestScore = 0.0;
  for (const Route &r : all) {
    if (!r.admissible) continue;
    const double score = std::fabs(r.bandPosition - kBandTarget);
    if (!best || score < bestScore || (score == bestScore && r.totalLength < best->totalLength)) {
      best = &r;
      bestScore = score;
    }
  }
  if (best) return *best;

  // Nothing closes, so the BEST of what there is wins and the vehicle flies it.
  //
  // The owner's rule of 2026-09-01: there are a million inadmissible routes and
  // no reason to prefer any of them to the nearest, so the selection picks the
  // one that misses its band by least and the mark on it is a report rather
  // than a refusal. Refusing was worse than useless once the old lateral laws
  // were deleted - it left nothing at all flying the vehicle sideways.
  //
  // Which way it misses is what the mark carries: short of energy the vehicle
  // cannot reach and the shortest route is the only hope, over it the longest
  // is, and either way the log says which.
  const Route *nearest = nullptr;
  double nearestMiss = 0.0;
  for (const Route &r : all) {
    // Which quantity missed depends on which band was in force, and the two
    // are not in the same units - one is ground track and the other is energy.
    const double value = r.pricedAsEntry ? r.entryLength : r.energyAvailable;
    const double miss = value < r.dissipationLeast ? r.dissipationLeast - value
                                                   : value - r.dissipationMost;
    if (!nearest || miss < nearestMiss) {
      nearest = &r;
      nearestMiss = miss;
    }
  }
  Route out;
  if (nearest) {
    out = *nearest;
    out.admissible = false;
  }
  return out;
}

}  // namespace plan
}  // namespace deorb
