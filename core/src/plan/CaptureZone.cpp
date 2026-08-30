#include "deorb/core/plan/CaptureZone.h"

#include <algorithm>
#include <cmath>
#include <vector>

#include "deorb/core/nav/Nav.h"
#include "deorb/core/terminal/ApproachSelector.h"

namespace deorb {
namespace plan {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

// A ceiling on the window that has nothing to do with the vehicle: it stops the
// band running away when a profile states no minimum dynamic pressure, in which
// case there is no physical top at all. With the measured 3600 Pa floor present
// it never binds - at 700 m/s the floor caps the window at 31470 m - so it is a
// guard rather than a limit.
constexpr double kHeightCap = 40000.0;

// How much narrower than the widest a window may be and still count as equally
// good. CANDIDATE. See the comment on bestAim: the choice among near-equal
// windows is made by distance, and this number only says which windows are
// near-equal. One per cent of a 25.6 km window is 256 m of height, far below
// anything the guidance holds, and the aim moves 9 km when it is changed to ten
// per cent.
constexpr double kAimWidthTolerance = 0.01;

double wrapTwoPi(double a) {
  double v = std::fmod(a, kTwoPi);
  if (v < 0.0) v += kTwoPi;
  return v;
}

}  // namespace

void CaptureZone::configure(const VehicleProfile &profile, const PlanetModel &planet,
                            const terminal::HacGeometry &hac, const nav::Runway &runway) {
  ready_ = false;
  vehicle_ = profile;
  planet_ = planet;
  hac_ = hac;
  if (!runway.valid || !hac.valid()) return;

  const Target ends[2] = {runway.target(0), runway.target(1)};
  if (!ends[0].valid || !ends[1].valid) return;

  elevation_ = runway.elevation;
  const double radius = planet_.meanRadius + elevation_;
  if (radius <= 0.0) return;
  gravity_ = planet_.meanRadius > 0.0 ? planet_.mu / (planet_.meanRadius * planet_.meanRadius)
                                      : 9.81;

  // The plane is anchored at the runway midpoint so that both thresholds and
  // every approach to them are near the origin, where the projection is exact.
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

    // Outward along the approach: from the far end towards the threshold being
    // landed on, and on past it. Taken from the chord rather than from the
    // stated landing heading so that the two ends are exactly anti-parallel in
    // the plane and the four approaches cannot disagree with each other by the
    // convergence of the meridians.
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
      a.rolloutX = tx + hac_.finalDistance * a.outX;
      a.rolloutY = ty + hac_.finalDistance * a.outY;

      // The cone sits beside the centreline, on the right for side +1. Right of
      // the LANDING direction, which is the reverse of outward, so rotating
      // outward a quarter turn anticlockwise points at it.
      a.coneX = a.rolloutX + side * hac_.radius * (-a.outY);
      a.coneY = a.rolloutY + side * hac_.radius * (a.outX);

      // A cone on the right is flown clockwise: the vehicle leaves it at the
      // rollout point already pointing down the runway.
      a.coneDirection = -side;
      a.coneRadial = std::atan2(a.rolloutY - a.coneY, a.rolloutX - a.coneX);
    }
  }

  ready_ = true;
}

void CaptureZone::toPlane(double lat, double lon, double &x, double &y) const {
  x = nav::wrapPi(lon - lon0_) * metresPerRadLon_;
  y = (lat - lat0_) * metresPerRadLat_;
}

void CaptureZone::fromPlane(double x, double y, double &lat, double &lon) const {
  lat = lat0_ + y / metresPerRadLat_;
  lon = nav::wrapPi(lon0_ + x / metresPerRadLon_);
}

double CaptureZone::turnRadius(double speed) const {
  const double bank = vehicle_.approachBankLimit;
  const double t = std::tan(bank);
  if (!(t > 0.0) || !(gravity_ > 0.0)) return 0.0;
  return speed * speed / (gravity_ * t);
}

double CaptureZone::heightForDensity(double density) const {
  // Bisection on the planet's own density function rather than a second
  // interpolation of the table, so the zone reads exactly the air the guidance
  // and the simulator read. Monotone decreasing, and flat outside the table,
  // which bisection handles without special cases.
  if (!(density > 0.0)) return kHeightCap;
  double lo = 0.0;
  double hi = 200000.0;
  if (!planet_.densityAltitude.empty()) hi = planet_.densityAltitude.back();
  if (planet_.density(lo) <= density) return lo;
  if (planet_.density(hi) >= density) return hi;
  for (int i = 0; i < 60; ++i) {
    const double mid = 0.5 * (lo + hi);
    if (planet_.density(mid) > density) {
      lo = mid;
    } else {
      hi = mid;
    }
  }
  return 0.5 * (lo + hi);
}

void CaptureZone::pressureBand(double speed, double &lowest, double &highest) const {
  lowest = 0.0;
  highest = kHeightCap;
  if (!(speed > 0.0)) return;
  const double q = 0.5 * speed * speed;

  // Too much air is a structural failure and too little is a loss of control,
  // so both ends are real. The floor is the one that bites: it is what stops
  // the zone reaching up to the entry's own altitude.
  if (vehicle_.maxDynPressure > 0.0) lowest = heightForDensity(vehicle_.maxDynPressure / q);
  if (vehicle_.minDynPressure > 0.0) highest = heightForDensity(vehicle_.minDynPressure / q);
  if (highest < lowest) highest = lowest;
}

CaptureWindow CaptureZone::windowAt(double lat, double lon, double heading, double speed,
                                   int preferredEnd) const {
  CaptureWindow w;
  if (!ready_ || !(speed > 0.0)) return w;

  const double r1 = turnRadius(speed);
  if (!(r1 > 0.0)) return w;

  double px = 0.0, py = 0.0;
  toPlane(lat, lon, px, py);
  const double hx = std::sin(heading);
  const double hy = std::cos(heading);

  double best = 0.0;
  for (int i = 0; i < 4; ++i) {
    const Approach &a = approaches_[i];
    if (preferredEnd >= 0 && a.end != preferredEnd) continue;

    for (int d1 = -1; d1 <= 1; d1 += 2) {
      // The turn circle of the vehicle: its centre is a radius to the side it
      // turns towards, so d1 = +1 puts it to the left and the vehicle runs
      // anticlockwise around it.
      const double c1x = px - d1 * r1 * hy;
      const double c1y = py + d1 * r1 * hx;

      const double wx = a.coneX - c1x;
      const double wy = a.coneY - c1y;
      const double m = std::sqrt(wx * wx + wy * wy);

      // The tangent common to two ORIENTED circles. On a circle of centre C,
      // radius R and direction d, the point where a tangent of unit direction t
      // touches is C + d*R*(t_y, -t_x); requiring the two touch points to be
      // collinear with t reduces to w . (sin q, -cos q) = -(d2*R2 - d1*R1),
      // which has the two closed-form solutions below. Orientation is the whole
      // point: the tangent a vehicle can actually join is the one that runs the
      // way it is going and the way the cone is flown, and taking the other one
      // sends it round the back of its own alignment circle.
      const double k = a.coneDirection * hac_.radius - d1 * r1;
      if (m <= std::fabs(k) + 1e-9) continue;

      const double phi = std::atan2(wy, wx);
      const double s = std::asin(std::clamp(-k / m, -1.0, 1.0));

      for (int branch = 0; branch < 2; ++branch) {
        const double theta = branch == 0 ? phi + s : phi + kPi - s;
        const double tx = std::cos(theta);
        const double ty = std::sin(theta);
        const double ux = ty;
        const double uy = -tx;

        const double t1x = c1x + d1 * r1 * ux;
        const double t1y = c1y + d1 * r1 * uy;
        const double t2x = a.coneX + a.coneDirection * hac_.radius * ux;
        const double t2y = a.coneY + a.coneDirection * hac_.radius * uy;

        const double segment = (t2x - t1x) * tx + (t2y - t1y) * ty;
        if (segment <= 0.0) continue;

        const double fromVehicle = std::atan2(py - c1y, px - c1x);
        const double toTangent = std::atan2(t1y - c1y, t1x - c1x);
        const double arc1 = d1 > 0 ? wrapTwoPi(toTangent - fromVehicle)
                                   : wrapTwoPi(fromVehicle - toTangent);

        const double onCone = std::atan2(t2y - a.coneY, t2x - a.coneX);
        const double arc2 = a.coneDirection > 0 ? wrapTwoPi(a.coneRadial - onCone)
                                                : wrapTwoPi(onCone - a.coneRadial);

        const double total = r1 * arc1 + segment + hac_.radius * arc2 + hac_.finalDistance;
        if (w.pathExists && total >= best) continue;

        best = total;
        w.pathExists = true;
        w.trackLength = total;
        w.runwayEnd = a.end;
        w.hacSide = a.side;
        w.turnDirection = d1;
        w.turnAngle = arc1;
        w.tangentLength = segment;
        w.coneAngle = arc2;
      }
    }
  }

  if (!w.pathExists) return w;

  // The energy this track needs, and the band around it the speedbrake can
  // still move within. Both are the approach selection's own arithmetic; a zone
  // that priced them differently would admit states the terminal phase rejects.
  const double head = hac_.approachSpeed * hac_.approachSpeed / (2.0 * gravity_);
  w.required = terminal::glideSlopeAltitude(hac_, w.trackLength) + head;
  w.corridor = terminal::corridorHalfWidth(vehicle_, planet_, hac_, w.trackLength);

  // The vehicle's own speed is worth this much height, and it is spent from the
  // same account, so the band of HEIGHTS is the band of energies less it.
  const double carried = speed * speed / (2.0 * gravity_);

  double qLow = 0.0, qHigh = kHeightCap;
  pressureBand(speed, qLow, qHigh);

  w.heightHigh = std::min(std::min(w.required + w.corridor - carried, kHeightCap), qHigh);
  w.heightLow = std::max(std::max(w.required - w.corridor - carried, 0.0), qLow);
  return w;
}

bool CaptureZone::contains(double lat, double lon, double heading, double speed,
                           double altitude) const {
  const CaptureWindow w = windowAt(lat, lon, heading, speed);
  if (!w.open()) return false;
  const double height = altitude - elevation_;
  return height >= w.heightLow && height <= w.heightHigh;
}

CaptureAim CaptureZone::bestAim(double vehicleLat, double vehicleLon, double speed,
                                double halfExtent, int cells, int preferredEnd) const {
  CaptureAim aim;
  if (!ready_ || cells < 2 || !(halfExtent > 0.0)) return aim;

  const double radius = planet_.meanRadius + elevation_;
  const double step = 2.0 * halfExtent / static_cast<double>(cells - 1);
  const std::size_t count = static_cast<std::size_t>(cells) * static_cast<std::size_t>(cells);

  // The window is evaluated once per cell and kept, because the choice needs
  // two sweeps over the same numbers and the evaluation is the expensive part.
  std::vector<double> widths(count, 0.0);
  std::vector<double> reach(count, 0.0);

  double widest = 0.0;
  for (int row = 0; row < cells; ++row) {
    const double y = halfExtent - row * step;
    for (int col = 0; col < cells; ++col) {
      const double x = -halfExtent + col * step;
      double lat = 0.0, lon = 0.0;
      fromPlane(x, y, lat, lon);

      // The heading AT the cell of the great circle from the vehicle: the
      // reciprocal of the bearing from the cell back to the vehicle. No heading
      // is assumed anywhere and none has to be iterated for.
      const double heading =
          nav::wrapTwoPi(nav::greatCircleBearing(lat, lon, vehicleLat, vehicleLon) + kPi);

      const std::size_t i = static_cast<std::size_t>(row) * cells + col;
      widths[i] = windowAt(lat, lon, heading, speed, preferredEnd).width();
      reach[i] = nav::greatCircleRange(vehicleLat, vehicleLon, lat, lon, radius);
      widest = std::max(widest, widths[i]);
    }
  }
  if (!(widest > 0.0)) return aim;

  // Among the windows that match the widest to within the tolerance, the one
  // that costs the least ground track to reach.
  const double floorWidth = widest * (1.0 - kAimWidthTolerance);
  std::size_t chosen = count;
  double nearest = 0.0;
  for (std::size_t i = 0; i < count; ++i) {
    if (widths[i] < floorWidth) continue;
    if (chosen != count && reach[i] >= nearest) continue;
    chosen = i;
    nearest = reach[i];
  }
  if (chosen == count) return aim;

  const int row = static_cast<int>(chosen / cells);
  const int col = static_cast<int>(chosen % cells);
  const double y = halfExtent - row * step;
  const double x = -halfExtent + col * step;
  fromPlane(x, y, aim.lat, aim.lon);
  aim.heading =
      nav::wrapTwoPi(nav::greatCircleBearing(aim.lat, aim.lon, vehicleLat, vehicleLon) + kPi);
  aim.window = windowAt(aim.lat, aim.lon, aim.heading, speed, preferredEnd);
  aim.valid = aim.window.open();
  return aim;
}

}  // namespace plan
}  // namespace deorb
