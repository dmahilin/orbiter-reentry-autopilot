#include "deorb/core/plan/CircleTangent.h"

#include <algorithm>
#include <cmath>

namespace deorb {
namespace plan {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

double wrapTwoPi(double a) {
  double v = std::fmod(a, kTwoPi);
  if (v < 0.0) v += kTwoPi;
  return v;
}

}  // namespace

int orientedTangents(const OrientedCircle &from, const OrientedCircle &to,
                     CircleTangent out[2]) {
  // On a circle of centre C, radius R and direction d, the point where a
  // tangent of unit direction t touches is C + d*R*(t_y, -t_x); requiring the
  // two touch points to be collinear with t reduces to
  //
  //     w . (sin q, -cos q) = -(d2*R2 - d1*R1)
  //
  // with w the vector between the centres, and that has the two closed-form
  // solutions below. The construction is the same one CaptureZone has used
  // since it was written, moved here unchanged.
  const double wx = to.x - from.x;
  const double wy = to.y - from.y;
  const double m = std::sqrt(wx * wx + wy * wy);

  const double k = to.direction * to.radius - from.direction * from.radius;
  if (m <= std::fabs(k) + 1e-9) return 0;

  const double phi = std::atan2(wy, wx);
  const double s = std::asin(std::clamp(-k / m, -1.0, 1.0));

  int n = 0;
  for (int branch = 0; branch < 2; ++branch) {
    const double theta = branch == 0 ? phi + s : phi + kPi - s;
    const double tx = std::cos(theta);
    const double ty = std::sin(theta);
    const double ux = ty;
    const double uy = -tx;

    CircleTangent c;
    c.fromX = from.x + from.direction * from.radius * ux;
    c.fromY = from.y + from.direction * from.radius * uy;
    c.toX = to.x + to.direction * to.radius * ux;
    c.toY = to.y + to.direction * to.radius * uy;
    c.dirX = tx;
    c.dirY = ty;
    c.length = (c.toX - c.fromX) * tx + (c.toY - c.fromY) * ty;

    // Running backwards means this branch is the tangent for the other pair of
    // senses. Not an error and not a shorter route: simply not this one.
    if (c.length <= 0.0) continue;
    out[n++] = c;
  }
  return n;
}

double arcSweep(const OrientedCircle &circle, double fromX, double fromY, double toX,
                double toY) {
  const double a = std::atan2(fromY - circle.y, fromX - circle.x);
  const double b = std::atan2(toY - circle.y, toX - circle.x);
  return circle.direction > 0 ? wrapTwoPi(b - a) : wrapTwoPi(a - b);
}

void circleHeadingAt(const OrientedCircle &circle, double x, double y, double &dirX,
                     double &dirY) {
  // The velocity is the radius turned a quarter, the way the circle is flown.
  const double rx = x - circle.x;
  const double ry = y - circle.y;
  const double n = std::sqrt(rx * rx + ry * ry);
  if (!(n > 0.0)) {
    dirX = 1.0;
    dirY = 0.0;
    return;
  }
  dirX = -circle.direction * ry / n;
  dirY = circle.direction * rx / n;
}

}  // namespace plan
}  // namespace deorb
