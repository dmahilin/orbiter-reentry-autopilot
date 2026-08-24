#include "deorb/core/nav/Kepler.h"

#include <algorithm>
#include <cmath>

namespace deorb {
namespace nav {

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 2.0 * kPi;

// An orbit this close to circular has no meaningful periapsis direction, so
// the argument of periapsis is measured from the ascending node instead.
constexpr double kCircularTolerance = 1e-9;

// Kepler's equation converges quadratically; this is far more iterations than
// Newton needs at any eccentricity the deorbit problem produces.
constexpr int kKeplerIterations = 60;
constexpr double kKeplerTolerance = 1e-12;

double wrapTwoPiLocal(double angle) {
  double a = std::fmod(angle, kTwoPi);
  if (a < 0.0) a += kTwoPi;
  return a;
}

Vec3 rotateAboutZ(const Vec3 &v, double angle) {
  const double c = std::cos(angle);
  const double s = std::sin(angle);
  return {v.x * c - v.y * s, v.x * s + v.y * c, v.z};
}

// Eccentric anomaly from mean anomaly, elliptical case.
double solveKepler(double meanAnomaly, double e) {
  double E = e < 0.8 ? meanAnomaly : kPi;
  for (int i = 0; i < kKeplerIterations; ++i) {
    const double f = E - e * std::sin(E) - meanAnomaly;
    const double fp = 1.0 - e * std::cos(E);
    if (std::fabs(fp) < 1e-15) break;
    const double dE = f / fp;
    E -= dE;
    if (std::fabs(dE) < kKeplerTolerance) break;
  }
  return E;
}

double trueFromEccentric(double E, double e) {
  const double halfE = 0.5 * E;
  return 2.0 * std::atan2(std::sqrt(1.0 + e) * std::sin(halfE),
                          std::sqrt(1.0 - e) * std::cos(halfE));
}

double eccentricFromTrue(double nu, double e) {
  const double halfNu = 0.5 * nu;
  return 2.0 * std::atan2(std::sqrt(1.0 - e) * std::sin(halfNu),
                          std::sqrt(1.0 + e) * std::cos(halfNu));
}

double meanFromEccentric(double E, double e) { return E - e * std::sin(E); }

}  // namespace

StateVector toInertial(const StateVector &fixed, const PlanetModel &planet, double elapsed) {
  // Undo the rotation that has happened since the epoch, then add back the
  // frame velocity the rotating frame subtracted.
  const double angle = planet.rotationRate * elapsed;
  StateVector out;
  out.position = rotateAboutZ(fixed.position, angle);
  const Vec3 rotatedVel = rotateAboutZ(fixed.velocity, angle);
  const Vec3 omega{0.0, 0.0, planet.rotationRate};
  out.velocity = rotatedVel + cross(omega, out.position);
  return out;
}

StateVector toFixed(const StateVector &inertial, const PlanetModel &planet, double elapsed) {
  const double angle = -planet.rotationRate * elapsed;
  const Vec3 omega{0.0, 0.0, planet.rotationRate};
  const Vec3 relative = inertial.velocity - cross(omega, inertial.position);
  StateVector out;
  out.position = rotateAboutZ(inertial.position, angle);
  out.velocity = rotateAboutZ(relative, angle);
  return out;
}

OrbitalElements elementsFromState(const StateVector &state, double mu) {
  OrbitalElements el;
  if (mu <= 0.0) return el;

  const double r = norm(state.position);
  const double v = norm(state.velocity);
  if (r <= 0.0) return el;

  const Vec3 h = cross(state.position, state.velocity);
  const double hMag = norm(h);
  if (hMag <= 0.0) return el;  // radial trajectory, no orbit plane

  // Eccentricity vector points at periapsis.
  const Vec3 eVec = (state.position * (v * v - mu / r) - state.velocity *
                     dot(state.position, state.velocity)) / mu;
  el.eccentricity = norm(eVec);

  const double energy = 0.5 * v * v - mu / r;
  if (std::fabs(energy) < 1e-12) return el;  // parabolic; not a case we target
  el.semiMajorAxis = -mu / (2.0 * energy);

  el.inclination = std::acos(std::clamp(h.z / hMag, -1.0, 1.0));

  // Node vector, z cross h.
  const Vec3 n{-h.y, h.x, 0.0};
  const double nMag = norm(n);
  if (nMag > kCircularTolerance) {
    el.raan = std::atan2(n.y, n.x);
    if (el.eccentricity > kCircularTolerance) {
      double argPe = std::acos(std::clamp(dot(n, eVec) / (nMag * el.eccentricity), -1.0, 1.0));
      if (eVec.z < 0.0) argPe = kTwoPi - argPe;
      el.argPeriapsis = argPe;
    }
  }

  if (el.eccentricity > kCircularTolerance) {
    double nu = std::acos(
        std::clamp(dot(eVec, state.position) / (el.eccentricity * r), -1.0, 1.0));
    if (dot(state.position, state.velocity) < 0.0) nu = kTwoPi - nu;
    el.trueAnomaly = nu;
  } else if (nMag > kCircularTolerance) {
    // Circular: measure from the ascending node.
    double u = std::acos(std::clamp(dot(n, state.position) / (nMag * r), -1.0, 1.0));
    if (state.position.z < 0.0) u = kTwoPi - u;
    el.trueAnomaly = u;
  }

  if (el.semiMajorAxis > 0.0) {
    el.period = kTwoPi * std::sqrt(el.semiMajorAxis * el.semiMajorAxis * el.semiMajorAxis / mu);
  }

  el.valid = true;
  return el;
}

StateVector stateFromElements(const OrbitalElements &el, double mu) {
  StateVector out;
  if (!el.valid || mu <= 0.0) return out;

  const double p = el.semiMajorAxis * (1.0 - el.eccentricity * el.eccentricity);
  if (p <= 0.0) return out;

  const double nu = el.trueAnomaly;
  const double r = p / (1.0 + el.eccentricity * std::cos(nu));

  // Perifocal frame, then rotate into the inertial frame by the three angles.
  const Vec3 rPerifocal{r * std::cos(nu), r * std::sin(nu), 0.0};
  const double vFactor = std::sqrt(mu / p);
  const Vec3 vPerifocal{-vFactor * std::sin(nu),
                        vFactor * (el.eccentricity + std::cos(nu)), 0.0};

  const double cosRaan = std::cos(el.raan), sinRaan = std::sin(el.raan);
  const double cosArg = std::cos(el.argPeriapsis), sinArg = std::sin(el.argPeriapsis);
  const double cosInc = std::cos(el.inclination), sinInc = std::sin(el.inclination);

  auto rotate = [&](const Vec3 &p3) {
    const double x = p3.x * (cosRaan * cosArg - sinRaan * sinArg * cosInc) -
                     p3.y * (cosRaan * sinArg + sinRaan * cosArg * cosInc);
    const double y = p3.x * (sinRaan * cosArg + cosRaan * sinArg * cosInc) -
                     p3.y * (sinRaan * sinArg - cosRaan * cosArg * cosInc);
    const double z = p3.x * (sinArg * sinInc) + p3.y * (cosArg * sinInc);
    return Vec3{x, y, z};
  };

  out.position = rotate(rPerifocal);
  out.velocity = rotate(vPerifocal);
  return out;
}

double radiusAtTrueAnomaly(const OrbitalElements &el, double trueAnomaly) {
  const double p = el.semiMajorAxis * (1.0 - el.eccentricity * el.eccentricity);
  const double denom = 1.0 + el.eccentricity * std::cos(trueAnomaly);
  if (denom <= 0.0) return 0.0;
  return p / denom;
}

bool trueAnomalyAtRadius(const OrbitalElements &el, double radius, bool descending,
                         double &trueAnomaly) {
  if (!el.valid || radius <= 0.0) return false;
  const double p = el.semiMajorAxis * (1.0 - el.eccentricity * el.eccentricity);
  if (p <= 0.0) return false;
  if (el.eccentricity <= kCircularTolerance) return false;  // never changes radius

  const double cosNu = (p / radius - 1.0) / el.eccentricity;
  if (cosNu < -1.0 || cosNu > 1.0) return false;  // orbit does not reach it

  const double nu = std::acos(cosNu);
  trueAnomaly = descending ? kTwoPi - nu : nu;
  return true;
}

double timeOfFlight(const OrbitalElements &el, double fromTrueAnomaly, double toTrueAnomaly,
                    double mu) {
  if (!el.valid || mu <= 0.0 || el.semiMajorAxis <= 0.0) return -1.0;

  const double n = std::sqrt(mu / (el.semiMajorAxis * el.semiMajorAxis * el.semiMajorAxis));
  const double m0 = meanFromEccentric(eccentricFromTrue(fromTrueAnomaly, el.eccentricity),
                                      el.eccentricity);
  const double m1 = meanFromEccentric(eccentricFromTrue(toTrueAnomaly, el.eccentricity),
                                      el.eccentricity);
  return wrapTwoPiLocal(m1 - m0) / n;
}

StateVector propagate(const StateVector &state, double mu, double dt) {
  OrbitalElements el = elementsFromState(state, mu);
  if (!el.valid || el.semiMajorAxis <= 0.0) return state;

  const double n = std::sqrt(mu / (el.semiMajorAxis * el.semiMajorAxis * el.semiMajorAxis));
  const double m0 = meanFromEccentric(eccentricFromTrue(el.trueAnomaly, el.eccentricity),
                                      el.eccentricity);
  const double m1 = wrapTwoPiLocal(m0 + n * dt);
  const double E = solveKepler(m1, el.eccentricity);
  el.trueAnomaly = trueFromEccentric(E, el.eccentricity);
  return stateFromElements(el, mu);
}

}  // namespace nav
}  // namespace deorb
