// Minimal vector algebra for the guidance core.
//
// The core deliberately does not use Orbiter's VECTOR3: it must compile and be
// testable on a machine with no Orbiter installed. The adapter converts.

#ifndef DEORB_CORE_VEC3_H
#define DEORB_CORE_VEC3_H

#include <cmath>

namespace deorb {

struct Vec3 {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
};

inline Vec3 operator+(const Vec3 &a, const Vec3 &b) { return {a.x + b.x, a.y + b.y, a.z + b.z}; }
inline Vec3 operator-(const Vec3 &a, const Vec3 &b) { return {a.x - b.x, a.y - b.y, a.z - b.z}; }
inline Vec3 operator-(const Vec3 &a) { return {-a.x, -a.y, -a.z}; }
inline Vec3 operator*(const Vec3 &a, double s) { return {a.x * s, a.y * s, a.z * s}; }
inline Vec3 operator*(double s, const Vec3 &a) { return a * s; }
inline Vec3 operator/(const Vec3 &a, double s) { return {a.x / s, a.y / s, a.z / s}; }

inline double dot(const Vec3 &a, const Vec3 &b) { return a.x * b.x + a.y * b.y + a.z * b.z; }

inline Vec3 cross(const Vec3 &a, const Vec3 &b) {
  return {a.y * b.z - a.z * b.y,
          a.z * b.x - a.x * b.z,
          a.x * b.y - a.y * b.x};
}

inline double norm(const Vec3 &a) { return std::sqrt(dot(a, a)); }

// Returns the zero vector for a zero-length input rather than a NaN, because
// guidance runs at zero groundspeed during rollout and at wheel stop.
inline Vec3 unit(const Vec3 &a) {
  const double n = norm(a);
  return n > 0.0 ? a / n : Vec3{};
}

}  // namespace deorb

#endif  // DEORB_CORE_VEC3_H
