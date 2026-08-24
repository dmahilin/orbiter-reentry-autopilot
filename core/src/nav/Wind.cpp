#include "deorb/core/nav/Wind.h"

#include <algorithm>
#include <cmath>

namespace deorb {
namespace nav {

double Wind::speed() const { return std::sqrt(east * east + north * north); }

double Wind::bearing() const {
  if (east == 0.0 && north == 0.0) return 0.0;
  return std::atan2(east, north);
}

Vec3 WindModel::vectorAt(double lat, double lon, double altitude) const {
  const Wind w = at(lat, lon, altitude);

  const double cl = std::cos(lat);
  const double sl = std::sin(lat);
  const double co = std::cos(lon);
  const double so = std::sin(lon);
  const Vec3 up{cl * co, cl * so, sl};
  const Vec3 east{-so, co, 0.0};
  const Vec3 north = cross(up, east);

  return east * w.east + north * w.north + up * w.up;
}

Wind NoWind::at(double lat, double lon, double altitude) const {
  (void)lat;
  (void)lon;
  (void)altitude;
  return Wind{};
}

LayeredWind::LayeredWind(std::vector<Layer> layers) : layers_(std::move(layers)) {
  std::sort(layers_.begin(), layers_.end(),
            [](const Layer &a, const Layer &b) { return a.altitude < b.altitude; });
}

LayeredWind LayeredWind::fromBearing(double speed, double fromBearing) {
  // Meteorological bearing names where the wind comes from, so the velocity
  // points the opposite way.
  Layer layer;
  layer.altitude = 0.0;
  layer.east = -speed * std::sin(fromBearing);
  layer.north = -speed * std::cos(fromBearing);
  return LayeredWind({layer});
}

Wind LayeredWind::at(double lat, double lon, double altitude) const {
  (void)lat;
  (void)lon;
  if (layers_.empty()) return Wind{};
  if (layers_.size() == 1 || altitude <= layers_.front().altitude) {
    return Wind{layers_.front().east, layers_.front().north, 0.0};
  }
  if (altitude >= layers_.back().altitude) {
    return Wind{layers_.back().east, layers_.back().north, 0.0};
  }

  for (std::size_t i = 1; i < layers_.size(); ++i) {
    if (altitude <= layers_[i].altitude) {
      const Layer &a = layers_[i - 1];
      const Layer &b = layers_[i];
      const double span = b.altitude - a.altitude;
      const double f = span > 0.0 ? (altitude - a.altitude) / span : 0.0;
      return Wind{a.east + f * (b.east - a.east), a.north + f * (b.north - a.north), 0.0};
    }
  }
  return Wind{layers_.back().east, layers_.back().north, 0.0};
}

}  // namespace nav
}  // namespace deorb
