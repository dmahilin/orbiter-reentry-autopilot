#include "deorb/sim3dof/Sim3dof.h"

#include <algorithm>
#include <cmath>

#include "deorb/core/nav/Nav.h"
#include "deorb/core/nav/Wind.h"

namespace deorb {
namespace sim3dof {

namespace {

// Planet angular velocity vector: rotation is about the z axis of the
// planet-fixed frame by construction of that frame.
Vec3 omega(const PlanetModel &planet) { return {0.0, 0.0, planet.rotationRate}; }

}  // namespace

Model::Model(const PlanetModel &planet, const VehicleProfile &profile,
             const nav::WindModel *wind)
    : planet_(planet), profile_(profile), wind_(wind) {}

double Model::density(double altitude) const {
  if (planet_.scaleHeight <= 0.0) return 0.0;
  if (altitude < 0.0) altitude = 0.0;
  return planet_.surfaceDensity * std::exp(-altitude / planet_.scaleHeight);
}

void Model::reset(const InitialConditions &ic) {
  state_ = VehicleState{};
  time_ = 0.0;
  mass_ = ic.mass;

  const double radius = planet_.meanRadius + ic.altitude;
  state_.position = nav::sphericalToCartesian(ic.latitude, ic.longitude, radius);

  // Build the velocity from speed, flight path angle and heading in the local
  // horizon frame, which is the inverse of what nav::velocityToFlightPath does.
  const double cl = std::cos(ic.latitude);
  const double sl = std::sin(ic.latitude);
  const double co = std::cos(ic.longitude);
  const double so = std::sin(ic.longitude);
  const Vec3 up{cl * co, cl * so, sl};
  const Vec3 east{-so, co, 0.0};
  const Vec3 north = cross(up, east);

  const double vUp = ic.speed * std::sin(ic.fpa);
  const double vHorizontal = ic.speed * std::cos(ic.fpa);
  state_.groundVelocity = up * vUp + north * (vHorizontal * std::cos(ic.heading)) +
                          east * (vHorizontal * std::sin(ic.heading));

  Command none;
  refreshObservables(none);
}

void Model::derivative(const Vec3 &position, const Vec3 &velocity, const Command &command,
                       Vec3 &dPosition, Vec3 &dVelocity) const {
  dPosition = velocity;

  const double radius = norm(position);
  const double altitude = radius - planet_.meanRadius;

  // Aerodynamics acts on the air velocity, so the wind has to come out before
  // any force is computed. Gravity and the rotating frame terms stay on the
  // ground velocity, which is what is being integrated.
  double lat = 0.0, lon = 0.0;
  nav::cartesianToSpherical(position, lat, lon, nullptr);
  const nav::WindModel &wind = wind_ ? *wind_ : stillAir_;
  const Vec3 airVelocity = velocity - wind.vectorAt(lat, lon, altitude);
  const double speed = norm(airVelocity);

  // Gravity
  Vec3 accel{};
  if (radius > 0.0) accel = position * (-planet_.mu / (radius * radius * radius));

  // Rotating-frame terms. The state is expressed in the planet-fixed frame, so
  // both must appear explicitly.
  const Vec3 w = omega(planet_);
  accel = accel - cross(w, cross(w, position)) - 2.0 * cross(w, velocity);

  if (speed > 1e-6 && mass_ > 0.0) {
    const double rho = density(altitude);
    const double qbar = 0.5 * rho * speed * speed;
    const double sound = planet_.speedOfSoundSL > 0.0 ? planet_.speedOfSoundSL : 1.0;
    const double mach = speed / sound;

    // The FLOWN angle of attack, which lags the command. See advanceAttitude.
    const double aoa = aoa_;
    const double bank = bank_;
    const double refArea = profile_.referenceArea;
    const double extraArea = command.speedbrake * profile_.speedbrakeDragArea +
                             (command.gearDown ? profile_.gearDragArea : 0.0);

    const double drag =
        qbar * (refArea * profile_.aero.drag(mach, aoa) + extraArea);
    const double lift = qbar * refArea * profile_.aero.lift(mach, aoa);

    const Vec3 forward = unit(airVelocity);
    const Vec3 radial = unit(position);
    // Component of the local vertical perpendicular to the velocity: the
    // direction lift points at zero bank.
    Vec3 liftUp = radial - forward * dot(radial, forward);
    const double liftUpNorm = norm(liftUp);
    Vec3 liftDir{};
    if (liftUpNorm > 1e-9) {
      liftUp = liftUp / liftUpNorm;
      const Vec3 right = cross(forward, liftUp);
      liftDir = liftUp * std::cos(bank) + right * std::sin(bank);
    }

    accel = accel + (forward * (-drag) + liftDir * lift) / mass_;
  }

  dVelocity = accel;
}

double Model::pitchAuthority(double dynPressure) const {
  const double inertia = mass_ * profile_.pitchInertiaPerMass;
  if (inertia <= 0.0) return 0.0;
  // Both effectors, on the one axis. The elevator scales with dynamic pressure
  // and the jets do not, which is why the axis behaves so differently at 500 Pa
  // and at 10000.
  return (profile_.elevatorPitchTorquePerPa * dynPressure + profile_.rcsPitchTorque) / inertia;
}

double Model::rollAuthority(double dynPressure) const {
  const double inertia = mass_ * profile_.rollInertiaPerMass;
  if (inertia <= 0.0) return 0.0;
  return (profile_.aileronRollTorquePerPa * dynPressure + profile_.rcsRollTorque) / inertia;
}

double Model::pitchDamping(double dynPressure) const {
  const double inertia = mass_ * profile_.pitchInertiaPerMass;
  if (inertia <= 0.0) return 0.0;
  // VesselAPI.h:1866-1878 states a = -w q S_y r. Taken here as a moment and
  // divided by the inertia, because as written the expression is dimensionally
  // an angular acceleration with no mass in it, and at entry dynamic pressure it
  // returns a time constant of a tenth of a millisecond, which no airframe has.
  //
  // CANDIDATE interpretation. AeroCheck already measures angular accelerations
  // in flight and can settle it: command a rate, release, and time the decay.
  return dynPressure * profile_.crossSectionY * profile_.rotDragPitch / inertia;
}

double Model::rollDamping(double dynPressure) const {
  const double inertia = mass_ * profile_.rollInertiaPerMass;
  if (inertia <= 0.0) return 0.0;
  return dynPressure * profile_.crossSectionY * profile_.rotDragRoll / inertia;
}

void Model::advanceAttitude(const Command &command, double dt) {
  const double q = state_.dynPressure;

  // A critically damped servo on each axis, bounded by what the axis can
  // actually produce. The bandwidth is not chosen: it is the fastest a
  // critically damped loop can be while its peak demand still fits inside the
  // available angular acceleration over the largest error it will meet.
  //
  // This deliberately does NOT model the aerodynamic pitching moment the
  // elevator must trim against, because nobody has measured it. So the model
  // reproduces the LAG that was measured in Orbiter and not the standing offset
  // that went with it. Measuring Cm against angle of attack is the next thing
  // this model needs, and until it exists the model remains optimistic in the
  // steady state and honest in the transient.
  const auto axis = [dt](double &value, double &rate, double target, double authority,
                         double damping) {
    if (authority <= 0.0) {
      value = target;
      rate = 0.0;
      return;
    }
    const double error = target - value;
    // Bang-bang optimal turn: the rate this error can still be stopped from.
    const double stoppable = std::sqrt(2.0 * authority * std::fabs(error));
    const double wanted = std::copysign(std::min(stoppable, 0.5), error);
    double accel = (wanted - rate) / std::max(dt, 1e-3);
    accel = std::clamp(accel, -authority, authority);
    rate += (accel - damping * rate) * dt;
    value += rate * dt;
  };

  axis(aoa_, aoaRate_, command.aoa, pitchAuthority(q), pitchDamping(q));
  axis(bank_, bankRate_, command.bank, rollAuthority(q), rollDamping(q));
}

void Model::step(const Command &command, double dt) {
  if (dt <= 0.0) return;

  advanceAttitude(command, dt);

  // Classic RK4. Entry guidance runs at a few hertz while the trajectory has
  // time constants of tens of seconds, so this is comfortably stable at the
  // step sizes the harness uses.
  Vec3 k1p, k1v, k2p, k2v, k3p, k3v, k4p, k4v;
  const Vec3 p0 = state_.position;
  const Vec3 v0 = state_.groundVelocity;

  derivative(p0, v0, command, k1p, k1v);
  derivative(p0 + k1p * (0.5 * dt), v0 + k1v * (0.5 * dt), command, k2p, k2v);
  derivative(p0 + k2p * (0.5 * dt), v0 + k2v * (0.5 * dt), command, k3p, k3v);
  derivative(p0 + k3p * dt, v0 + k3v * dt, command, k4p, k4v);

  state_.position = p0 + (k1p + 2.0 * k2p + 2.0 * k3p + k4p) * (dt / 6.0);
  state_.groundVelocity = v0 + (k1v + 2.0 * k2v + 2.0 * k3v + k4v) * (dt / 6.0);
  time_ += dt;

  refreshObservables(command);
}

void Model::refreshObservables(const Command &command) {
  state_.time = time_;
  state_.mass = mass_;

  double radius = 0.0;
  nav::cartesianToSpherical(state_.position, state_.lat, state_.lon, &radius);
  state_.radius = radius;
  state_.altitude = radius - planet_.meanRadius;

  // Ground track from the ground velocity, aerodynamics from the air velocity.
  nav::velocityToFlightPath(state_.lat, state_.lon, state_.groundVelocity, state_.groundSpeed,
                            state_.fpa, state_.heading);

  const nav::WindModel &wind = wind_ ? *wind_ : stillAir_;
  state_.airVelocity =
      state_.groundVelocity - wind.vectorAt(state_.lat, state_.lon, state_.altitude);
  state_.airspeed = norm(state_.airVelocity);

  state_.density = density(state_.altitude);
  state_.dynPressure = 0.5 * state_.density * state_.airspeed * state_.airspeed;
  const double sound = planet_.speedOfSoundSL > 0.0 ? planet_.speedOfSoundSL : 1.0;
  state_.mach = state_.airspeed / sound;

  // Reported as accelerations, matching what the adapter measures in Orbiter
  // from the vessel force vectors.
  if (mass_ > 0.0) {
    const double extraArea = command.speedbrake * profile_.speedbrakeDragArea +
                             (command.gearDown ? profile_.gearDragArea : 0.0);
    const double q = state_.dynPressure;
    const double qs = q * profile_.referenceArea;
    state_.dragAccel =
        (qs * profile_.aero.drag(state_.mach, aoa_) + q * extraArea) / mass_;
    state_.liftAccel = qs * profile_.aero.lift(state_.mach, aoa_) / mass_;
  } else {
    state_.dragAccel = 0.0;
    state_.liftAccel = 0.0;
  }

  state_.aoa = aoa_;
  state_.bank = bank_;
  state_.onGround = false;
}

}  // namespace sim3dof
}  // namespace deorb
