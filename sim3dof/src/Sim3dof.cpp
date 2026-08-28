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
  // The sampled table when there is one, the exponential when there is not.
  // PlanetModel::density owns the choice, so the harness and Orbiter cannot end
  // up flying different air by accident.
  return planet_.density(altitude);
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

  aoa_ = ic.aoa;
  bank_ = ic.bank;
  groundElevation_ = ic.groundElevation;
  onGround_ = false;
  aoaRate_ = 0.0;
  bankRate_ = 0.0;
  fpaRate_ = 0.0;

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

double Model::pitchEffectorAccel(double dynPressure) const {
  const double inertia = mass_ * profile_.pitchInertiaPerMass;
  if (inertia <= 0.0) return 0.0;
  // Both effectors, on the one axis. The elevator scales with dynamic pressure
  // and the jets do not, which is why the axis behaves so differently at 500 Pa
  // and at 10000.
  return (profile_.elevatorPitchTorquePerPa * dynPressure + profile_.rcsPitchTorque) / inertia;
}

double Model::rcsPitchAccel() const {
  const double inertia = mass_ * profile_.pitchInertiaPerMass;
  return inertia > 0.0 ? profile_.rcsPitchTorque / inertia : 0.0;
}

double Model::aeroPitchAccel(double dynPressure, double aoa) const {
  // The aerodynamic pitching moment, as an angular acceleration, nose DOWN.
  //
  // This is the term the model used to leave out, and leaving it out is what
  // made the harness useless for the question it was being asked. With nothing
  // to trim against, the attitude loop reproduced the lag of a slew and never
  // the standing offset, and the model would happily plan an entry through
  // dynamic pressure where the real vehicle cannot hold its nose up at all. It
  // was validating trajectories reaching 15 kPa for a vehicle that loses the
  // attitude at 3900 Pa.
  //
  // It is neither fitted nor transcribed from the vessel source. It falls out
  // of the measured holding curve by definition: at q_hold(aoa) the vehicle is
  // exactly on the edge, the elevator on its stop and the jets at full command,
  // and the three moments sum to zero. So
  //
  //     aero = -(elevator_per_Pa * q_hold + rcs)
  //
  // and dividing by q_hold gives the coefficient per pascal. Written this way
  // the balance at the limit is exact whatever the elevator constant is worth,
  // which matters: that constant is a lower bound contaminated by rotational
  // damping, while the holding curve is not.
  const double inertia = mass_ * profile_.pitchInertiaPerMass;
  if (inertia <= 0.0) return 0.0;
  const double hold = profile_.pitchAuthority.empty() ? profile_.holdDynPressure
                                                      : profile_.pitchAuthority.limit(aoa);
  if (!(hold > 0.0)) return 0.0;
  const double perPa = profile_.elevatorPitchTorquePerPa / inertia + rcsPitchAccel() / hold;
  // Nose down while the nose is above the airflow. Below zero angle of attack
  // the measured curve says nothing, so the moment is released rather than
  // reversed; the entry never goes there.
  return aoa > 0.0 ? -perPa * dynPressure : 0.0;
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
  // The reading is now supported rather than merely plausible. The profile's
  // elevator figure was measured by holding full deflection for about three
  // seconds at 5220 Pa and came out at 9.28 N m per pascal against a geometric
  // 17.14 from the vessel source, a ratio of 0.54. A first order decay with
  // this time constant reproduces exactly that: k = q S_y r / I = 0.438 per
  // second, and (1 - exp(-kT)) / (kT) is 0.54 at T = 3.1 s. Read as a literal
  // angular deceleration the same expression gives k = 97562 per second, and no
  // control surface could ever have moved the vehicle at all.
  return dynPressure * profile_.crossSectionY * profile_.rotDragPitch / inertia;
}

double Model::rollDamping(double dynPressure) const {
  const double inertia = mass_ * profile_.rollInertiaPerMass;
  if (inertia <= 0.0) return 0.0;
  return dynPressure * profile_.crossSectionY * profile_.rotDragRoll / inertia;
}

// How fast the rate loop closes on the rate it wants.
//
// This used to be the integration step: accel = (wanted - rate) / dt, which is a
// deadbeat controller that arrives in exactly one step whatever the step is. Its
// gain is therefore 1/dt, so the MODEL changed when the step changed, and a
// harness result stopped being a property of the vehicle.
//
// Measured 2026-08-28 on the 400 km entry, touchdown miss against step size:
//   dt 0.5   16823 m off the centreline
//   dt 0.2      23 m
//   dt 0.1      13 m
//   dt 0.05     79 m
// Converging from 0.5 to 0.1 and then walking away again at 0.05 is the
// signature of a gain that is a function of the step rather than of the vehicle.
//
// CANDIDATE. The number itself is a placeholder: the adapter's attitude loop is
// the one that flies in Orbiter and this should eventually BE that loop rather
// than a stand-in sized by hand.
constexpr double kRateTimeConstant = 0.2;  // [s]

void Model::advanceAttitude(const Command &command, double dt) {
  const double q = state_.dynPressure;

  // PITCH: a moment balance, not a bounded servo.
  //
  // The aerodynamic moment is there whether the loop wants it or not, so what
  // the effectors have to deliver is the demand MINUS what the air is already
  // doing, and it is that difference which saturates. Two behaviours follow
  // that the old model could not produce:
  //
  //   * a standing offset. Below saturation most of the authority is spent
  //     simply holding the nose up, so the loop arrives at the commanded angle
  //     slowly and sits slightly under it.
  //   * loss of the attitude. Above the holding pressure the effectors cannot
  //     cover the aerodynamic moment at all and the nose falls, exactly as it
  //     does in Orbiter, with nothing in the model told to make it happen.
  {
    const double aero = aeroPitchAccel(q, aoa_);
    const double capacity = pitchEffectorAccel(q);
    const double damping = pitchDamping(q);
    const double error = command.aoa - aoa_;
    // The authority actually available in the direction being asked for. The
    // air helps the nose down and fights it up, and a demand that ignores the
    // asymmetry asks for a rate it cannot stop from.
    const double reserve =
        error > 0.0 ? std::max(capacity + aero, 0.0) : std::max(capacity - aero, 0.0);
    const double stoppable = std::sqrt(2.0 * reserve * std::fabs(error));
    const double wantedRate = std::copysign(std::min(stoppable, 0.5), error);
    const double wantedAccel = (wantedRate - aoaRate_) / kRateTimeConstant;
    const double effector = std::clamp(wantedAccel - aero, -capacity, capacity);
    const double accel = aero + effector - damping * aoaRate_;
    aoaRate_ += accel * dt;
    // Angle of attack is the pitch attitude less the flight path angle, so a
    // vehicle holding its nose still while the trajectory bends is changing its
    // angle of attack all the same. Taking the body rate as the rate of change
    // of angle of attack leaves that out, and it is the term that makes a
    // vehicle which has lost the attitude keep falling away instead of settling.
    aoa_ += (aoaRate_ - fpaRate_) * dt;
  }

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
    double accel = (wanted - rate) / kRateTimeConstant;
    accel = std::clamp(accel, -authority, authority);
    rate += (accel - damping * rate) * dt;
    value += rate * dt;
  };

  // ROLL keeps the bounded servo. There is no measured aerodynamic rolling
  // moment to trim against, because the vehicle is flown at zero sideslip and
  // the wings are symmetric, so unlike pitch nothing is being left out here.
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

  // The ground, and the rollout on it.
  //
  // Everything above integrates a vehicle in the air. Once the wheels are down
  // the vertical degree of freedom is gone - the runway holds the vehicle up -
  // and what is left is a deceleration along the track and whatever steers it.
  //
  // Three forces, and none of them is invented:
  //   the wheel brakes    profile.wheelBrakeForce, 200 kN from the vessel
  //                       source, confirmed to three per cent by the recorded
  //                       rollout of 2026-08-28
  //   rolling friction    profile.rollingFriction times the weight, which is
  //                       the residue of that same measurement
  //   aerodynamic drag    the same table, speedbrake and gear areas the rest of
  //                       the flight uses, still acting at this speed
  //
  // The vehicle is held ON the runway rather than allowed to sink through it,
  // and the vertical component of its velocity is removed. A bounce is not
  // modelled: this exists to measure where the vehicle stops and how far it
  // wanders, not to reproduce a hard landing.
  {
    const double radius = norm(state_.position);
    const double height = radius - planet_.meanRadius - groundElevation_;
    if (height <= 0.0) {
      onGround_ = true;
      const Vec3 up = state_.position / std::max(radius, 1.0);
      // Back onto the surface, and no vertical motion.
      state_.position = up * (planet_.meanRadius + groundElevation_);
      state_.groundVelocity =
          state_.groundVelocity - up * dot(state_.groundVelocity, up);

      const double speed = norm(state_.groundVelocity);
      if (speed > 1e-6) {
        const Vec3 forward = state_.groundVelocity / speed;
        const double g = planet_.mu / (radius * radius);
        const double density = this->density(groundElevation_);
        const double qbar = 0.5 * density * speed * speed;
        // One measured area, not a sum of airborne ones.
        //
        // Composed from the drag table at zero angle of attack plus the
        // speedbrake and the gear it comes to 7.5 m2 and this model stopped the
        // vehicle in half the distance Orbiter does: 8.04 m/s2 of deceleration
        // against a measured 3.58 in the band where the brakes are still off.
        // Measured off that same band it is 5.3 m2. On the ground the vehicle is
        // at its undercarriage's attitude, in its own wake, with the speedbrake
        // near the concrete, and the airborne table knows none of that.
        const double dragArea = profile_.groundDragArea > 0.0
                                    ? profile_.groundDragArea
                                    : profile_.referenceArea *
                                          profile_.aero.drag(
                                              speed / planet_.speedOfSoundSL, 0.0);
        const double aero = qbar * dragArea;
        const double brake =
            std::clamp(command.wheelBrake, 0.0, 1.0) * profile_.wheelBrakeForce;
        const double rolling = profile_.rollingFriction * mass_ * g;
        const double decel = (aero + brake + rolling) / std::max(mass_, 1.0);
        const double newSpeed = std::max(speed - decel * dt, 0.0);
        state_.groundVelocity = forward * newSpeed;
      }
    }
  }

  const double fpaBefore = state_.fpa;
  refreshObservables(command);
  // Carried into the next attitude step, where the angle of attack needs it.
  // One step of lag, which at the step sizes the harness uses is far below the
  // time constant of anything it is measuring.
  fpaRate_ = (state_.fpa - fpaBefore) / dt;
}

void Model::refreshObservables(const Command &command) {
  state_.time = time_;
  state_.mass = mass_;
  state_.onGround = onGround_;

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
