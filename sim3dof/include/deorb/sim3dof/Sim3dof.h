// Standalone 3-DOF trajectory model.
//
// Purpose: validate core/ before it ever touches Orbiter. Point mass over a
// spherical rotating planet with an exponential atmosphere and the tabulated
// aerodynamics from the vehicle profile.
//
// Known simplifications, all deliberate. This model is a test rig, not a
// second simulator, and any gain tuned here has still not been flown:
//   - spherical planet, no oblateness and no terrain
//   - exponential atmosphere with a single scale height
//   - constant speed of sound, so Mach is proportional to airspeed
//
// Wind is supported and is not a simplification: the harness needs it to
// exercise the guidance against the case the whole terminal design exists
// for. The model integrates ground velocity and subtracts the wind to get
// the air velocity the aerodynamics use.
//
// What is NOT simplified any more, because it was the model's whole problem:
// pitch is integrated against the aerodynamic pitching moment the vehicle
// actually has to trim, taken from the measured holding curve in the vehicle
// profile. Before that the attitude was a bounded servo with nothing to hold
// against, so the harness scored entries the vehicle could never have flown.

#ifndef DEORB_SIM3DOF_SIM3DOF_H
#define DEORB_SIM3DOF_SIM3DOF_H

#include "deorb/core/Types.h"
#include "deorb/core/VehicleProfile.h"
#include "deorb/core/nav/Wind.h"

namespace deorb {
namespace sim3dof {

struct InitialConditions {
  double latitude = 0.0;   // [rad]
  double longitude = 0.0;  // [rad]
  double altitude = 0.0;   // above mean radius [m]
  double speed = 0.0;      // planet-relative [m/s]
  double fpa = 0.0;        // [rad]
  double heading = 0.0;    // [rad]
  double mass = 0.0;       // [kg]

  // The attitude the vehicle arrives with, which is not zero.
  //
  // reset() used to leave the angle of attack at nought, so every harness entry
  // began by hauling the nose up from level flight. A real entry crosses the
  // interface already at the entry attitude, established in vacuum where there
  // is no aerodynamic moment to fight. The difference is not cosmetic: with the
  // pitching moment now modelled, a vehicle that has to climb through the
  // twenty degree trough in dense air cannot reach forty at all, so starting at
  // zero silently converted every entry into one the vehicle could never fly.
  double aoa = 0.0;        // [rad]
  double bank = 0.0;       // [rad]

  // Elevation of the ground under the vehicle. The model has no terrain, so
  // this is one number and it is the runway's, which is the only ground the
  // vehicle is ever meant to touch.
  double groundElevation = 0.0;  // above mean radius [m]
};

class Model {
 public:
  // The wind model is borrowed, not owned, and must outlive the model.
  // Passing nullptr means still air.
  Model(const PlanetModel &planet, const VehicleProfile &profile,
        const nav::WindModel *wind = nullptr);

  void reset(const InitialConditions &ic);

  // True once the wheels are down and the vehicle has not left the ground
  // again. The rollout is modelled; see step().
  bool onGround() const { return onGround_; }

  // Advances one fixed step with the given command held constant, then
  // refreshes the observable state. dt must be positive.
  void step(const Command &command, double dt);

  // Observable state in exactly the form the guidance core consumes, so the
  // same code path runs here and in Orbiter.
  const VehicleState &state() const { return state_; }

  // True once the vehicle has reached the given ground elevation.

  double density(double altitude) const;

 private:
  // Time derivative of (position, velocity) in the planet-fixed frame.
  void derivative(const Vec3 &position, const Vec3 &velocity, const Command &command,
                  Vec3 &dPosition, Vec3 &dVelocity) const;

  void refreshObservables(const Command &command);

  // Attitude, advanced against the vehicle's own inertia and control authority.
  //
  // The model used to take the commanded angle of attack as a control input and
  // hold it exactly. Against Orbiter on 2026-08-25 that was optimistic by a
  // factor of two on final: commanded five degrees, achieved two and a half,
  // with the elevator at a third of its travel and the jets idle. The vehicle
  // was never short of authority - it was short of time, because the command
  // moved faster than the airframe could follow. A model that lands where the
  // vehicle does not is worse than no model at all.
  void advanceAttitude(const Command &command, double dt);

  // What the pitch and roll axes can manage right now, from the moments the
  // profile states and the inertia the vessel reports.
  double pitchEffectorAccel(double dynPressure) const;
  double rcsPitchAccel() const;
  double aeroPitchAccel(double dynPressure, double aoa) const;   // [rad/s^2]
  double rollAuthority(double dynPressure) const;    // [rad/s^2]
  double pitchDamping(double dynPressure) const;     // [1/s]
  double rollDamping(double dynPressure) const;      // [1/s]

  // Flown attitude, which lags the command.
  double aoa_ = 0.0;        // [rad]
  double aoaRate_ = 0.0;    // [rad/s]
  double bank_ = 0.0;       // [rad]
  double bankRate_ = 0.0;   // [rad/s]
  // Rate of change of the flight path angle over the last step. The angle of
  // attack is the pitch attitude less this, so the attitude integration needs
  // it; see advanceAttitude.
  double fpaRate_ = 0.0;    // [rad/s]

  // The rollout, which the model used to end the run at rather than fly.
  //
  // EntrySim stopped the moment the height reached zero, so the wheel brakes,
  // the stopping distance and anything that steers on the ground were never
  // exercised by the harness at all - and the one loop this project has not
  // dared to write is exactly the ground steering loop, because there was
  // nowhere to test it.
  //
  // The deceleration is not invented. SetMaxWheelbrakeForce in the vessel source
  // declares 200 kN, and the recorded rollout of 2026-08-28 measured 15.81 m/s2
  // on 13000 kg below thirty metres per second, where the dynamic pressure is
  // 273 Pa and the air contributes nothing - which is 205.5 kN, a match to three
  // per cent. The rolling friction and the ground drag area are what is left
  // over, both measured off the same roll.
  //
  // VALIDATED, and the disagreement is stated rather than tidied away. Against
  // the Orbiter recording, by speed band:
  //
  //     V 100-150 m/s   7.33 m/s2 against 3.58   +105 per cent
  //     V  60-100 m/s  18.97       against 13.62   +39
  //     V  30- 60 m/s  16.86       against 15.21   +11
  //     V  10- 30 m/s  15.95       against 15.81    +1
  //
  // So the model is exact where the air is gone and too eager while the vehicle
  // is still fast, and it stops in 690 m against Orbiter's 1259. Something is
  // braking early that should not be; it has not been found.
  //
  // That is acceptable for what this exists to do. It was built so a ground
  // steering loop has somewhere to be tested, and steering is a LATERAL
  // question: how far the vehicle wanders and whether the loop brings it back.
  // Neither depends on how hard it is decelerating along the track. Nobody may
  // quote a stopping distance from this model until the first band matches.
  bool onGround_ = false;
  double groundElevation_ = 0.0;  // [m]

  PlanetModel planet_;
  VehicleProfile profile_;
  VehicleState state_;
  const nav::WindModel *wind_ = nullptr;
  nav::NoWind stillAir_;
  double mass_ = 0.0;
  double time_ = 0.0;
};

}  // namespace sim3dof
}  // namespace deorb

#endif  // DEORB_SIM3DOF_SIM3DOF_H
