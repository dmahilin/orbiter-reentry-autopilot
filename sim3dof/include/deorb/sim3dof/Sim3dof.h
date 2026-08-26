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
//   - the vehicle is assumed to hold the commanded bank and angle of attack
//     instantly; attitude dynamics live in the adapter, not here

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
};

class Model {
 public:
  // The wind model is borrowed, not owned, and must outlive the model.
  // Passing nullptr means still air.
  Model(const PlanetModel &planet, const VehicleProfile &profile,
        const nav::WindModel *wind = nullptr);

  void reset(const InitialConditions &ic);

  // Advances one fixed step with the given command held constant, then
  // refreshes the observable state. dt must be positive.
  void step(const Command &command, double dt);

  // Observable state in exactly the form the guidance core consumes, so the
  // same code path runs here and in Orbiter.
  const VehicleState &state() const { return state_; }

  // True once the vehicle has reached the given ground elevation.
  bool belowElevation(double elevation) const { return state_.altitude <= elevation; }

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
  double pitchAuthority(double dynPressure) const;   // [rad/s^2]
  double rollAuthority(double dynPressure) const;    // [rad/s^2]
  double pitchDamping(double dynPressure) const;     // [1/s]
  double rollDamping(double dynPressure) const;      // [1/s]

  // Flown attitude, which lags the command.
  double aoa_ = 0.0;        // [rad]
  double aoaRate_ = 0.0;    // [rad/s]
  double bank_ = 0.0;       // [rad]
  double bankRate_ = 0.0;   // [rad/s]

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
