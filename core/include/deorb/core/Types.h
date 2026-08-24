// Plain data types exchanged across the core boundary.
//
// Whoever drives the core - the Orbiter adapter or the standalone 3-DOF model -
// fills VehicleState once per step and receives a Command back. Nothing in this
// header may depend on Orbiter or on Windows.

#ifndef DEORB_CORE_TYPES_H
#define DEORB_CORE_TYPES_H

#include "deorb/core/Vec3.h"

namespace deorb {

// Planet-fixed frame used throughout the core: origin at the planet centre,
// x through longitude 0 on the equator, z through the north pole, y completing
// a right-handed set. This is not any Orbiter frame; the adapter converts.
struct PlanetModel {
  double meanRadius = 0.0;    // [m]
  double mu = 0.0;            // gravitational parameter [m^3 s^-2]
  double rotationRate = 0.0;  // sidereal rotation rate [rad/s]

  // Exponential atmosphere used only by the 3-DOF model and by guidance
  // predictions. In Orbiter the true density is measured, not predicted.
  double surfaceDensity = 0.0;  // [kg m^-3]
  double scaleHeight = 0.0;     // [m]
  double speedOfSoundSL = 0.0;  // [m/s]
};

// A landing site, read from Orbiter's own base configuration. Never hardcoded.
struct Target {
  double lat = 0.0;        // [rad]
  double lon = 0.0;        // [rad], east positive
  double elevation = 0.0;  // above mean radius [m]
  double heading = 0.0;    // runway direction of landing [rad], 0 = north
  double length = 0.0;     // [m]
  double width = 0.0;      // [m]
  bool valid = false;
};

// Everything the guidance is allowed to know at one instant.
struct VehicleState {
  double time = 0.0;  // seconds since the autopilot was engaged

  double lat = 0.0;       // [rad]
  double lon = 0.0;       // [rad], east positive
  double altitude = 0.0;  // above mean radius [m]
  double radius = 0.0;    // from planet centre [m]

  Vec3 position;  // planet-fixed [m]

  // Two velocities, and they are not interchangeable.
  //
  // Ground velocity is relative to the rotating surface and is what navigation
  // runs on: range to the runway, ground track, where the vehicle will be.
  //
  // Air velocity is relative to the air mass and is what aerodynamics runs on:
  // drag, lift, Mach, dynamic pressure, angle of attack. It differs from the
  // ground velocity by the wind.
  //
  // In still air they are equal, which is why carrying one of them is a bug
  // that hides until the day there is weather.
  Vec3 groundVelocity;
  Vec3 airVelocity;

  double groundSpeed = 0.0;  // |groundVelocity| [m/s]
  double airspeed = 0.0;     // |airVelocity| [m/s]

  // Flight path over the ground, from the ground velocity. The glide slope and
  // the range prediction are geometric and belong to this one.
  double fpa = 0.0;      // positive climbing [rad]
  double heading = 0.0;  // ground track azimuth [rad], 0 = north, positive east

  double mass = 0.0;         // [kg]
  double density = 0.0;      // [kg m^-3]
  double dynPressure = 0.0;  // [Pa]
  double mach = 0.0;

  // Measured, not predicted. The whole point of drag-profile guidance is that
  // it closes the loop on the drag the vehicle is actually feeling.
  double dragAccel = 0.0;  // along -velocity [m s^-2]
  double liftAccel = 0.0;  // perpendicular to velocity [m s^-2]

  double aoa = 0.0;   // [rad]
  double bank = 0.0;  // [rad], positive right wing down

  bool onGround = false;
};

// What the core asks the vehicle to do. The adapter decides which effector
// serves which axis; the core only states the demand.
struct Command {
  double bank = 0.0;         // commanded bank angle [rad]
  double aoa = 0.0;          // commanded angle of attack [rad]
  double speedbrake = 0.0;   // [0..1]
  double throttle = 0.0;     // [0..1], unused in v1 entry but part of the contract
  bool gearDown = false;
  bool valid = false;  // false means "do not touch the controls"
};

}  // namespace deorb

#endif  // DEORB_CORE_TYPES_H
