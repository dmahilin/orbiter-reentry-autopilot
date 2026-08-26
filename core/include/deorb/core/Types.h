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
  // Acceleration from the engines, measured rather than commanded. The burn
  // integrates this to decide when to cut off, because a burn that counts what
  // it asked for misses by whatever the engine did not deliver, and because the
  // mass falls throughout so a timed burn is wrong by the mass error.
  double thrustAccel = 0.0;  // along the thrust axis [m s^-2]

  double dragAccel = 0.0;  // along -velocity [m s^-2]
  double liftAccel = 0.0;  // perpendicular to velocity [m s^-2]

  // How much of the pitch authority the controls are actually using, as a
  // fraction of everything available. One means both the surface and the jets
  // are on their stops.
  //
  // Fed back so the guidance can stop asking for an attitude the vehicle cannot
  // hold, without anyone having to model the vehicle's pitching moment. The
  // measurement is the model.
  double pitchAuthority = 0.0;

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

  // Wheel brakes, and the fact that the vehicle is rolling.
  //
  // A rolling vehicle is not a flying one and must not be flown. Its wings are
  // no longer holding it up, its elevator can lift the nose off the runway or
  // press the gear into it, and its ailerons can put a wingtip down; none of
  // those is a correction any more, they are ways to lose the vehicle. What is
  // still worth commanding is the rudder, which steers, and the brakes, which
  // stop.
  double wheelBrake = 0.0;   // [0..1]
  bool rolling = false;      // true from touchdown to wheel stop
  // Where the thrust has to point, in the planet-fixed frame, for a burn.
  //
  // The aerodynamic angles above cannot express this. At three hundred
  // kilometres there is no airflow to measure an angle of attack against, and
  // the burn attitude is a statement about the velocity vector rather than
  // about the air: the vehicle has to face retrograde whether or not that
  // corresponds to any particular attitude relative to the horizon.
  //
  // Only meaningful while thrustAxisValid is set, which is only during the
  // deorbit phases. Everywhere else the aerodynamic angles govern.
  Vec3 thrustAxis;
  bool thrustAxisValid = false;

  // A commanded ATTITUDE, stated as where two body axes should point.
  //
  // Two vectors and not three angles. An angle of attack is not an attitude: it
  // fixes the angle between the nose and the airflow and says nothing about
  // which way the vehicle is rolled around the airflow, so a controller handed
  // an angle of attack and a bank has to reconstruct an attitude from them and
  // can reconstruct a different one every cycle. That is what tumbling looks
  // like from the outside.
  //
  // Stated in the planet-fixed frame, unit, and orthogonal: nose is where body
  // +z goes, up is where body +y goes. From the pair the whole rotation follows
  // with no sequence to agree on and no gimbal to lose.
  Vec3 attitudeNose;
  Vec3 attitudeUp;
  bool attitudeValid = false;

  // The attitude error at which the loop holding this command should be
  // prepared to spend everything it has.
  //
  // Not a tolerance and not a deadband: a statement about the manoeuvre. An
  // entry turn is tens of degrees over minutes and wants a loose yardstick; a
  // flare is three degrees over four seconds and wants a tight one. The same
  // controller with the same law serves both, and this is the only thing that
  // differs. Zero means the loop keeps its own default.
  double attitudeSaturationError = 0.0;  // [rad]

  // How closely the engine has to be pointed before pointing it better buys
  // nothing. Not a comfort setting: a pointing error costs the burn a factor of
  // cos of itself along the wanted direction, so the tolerance is the angle
  // whose cosine loss equals the tolerance the burn search itself converged to.
  // Firing thrusters below it spends propellant to improve a number that is
  // already inside the noise of the thing it feeds.
  double thrustAxisTolerance = 0.0;  // [rad]

  bool valid = false;  // false means "do not touch the controls"
};

}  // namespace deorb

#endif  // DEORB_CORE_TYPES_H
