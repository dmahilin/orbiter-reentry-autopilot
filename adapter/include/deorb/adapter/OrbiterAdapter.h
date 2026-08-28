// Orbiter integration.
//
// The only layer that includes Orbiter headers. It reads vessel and planet
// state through the Orbiter API, fills the core input structs, and applies core
// output to the control effectors. It contains no guidance arithmetic.

#ifndef DEORB_ADAPTER_ORBITERADAPTER_H
#define DEORB_ADAPTER_ORBITERADAPTER_H

#include <string>
#include <vector>

#include "deorb/core/Types.h"
#include "deorb/core/nav/Runway.h"

class VESSEL;
typedef void *OBJHANDLE;

namespace deorb {
namespace adapter {

// Fills a PlanetModel from the celestial body the vessel is flying over.
// Returns false when the handle is not a planet or has no atmosphere data.
bool readPlanetModel(OBJHANDLE hPlanet, PlanetModel &planet);

// Fills a VehicleState from the vessel. simt is used only to timestamp the
// state; the caller decides what the epoch is.
bool readVehicleState(const VESSEL *vessel, const PlanetModel &planet, double simt,
                      VehicleState &state);

// Nearest surface base on the given planet, as a provisional landing target.
// Reads Orbiter's own base list; nothing about the site is hardcoded. Runway
// geometry needs the base configuration file and is a separate step.
// findNearestBase removed 2026-08-27: no callers, and it stated a wrong
// runway elevation that findLandingSite gets right.

// The landing site, with its runway.
//
// A base position is not a landing site: the terminal phase is built entirely
// in the runway frame, so without a heading it has nothing to align with and
// puts the alignment circle wherever due north happens to be. Orbiter has no
// call that returns runway geometry, so the base configuration file is read
// directly, which is also release principle five: do not maintain a hardcoded
// runway list, read the simulator's own.
//
// preferred names the base to use. When it is empty, or names a base this
// planet does not have, the nearest one is taken instead and reported back
// through name so the display can say which.
// What the main engine can do, measured off the vessel rather than configured.
//
// The deorbit burn needs two numbers and neither of them belongs in the vehicle
// profile: how much velocity change the propellant on board can still buy, and
// how hard the engine pushes. Both are properties of this vessel at this moment,
// and a profile that stated them would be wrong the first time someone flew with
// half tanks.
struct MainEngine {
  double maxThrust = 0.0;        // [N], all thrusters in the main group
  double exhaustVelocity = 0.0;  // [m/s], Isp in the units Orbiter uses
  double propellant = 0.0;       // [kg] currently available to it
  double deltaV = 0.0;           // [m/s] the rocket equation allows
  double acceleration = 0.0;     // [m/s^2] at the current mass
};

MainEngine surveyMainEngine(const VESSEL *vessel);

// Dumps main propellant until the vessel is inside maxEntryMass, keeping at
// least reserve aboard. Returns the mass dumped [kg], zero when the vehicle was
// already light enough or when there is nothing spare to dump.
//
// The mass limit comes from the guidance, which derives it from the vehicle's
// own lift curve and the dynamic pressure its pitch effectors can hold the
// scheduled attitude against. Nothing about it is configured here.
double dumpMainPropellant(VESSEL *vessel, double maxEntryMass, double reserve);

// A base that can actually be landed on, with the runways it has.
//
// "Can be landed on" means it has a RUNWAY. Orbiter has bases that do not -
// Vandenberg is one, all pads and no strip - and a list that included them
// would offer the pilot choices that end in a crater.
struct LandingSite {
  std::string name;
  double lat = 0.0;   // [rad]
  double lon = 0.0;   // [rad]
  double range = 0.0; // great-circle from the vehicle when the list was made [m]
  std::vector<nav::Runway> runways;
};

// Every landable base on the planet, nearest first.
//
// This exists so the MFD can offer a CHOICE. findLandingSite below answers
// "which one now", which is what the autopilot needs; a pilot deciding where to
// go needs to see the alternatives and how far away they are.
//
// It reads and parses every base configuration file on the planet, so it is not
// something to call every frame. Orbiter's Earth has a couple of dozen bases and
// the list changes only when the planet does.
bool listLandingSites(OBJHANDLE hPlanet, double lat, double lon,
                      std::vector<LandingSite> &sites, std::string &error);

bool findLandingSite(OBJHANDLE hPlanet, double lat, double lon, const std::string &preferred,
                     std::vector<nav::Runway> &runways, std::string &name, std::string &error);

}  // namespace adapter
}  // namespace deorb

#endif  // DEORB_ADAPTER_ORBITERADAPTER_H
