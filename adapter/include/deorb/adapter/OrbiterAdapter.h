// Orbiter integration.
//
// The only layer that includes Orbiter headers. It reads vessel and planet
// state through the Orbiter API, fills the core input structs, and applies core
// output to the control effectors. It contains no guidance arithmetic.

#ifndef DEORB_ADAPTER_ORBITERADAPTER_H
#define DEORB_ADAPTER_ORBITERADAPTER_H

#include <string>

#include "deorb/core/Types.h"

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
bool findNearestBase(OBJHANDLE hPlanet, double lat, double lon, Target &target,
                     std::string &name);

}  // namespace adapter
}  // namespace deorb

#endif  // DEORB_ADAPTER_ORBITERADAPTER_H
