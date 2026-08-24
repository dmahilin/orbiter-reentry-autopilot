// Locating the module's own files inside the Orbiter installation.
//
// The plugin must work from whatever directory the user unpacked Orbiter into,
// so every path is derived from the loaded DLL rather than configured.

#ifndef DEORB_ADAPTER_INSTALL_H
#define DEORB_ADAPTER_INSTALL_H

#include <string>

#include "deorb/core/VehicleProfile.h"

namespace deorb {
namespace adapter {

// Records the module instance handle passed to InitModule. Everything below
// returns empty results until this has been called.
void setModuleHandle(void *hDLL);

// Orbiter's root directory, derived from the module path: the DLL lives in
// <root>\Modules\Plugin.
const std::string &orbiterRoot();

// <root>\Config\DeorbMFD
std::string configDirectory();

// Loads <root>\Config\DeorbMFD\<vesselClass>.cfg. Returns false and fills error
// when the file is absent or malformed. A vessel with no profile is not an
// error condition the autopilot can paper over: it simply cannot fly it.
bool loadProfileForClass(const std::string &vesselClass, VehicleProfile &profile,
                         std::string &error);

}  // namespace adapter
}  // namespace deorb

#endif  // DEORB_ADAPTER_INSTALL_H
