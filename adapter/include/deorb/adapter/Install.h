// Locating the module's own files inside the Orbiter installation.
//
// The plugin must work from whatever directory the user unpacked Orbiter into,
// so every path is derived from the loaded DLL rather than configured.

#ifndef DEORB_ADAPTER_INSTALL_H
#define DEORB_ADAPTER_INSTALL_H

#include <string>

#include "deorb/core/VehicleProfile.h"
#include "deorb/core/nav/SiteChoice.h"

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
// Reads the user's landing site choice from <orbiter>\\Config\\DeorbMFD\\site.json.
//
// Absent is not an error and is the normal case: it means the autopilot decides,
// which is what every flight before the file existed did. A file that is present
// but malformed IS an error, and it is reported rather than ignored, because a
// user who wrote a choice down is entitled to know it was not understood.
bool loadSiteChoice(nav::SiteChoice &choice, std::string &error);

// Writes it back to the same place. Used by the MFD, so a choice made with a
// button is still there next session.
bool saveSiteChoice(const nav::SiteChoice &choice, std::string &error);

bool loadProfileForClass(const std::string &vesselClass, VehicleProfile &profile,
                         std::string &error);

}  // namespace adapter
}  // namespace deorb

#endif  // DEORB_ADAPTER_INSTALL_H
