// Orbiter plugin entry point.
//
// Registers two things: an oapi::Module so guidance runs on the simulation
// step, and an MFD mode so the user can see and command it.

#define STRICT
#define ORBITER_MODULE

#include <windows.h>

#include <cstdlib>
#include <string>
#include "Orbitersdk.h"
#include "deorb/adapter/Install.h"
#include "deorb/adapter/System.h"
#include "deorb/ui/ReentryMFD.h"

namespace {

int g_mfdMode = 0;

// Says out loud which test facilities are switched on.
//
// Eight things in this module change how the vehicle behaves and none of them
// is visible from the cockpit: DEORB_TIMEWARP drives time acceleration,
// DEORB_AUTOENGAGE engages the autopilot with nobody at the controls, three
// more take the vessel away from the pilot entirely to measure something, and
// a flag FILE turns on a telemetry recorder that then runs on every flight.
//
// All of them are off unless deliberately switched on, which is not the same as
// being safe. An environment variable left over in a shell, or an enable file
// forgotten in the configuration directory months ago, will silently change a
// flight, and the pilot has no way to find out. On this very installation
// aerocheck.enable had been sitting there since 24 August, recording every
// flight, and nobody knew.
//
// So the module states it, once, in the log. Nothing is on: it says so, and
// that line is the release check. Something is on: it names it, and a puzzling
// flight has its first suspect already written down.
void announceTestFacilities() {
  struct Facility {
    const char *variable;
    const char *what;
  };
  static const Facility kFacilities[] = {
      {"DEORB_TIMEWARP", "drives time acceleration"},
      {"DEORB_AUTOENGAGE", "engages the autopilot by itself"},
      {"DEORB_RCSCHECK", "takes the vessel to measure the jets"},
      {"DEORB_SURFCHECK", "takes the vessel to measure the control surfaces"},
      {"DEORB_TRIMSWEEP", "takes the vessel to sweep the trim"},
      {"DEORB_TRIMSTART", "repositions the vessel at start"},
      {"DEORB_ATMDUMP", "writes the atmosphere table"},
  };

  std::string active;
  for (const Facility &f : kFacilities) {
    const char *value = std::getenv(f.variable);
    if (!value || value[0] == '\0' || value[0] == '0') continue;
    if (!active.empty()) active += ", ";
    active += std::string(f.variable) + " (" + f.what + ")";
  }

  const std::string flag = deorb::adapter::configDirectory() + "\\aerocheck.enable";
  if (!flag.empty() && GetFileAttributesA(flag.c_str()) != INVALID_FILE_ATTRIBUTES) {
    if (!active.empty()) active += ", ";
    active += "aerocheck.enable (records aerodynamic telemetry every flight)";
  }

  if (active.empty()) {
    oapiWriteLog(const_cast<char *>(
        "DeorbMFD: no test facility is active - this is an ordinary flight"));
  } else {
    oapiWriteLogV("DeorbMFD: TEST FACILITIES ACTIVE: %s", active.c_str());
  }
}

class ReentryModule : public oapi::Module {
 public:
  explicit ReentryModule(HINSTANCE hDLL) : oapi::Module(hDLL) {}

  void clbkSimulationStart(RenderMode mode) override {
    // RENDER_NONE is Orbiter's console mode - ModuleAPI.h:105-108 - which is how
    // the batch harness runs and the only way there is nobody at the controls.
    // Nothing that acts on the SIMULATION rather than on the vehicle may run
    // outside it.
    deorb::adapter::System::instance().setHeadless(mode == RENDER_NONE);
    announceTestFacilities();
    deorb::adapter::System::instance().attachFocusVessel();
  }

  void clbkPreStep(double simt, double simdt, double mjd) override {
    (void)mjd;
    deorb::adapter::System::instance().step(simt, simdt);
  }

  void clbkDeleteVessel(OBJHANDLE hVessel) override {
    deorb::adapter::System::instance().removeVessel(hVessel);
  }

  void clbkSimulationEnd() override { deorb::adapter::System::instance().clear(); }
};

}  // namespace

DLLCLBK void InitModule(HINSTANCE hDLL) {
  deorb::adapter::setModuleHandle(hDLL);
  oapiRegisterModule(new ReentryModule(hDLL));

  static char name[] = "Reentry AP";
  MFDMODESPECEX spec;
  spec.name = name;
  spec.key = OAPI_KEY_E;
  spec.context = nullptr;
  spec.msgproc = ReentryMFD::MsgProc;
  g_mfdMode = oapiRegisterMFDMode(spec);

  oapiWriteLogV("DeorbMFD: reentry autopilot module loaded, MFD mode %d", g_mfdMode);
}

DLLCLBK void ExitModule(HINSTANCE hDLL) {
  (void)hDLL;
  oapiUnregisterMFDMode(g_mfdMode);
  oapiWriteLogV("DeorbMFD: reentry autopilot module unloaded");
}
