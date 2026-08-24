// Orbiter plugin entry point.
//
// Registers two things: an oapi::Module so guidance runs on the simulation
// step, and an MFD mode so the user can see and command it.

#define STRICT
#define ORBITER_MODULE

#include <windows.h>

#include "Orbitersdk.h"
#include "deorb/adapter/Install.h"
#include "deorb/adapter/System.h"
#include "deorb/ui/ReentryMFD.h"

namespace {

int g_mfdMode = 0;

class ReentryModule : public oapi::Module {
 public:
  explicit ReentryModule(HINSTANCE hDLL) : oapi::Module(hDLL) {}

  void clbkSimulationStart(RenderMode mode) override {
    (void)mode;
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
