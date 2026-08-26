// MFD mode: drag-velocity profile, current phase and errors.
//
// Reads core state and draws it. It never computes guidance, and it never
// writes to the vessel.

#ifndef DEORB_UI_REENTRYMFD_H
#define DEORB_UI_REENTRYMFD_H

#include "deorb/core/guidance/IGuidance.h"
#include <windows.h>

#include <deque>

#include "Orbitersdk.h"

namespace deorb {
namespace ui {

// One sample of the flown drag-velocity trace.
struct TracePoint {
  float speed = 0.0f;
  float drag = 0.0f;
};

}  // namespace ui
}  // namespace deorb

class ReentryMFD : public MFD2 {
 public:
  ReentryMFD(DWORD w, DWORD h, VESSEL *vessel);
  ~ReentryMFD() override = default;

  char *ButtonLabel(int bt) override;
  int ButtonMenu(const MFDBUTTONMENU **menu) const override;
  bool ConsumeButton(int bt, int event) override;
  bool ConsumeKeyBuffered(DWORD key) override;
  bool Update(oapi::Sketchpad *skp) override;

  static OAPI_MSGTYPE MsgProc(UINT msg, UINT mfd, WPARAM wparam, LPARAM lparam);

 private:
  // Two pages rather than a smaller version of both on one. The numbers page
  // answers "is it doing the right thing"; the plan view answers "where is it
  // going", and that one is a picture or it is nothing: an MFD is 256 pixels
  // across and a shrunken plan view is unreadable at exactly the moment the
  // alignment turn is worth looking at.
  enum class Page { Status = 0, Plan = 1 };

  void drawStatusBlock(oapi::Sketchpad *skp, int &line);
  void drawDragProfile(oapi::Sketchpad *skp, int top,
                       const deorb::guidance::IGuidance *g, double radius);
  void drawPlanView(oapi::Sketchpad *skp);
  void writeLine(oapi::Sketchpad *skp, int line, const char *label, const char *value);

  void toggleEngage();

  Page page_ = Page::Status;

  int lineHeight_ = 0;
  int charWidth_ = 0;

  // The trace is kept per MFD instance rather than in the core, because it is a
  // display artefact with a display-driven sample rate.
  std::deque<deorb::ui::TracePoint> trace_;
  double lastTraceTime_ = -1.0;
};

#endif  // DEORB_UI_REENTRYMFD_H
