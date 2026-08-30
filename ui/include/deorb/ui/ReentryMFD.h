// MFD mode: drag-velocity profile, current phase and errors.
//
// Reads core state and draws it. It never computes guidance, and it never
// writes to the vessel.

#ifndef DEORB_UI_REENTRYMFD_H
#define DEORB_UI_REENTRYMFD_H

#include "deorb/core/guidance/IGuidance.h"
#include <windows.h>

#include <deque>
#include <string>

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

  // The scenario's own statement of where it is going.
  //
  // MFDAPI.h documents ReadStatus and WriteStatus as the way an MFD mode
  // persists parameters through a scenario, and this uses them for the one
  // parameter a scenario has no other way to state. Before it existed the
  // target came from site.json, a file this MFD writes, so a shipped scenario
  // flew to wherever the previous session had gone - measured 2026-08-29 on
  // three flights in a row, all named for the Shuttle Landing Facility and all
  // flown at Habana.
  //
  //   BEGIN_MFD Left
  //     TYPE User
  //     MODE Reentry AP
  //     TARGET Shuttle Landing Facility
  //     RUNWAY 15
  //   END_MFD
  //
  // TARGET is matched as a substring of the name Orbiter gives the base, the
  // same rule site.json uses. RUNWAY names the end and may be omitted, in which
  // case the approach selection chooses.
  void ReadStatus(FILEHANDLE scn) override;
  void WriteStatus(FILEHANDLE scn) const override;

  static OAPI_MSGTYPE MsgProc(UINT msg, UINT mfd, WPARAM wparam, LPARAM lparam);

 private:
  // Two pages rather than a smaller version of both on one. The numbers page
  // answers "is it doing the right thing"; the plan view answers "where is it
  // going", and that one is a picture or it is nothing: an MFD is 256 pixels
  // across and a shrunken plan view is unreadable at exactly the moment the
  // alignment turn is worth looking at.
  //
  // A third page for choosing where to land. It is a page and not a dialog
  // because an MFD has no dialogs, and because choosing a runway is something a
  // pilot does while looking at the plan view and the energy - not in a modal
  // box that hides both.
  enum class Page { Status = 0, Plan = 1, Route = 2, Site = 3 };

  void drawStatusBlock(oapi::Sketchpad *skp, int &line);
  void drawDragProfile(oapi::Sketchpad *skp, int top,
                       const deorb::guidance::IGuidance *g, double radius);
  void drawPlanView(oapi::Sketchpad *skp);

  // The whole route on one small screen: the flight plan's boundary positions
  // joined along great circles, the vehicle where it actually is, the runway
  // where it actually is. Nothing here computes guidance; it reads the plan the
  // autopilot already built and draws it.
  void drawRoutePage(oapi::Sketchpad *skp);
  void drawSitePage(oapi::Sketchpad *skp);
  void writeLine(oapi::Sketchpad *skp, int line, const char *label, const char *value);

  // What the site page's five buttons do. Named rather than numbered, because
  // the same five actions are reachable from both the buttons and the keys and
  // two switch statements over raw indices drift apart.
  enum class SiteAction { NextSite, NextRunway, Save, Automatic, Back };
  bool siteAction(SiteAction action);

  void toggleEngage();

  Page page_ = Page::Status;

  // The last thing the site page did, and whether it worked. Cleared whenever
  // the selection moves, so a confirmation cannot outlive the thing it confirms.
  std::string message_;
  bool saved_ = false;

  int lineHeight_ = 0;
  int charWidth_ = 0;

  // The trace is kept per MFD instance rather than in the core, because it is a
  // display artefact with a display-driven sample rate.
  std::deque<deorb::ui::TracePoint> trace_;
  double lastTraceTime_ = -1.0;
};

#endif  // DEORB_UI_REENTRYMFD_H
