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
  // ONE page that draws ground, not two.
  //
  // There were two - a plan view in the runway's frame and a route map in its
  // own - and the project owner asked what the second was for. Nothing: the
  // terminal phase's geometry belongs on the same map as everything else and
  // simply appears on it once there is any. Two frames of the same ground meant
  // the same turn read differently on each, and half the glass showed a page
  // that was not applicable yet.
  enum class Page { Status = 0, Map = 1, Site = 2 };

  void drawStatusBlock(oapi::Sketchpad *skp, int &line);
  void drawDragProfile(oapi::Sketchpad *skp, int top,
                       const deorb::guidance::IGuidance *g, double radius);

  // The whole route on one small screen: the flight plan's boundary positions
  // joined along great circles, the vehicle where it actually is, the runway
  // where it actually is. Nothing here computes guidance; it reads the plan the
  // autopilot already built and draws it.
  void drawMapPage(oapi::Sketchpad *skp);
  void drawSitePage(oapi::Sketchpad *skp);

  // The frame both horizontal pages are drawn in.
  //
  // A moving map, not a chart. The vehicle is nailed to one point on the glass
  // and the world moves under it; the map is turned so that UP IS WHERE THE
  // VEHICLE IS POINTING. That is the orientation every other instrument in the
  // cockpit uses, and it is the only one in which "left" on the screen means
  // "left" out of the window.
  //
  // The vehicle's point sits a third of the screen height up from the bottom
  // rather than in the middle, so two thirds of the glass shows what is ahead
  // and one third what has been flown. A trajectory display is about where the
  // vehicle is going.
  //
  // Both pages share it because they were two different frames before - the
  // plan view drew in the runway's frame and the route page in an
  // equirectangular one auto-scaled to fit - so the same turn read differently
  // on the two of them.
  struct MapFrame {
    int centreX = 0;
    int centreY = 0;
    double metresPerPixel = 1.0;
    double lat = 0.0;      // where the vehicle is [rad]
    double lon = 0.0;
    double heading = 0.0;  // what UP means on this map [rad]
    double radius = 0.0;   // the sphere ranges are measured on [m]

    // Screen position of a point on the ground.
    void project(double pointLat, double pointLon, int &x, int &y) const;

    // Screen position of a point given as metres ahead of and right of the
    // vehicle, which is what the terminal phase's own frame gives directly.
    void projectOffset(double ahead, double right, int &x, int &y) const;
  };

  MapFrame mapFrame(double acrossMetres) const;

  // The terminal phase's own geometry - alignment circle, tangent, threshold -
  // drawn on the caller's map so the two cannot disagree about scale or
  // orientation. Draws nothing until that phase has decided anything.
  // The computed route, drawn as computed - the owner's requirement that the
  // MFD show the path the autopilot plans rather than a decorative circle.
  void drawRoute(oapi::Sketchpad *skp, const MapFrame &map);


  // How wide the map is, across the full width of the screen.
  //
  // Manual once either zoom button is pressed, and AUTOMATIC until then: the
  // first look at a page should contain the runway rather than an empty square
  // of ocean, and the pilot should not have to hunt for the target before the
  // display is worth anything. zoomIndex_ of -1 is that automatic state.
  double mapWidth(double wantMetres) const;
  void zoom(int steps);

  int zoomIndex_ = -1;

  // The width the automatic scale last actually put on the glass, so that the
  // first press of a zoom key steps one rung from what the pilot is LOOKING AT.
  //
  // zoom() used to re-derive a rung from rangeToGo alone, which is not the
  // quantity mapWidth uses - that one also takes the distance to the aim point
  // and a 20 km floor - so the first press jumped to a different part of the
  // ladder and pressing the other key once did not come back. Reported by the
  // owner on 2026-09-01 in exactly those terms.
  //
  // Mutable because drawMapPage is const and this is a record of what was drawn
  // rather than a decision.
  mutable double lastAutoWidth_ = 0.0;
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
