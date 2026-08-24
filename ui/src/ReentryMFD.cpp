#include "deorb/ui/ReentryMFD.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "deorb/core/nav/Nav.h"
#include "deorb/adapter/System.h"

namespace {

constexpr double kRadToDeg = 180.0 / 3.14159265358979323846;

// Enough to cover an entry from interface to touchdown at one sample per
// second of simulated time; older samples fall off the front.
constexpr std::size_t kMaxTracePoints = 2000;
constexpr double kTraceInterval = 1.0;  // [s]

void formatValue(char *buffer, std::size_t size, const char *format, double value) {
  std::snprintf(buffer, size, format, value);
}

}  // namespace

ReentryMFD::ReentryMFD(DWORD w, DWORD h, VESSEL *vessel) : MFD2(w, h, vessel) {
  // Register the vessel with the autopilot system so the simulation step starts
  // driving it even before the autopilot is engaged.
  deorb::adapter::System::instance().context(vessel);
}

char *ReentryMFD::ButtonLabel(int bt) {
  static char *label[2] = {const_cast<char *>("ENG"), const_cast<char *>("TGT")};
  return bt < 2 ? label[bt] : nullptr;
}

int ReentryMFD::ButtonMenu(const MFDBUTTONMENU **menu) const {
  static const MFDBUTTONMENU mnu[2] = {
      {"Engage/disengage", nullptr, 'E'},
      {"Select target", nullptr, 'T'},
  };
  if (menu) *menu = mnu;
  return 2;
}

bool ReentryMFD::ConsumeButton(int bt, int event) {
  if (!(event & PANEL_MOUSE_LBDOWN)) return false;
  if (bt == 0) {
    toggleEngage();
    return true;
  }
  return false;
}

bool ReentryMFD::ConsumeKeyBuffered(DWORD key) {
  if (key == OAPI_KEY_E) {
    toggleEngage();
    return true;
  }
  return false;
}

void ReentryMFD::toggleEngage() {
  deorb::adapter::VesselContext &ctx = deorb::adapter::System::instance().context(pV);
  if (ctx.autopilot.engaged()) {
    ctx.autopilot.disengage();
  } else if (ctx.stateValid) {
    ctx.autopilot.engage(ctx.state);
  }
  InvalidateDisplay();
}

void ReentryMFD::writeLine(oapi::Sketchpad *skp, int line, const char *label,
                           const char *value) {
  const int y = line * lineHeight_;
  skp->Text(charWidth_, y, label, static_cast<int>(strlen(label)));
  skp->Text(charWidth_ * 13, y, value, static_cast<int>(strlen(value)));
}

void ReentryMFD::drawStatusBlock(oapi::Sketchpad *skp, int &line) {
  deorb::adapter::VesselContext &ctx = deorb::adapter::System::instance().context(pV);
  const deorb::nav::NavSolution &nav = ctx.autopilot.navSolution();
  char text[64];

  skp->SetTextColor(GetDefaultColour(2));
  writeLine(skp, line++, "STATUS", ctx.autopilot.status().c_str());
  writeLine(skp, line++, "PHASE", deorb::phaseName(ctx.autopilot.phase()));
  writeLine(skp, line++, "TARGET",
            ctx.targetName.empty() ? "none" : ctx.targetName.c_str());
  ++line;

  if (!ctx.stateValid) {
    skp->SetTextColor(GetDefaultColour(3));
    writeLine(skp, line++, "STATE", "unavailable");
    return;
  }

  skp->SetTextColor(GetDefaultColour(0));
  formatValue(text, sizeof(text), "%.0f m", ctx.state.altitude);
  writeLine(skp, line++, "ALTITUDE", text);
  formatValue(text, sizeof(text), "%.0f m/s", ctx.state.airspeed);
  writeLine(skp, line++, "AIRSPEED", text);
  formatValue(text, sizeof(text), "%.0f m/s", ctx.state.groundSpeed);
  writeLine(skp, line++, "GROUNDSPD", text);
  formatValue(text, sizeof(text), "%.2f", ctx.state.mach);
  writeLine(skp, line++, "MACH", text);
  formatValue(text, sizeof(text), "%.2f deg", ctx.state.fpa * kRadToDeg);
  writeLine(skp, line++, "FPA", text);
  formatValue(text, sizeof(text), "%.1f Pa", ctx.state.dynPressure);
  writeLine(skp, line++, "DYN PRESS", text);
  formatValue(text, sizeof(text), "%.3f m/s2", ctx.state.dragAccel);
  writeLine(skp, line++, "DRAG", text);
  ++line;

  skp->SetTextColor(GetDefaultColour(1));
  formatValue(text, sizeof(text), "%.1f km", nav.rangeToGo / 1000.0);
  writeLine(skp, line++, "RANGE", text);
  formatValue(text, sizeof(text), "%.1f deg", nav.azimuthError * kRadToDeg);
  writeLine(skp, line++, "AZ ERROR", text);
  formatValue(text, sizeof(text), "%.1f km", nav.crossrange / 1000.0);
  writeLine(skp, line++, "CROSSRNG", text);
  formatValue(text, sizeof(text), "%.1f km", nav.energyPerWeight / 1000.0);
  writeLine(skp, line++, "E/W", text);
}

void ReentryMFD::drawDragProfile(oapi::Sketchpad *skp, int top) {
  const int left = charWidth_ * 2;
  const int right = static_cast<int>(W) - charWidth_;
  const int bottom = static_cast<int>(H) - lineHeight_;
  if (right <= left || bottom <= top) return;

  skp->SetPen(GetDefaultPen(2, 1));
  skp->Line(left, top, left, bottom);
  skp->Line(left, bottom, right, bottom);

  skp->SetTextColor(GetDefaultColour(2, 1));
  skp->Text(left, top - lineHeight_, "DRAG vs VELOCITY", 16);

  if (trace_.size() < 2) return;

  // Axes are scaled to the flown data. A fixed scale would be meaningless until
  // the reference profile exists and the envelope has been measured.
  float maxSpeed = 1.0f;
  float maxDrag = 1e-3f;
  for (const deorb::ui::TracePoint &p : trace_) {
    maxSpeed = std::max(maxSpeed, p.speed);
    maxDrag = std::max(maxDrag, p.drag);
  }

  const double spanX = right - left;
  const double spanY = bottom - top;

  skp->SetPen(GetDefaultPen(0));
  bool started = false;
  for (const deorb::ui::TracePoint &p : trace_) {
    // Velocity decreases along the trajectory, so the plot reads left to right
    // in the direction of flight when the axis is reversed.
    const int x = left + static_cast<int>(spanX * (1.0 - p.speed / maxSpeed));
    const int y = bottom - static_cast<int>(spanY * (p.drag / maxDrag));
    if (!started) {
      skp->MoveTo(x, y);
      started = true;
    } else {
      skp->LineTo(x, y);
    }
  }

  char text[64];
  std::snprintf(text, sizeof(text), "%.0f m/s  %.2f m/s2", maxSpeed, maxDrag);
  skp->SetTextColor(GetDefaultColour(2, 1));
  skp->Text(left, bottom, text, static_cast<int>(strlen(text)));
}

bool ReentryMFD::Update(oapi::Sketchpad *skp) {
  Title(skp, "Reentry Autopilot");

  skp->SetFont(GetDefaultFont(0));
  // cw and ch are the standard MFD font metrics Orbiter already scaled to the
  // display size; asking the sketchpad again would only duplicate that.
  lineHeight_ = static_cast<int>(ch);
  charWidth_ = static_cast<int>(cw);
  if (lineHeight_ <= 0) lineHeight_ = static_cast<int>(H) / 20;
  if (charWidth_ <= 0) charWidth_ = static_cast<int>(W) / 32;

  deorb::adapter::VesselContext &ctx = deorb::adapter::System::instance().context(pV);
  if (ctx.stateValid &&
      (lastTraceTime_ < 0.0 || ctx.state.time - lastTraceTime_ >= kTraceInterval)) {
    trace_.push_back({static_cast<float>(ctx.state.groundSpeed),
                      static_cast<float>(ctx.state.dragAccel)});
    if (trace_.size() > kMaxTracePoints) trace_.pop_front();
    lastTraceTime_ = ctx.state.time;
  }

  int line = 2;
  drawStatusBlock(skp, line);
  drawDragProfile(skp, (line + 1) * lineHeight_);
  return true;
}

OAPI_MSGTYPE ReentryMFD::MsgProc(UINT msg, UINT mfd, WPARAM wparam, LPARAM lparam) {
  (void)mfd;
  switch (msg) {
    case OAPI_MSG_MFD_OPENED:
      return reinterpret_cast<OAPI_MSGTYPE>(
          new ReentryMFD(LOWORD(wparam), HIWORD(wparam), reinterpret_cast<VESSEL *>(lparam)));
    default:
      break;
  }
  return 0;
}
