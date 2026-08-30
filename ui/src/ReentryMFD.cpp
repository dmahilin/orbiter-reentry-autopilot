#include "deorb/ui/ReentryMFD.h"

#include "deorb/core/terminal/TaemTerminal.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "deorb/core/nav/Nav.h"
#include "deorb/adapter/OrbiterAdapter.h"
#include "deorb/adapter/System.h"

namespace {

constexpr double kPi = 3.14159265358979323846;
constexpr double kRadToDeg = 180.0 / kPi;

// Enough to cover an entry from interface to touchdown at one sample per
// second of simulated time; older samples fall off the front.
constexpr std::size_t kMaxTracePoints = 2000;
constexpr double kTraceInterval = 1.0;  // [s]

void formatValue(char *buffer, std::size_t size, const char *format, double value) {
  std::snprintf(buffer, size, format, value);
}

}  // namespace

ReentryMFD::ReentryMFD(DWORD w, DWORD h, VESSEL *vessel) : MFD2(w, h, vessel) {
  oapiWriteLog(const_cast<char *>("DeorbMFD: MFD mode constructed"));
  // Register the vessel with the autopilot system so the simulation step starts
  // driving it even before the autopilot is engaged.
  deorb::adapter::System::instance().context(vessel);
}

char *ReentryMFD::ButtonLabel(int bt) {
  // The middle button is blank, not TGT.
  //
  // It was labelled TGT and listed in the menu as "Select target" with the
  // shortcut T, while ConsumeButton handled only buttons 0 and 2 and
  // ConsumeKeyBuffered only E and P. Pressing it did nothing whatever. There is
  // nothing behind it to do: the landing site and the approach are chosen by
  // ApproachSelector from the energy available and the wind at the runway, among
  // four approaches rather than a list of sites, so there is no choice here for
  // a pilot to make. An advertised control that does nothing is the same defect
  // as a status line reporting the wrong state - the instrument lying about the
  // machine - and this file spent today removing the other kind.
  //
  // The position is kept rather than the list shortened, so that PLN stays on
  // the button it has always been on. ConsumeButton tests bt == 2 for it.
  // An EMPTY LABEL, not a null one. MFDAPI.h says this returns "a 0-terminated
  // character string of up to 3 characters", and the base class returns 0 to
  // mean there is no button at all - so a null in the middle of the list told
  // Orbiter the list ended there and took PLN down with it. Reported from the
  // cockpit within the hour: the button labels had gone.
  //
  // The middle button now has something behind it: SIT opens the site page,
  // where the pilot chooses where to land. The paragraph above stays because
  // its point stands - an advertised control that does nothing is the
  // instrument lying about the machine - and it is now satisfied rather than
  // worked around.
  static char *flying[3] = {const_cast<char *>("ENG"), const_cast<char *>("SIT"),
                            const_cast<char *>("PLN")};

  // The site page has its own controls. Cycling and committing are separate:
  // a pilot looking at eleven bases has not chosen ten of them, so nothing is
  // written until SAV is pressed.
  static char *site[5] = {const_cast<char *>("SIT"), const_cast<char *>("RWY"),
                          const_cast<char *>("SAV"), const_cast<char *>("AUT"),
                          const_cast<char *>("BCK")};

  if (page_ == Page::Site) return bt < 5 ? site[bt] : nullptr;
  return bt < 3 ? flying[bt] : nullptr;
}

int ReentryMFD::ButtonMenu(const MFDBUTTONMENU **menu) const {
  static const MFDBUTTONMENU flying[3] = {
      {"Engage/disengage", nullptr, 'E'},
      {"Landing site", "select", 'S'},
      {"Plan view", "on/off", 'P'},
  };
  static const MFDBUTTONMENU site[5] = {
      {"Next site", nullptr, 'S'},
      {"Next runway", "end", 'R'},
      {"Save choice", "to file", 'V'},
      {"Automatic", "let it choose", 'A'},
      {"Back", nullptr, 'B'},
  };
  if (page_ == Page::Site) {
    if (menu) *menu = site;
    return 5;
  }
  if (menu) *menu = flying;
  return 3;
}

bool ReentryMFD::ConsumeButton(int bt, int event) {
  if (!(event & PANEL_MOUSE_LBDOWN)) return false;

  if (page_ == Page::Site) {
    switch (bt) {
      case 0: return siteAction(SiteAction::NextSite);
      case 1: return siteAction(SiteAction::NextRunway);
      case 2: return siteAction(SiteAction::Save);
      case 3: return siteAction(SiteAction::Automatic);
      case 4: return siteAction(SiteAction::Back);
      default: return false;
    }
  }

  if (bt == 0) {
    toggleEngage();
    return true;
  }
  if (bt == 1) {
    page_ = Page::Site;
    // The buttons change with the page, and Orbiter only re-reads their labels
    // when it is told to. Without this the site page came up still labelled
    // ENG/SIT/PLN, so SAV, AUT and BCK were not drawn at all and there was
    // visibly no way back out - reported from the cockpit within the hour.
    InvalidateButtons();
    InvalidateDisplay();
    return true;
  }
  if (bt == 2) {
    page_ = page_ == Page::Status ? Page::Plan
            : page_ == Page::Plan ? Page::Route : Page::Status;
    InvalidateButtons();
    InvalidateDisplay();
    return true;
  }
  return false;
}

bool ReentryMFD::ConsumeKeyBuffered(DWORD key) {
  if (page_ == Page::Site) {
    switch (key) {
      case OAPI_KEY_S: return siteAction(SiteAction::NextSite);
      case OAPI_KEY_R: return siteAction(SiteAction::NextRunway);
      case OAPI_KEY_V: return siteAction(SiteAction::Save);
      case OAPI_KEY_A: return siteAction(SiteAction::Automatic);
      case OAPI_KEY_B: return siteAction(SiteAction::Back);
      default: break;
    }
  }

  if (key == OAPI_KEY_E) {
    toggleEngage();
    return true;
  }
  if (key == OAPI_KEY_S) {
    page_ = Page::Site;
    // The buttons change with the page, and Orbiter only re-reads their labels
    // when it is told to. Without this the site page came up still labelled
    // ENG/SIT/PLN, so SAV, AUT and BCK were not drawn at all and there was
    // visibly no way back out - reported from the cockpit within the hour.
    InvalidateButtons();
    InvalidateDisplay();
    return true;
  }
  if (key == OAPI_KEY_P) {
    page_ = page_ == Page::Status ? Page::Plan
            : page_ == Page::Plan ? Page::Route : Page::Status;
    InvalidateButtons();
    InvalidateDisplay();
    return true;
  }
  return false;
}

bool ReentryMFD::siteAction(SiteAction action) {
  deorb::adapter::System &system = deorb::adapter::System::instance();
  deorb::adapter::VesselContext &ctx = system.context(pV);

  switch (action) {
    case SiteAction::NextSite:
      system.cycleSite(ctx, +1);
      break;
    case SiteAction::NextRunway:
      system.cycleRunway(ctx, +1);
      break;
    case SiteAction::Save: {
      std::string error;
      saved_ = system.saveChoice(ctx, error);
      message_ = saved_ ? "saved to site.json" : error;
      break;
    }
    case SiteAction::Automatic:
      system.clearChoice(ctx);
      saved_ = true;
      message_ = "automatic - the autopilot chooses";
      break;
    case SiteAction::Back:
      page_ = Page::Status;
      InvalidateButtons();
      break;
  }

  // Anything that changes the selection makes a saved message stale, and a
  // stale confirmation is worse than none: it says the file matches the display
  // when it no longer does.
  if (action == SiteAction::NextSite || action == SiteAction::NextRunway) {
    saved_ = false;
    message_.clear();
  }

  InvalidateDisplay();
  return true;
}

void ReentryMFD::toggleEngage() {
  deorb::adapter::VesselContext &ctx = deorb::adapter::System::instance().context(pV);
  if (ctx.autopilot.engaged()) {
    ctx.autopilot.disengage();
  } else if (ctx.stateValid) {
    // One engage path, shared with the headless auto-engage. Two of them drift
    // apart, and then a batch run tests something the pilot never flies.
    deorb::adapter::engageAutopilot(ctx);
  }
  InvalidateDisplay();
}

// Where to land, and what the alternatives are.
//
// Shows the whole planet's landable bases in one list rather than a name to
// scroll blindly through, because the decision a pilot is making is a
// comparison: this field is nearer, that one has a longer strip. Distance and
// length are the two numbers that decide it, so they are on every row.
//
// The runways of the SELECTED site are listed under it with both ends, because
// 33 and 15 are two different approaches to one strip and choosing between them
// is half the decision.
void ReentryMFD::drawSitePage(oapi::Sketchpad *skp) {
  deorb::adapter::VesselContext &ctx = deorb::adapter::System::instance().context(pV);
  char text[96];
  int line = 2;

  if (ctx.sites.empty()) {
    skp->SetTextColor(0x0000FF);
    const char *none = ctx.siteError.empty() ? "no landable base on this planet"
                                             : ctx.siteError.c_str();
    skp->Text(charWidth_, line * lineHeight_, none, static_cast<int>(strlen(none)));
    return;
  }

  skp->SetTextColor(0x00FFFF);
  const char *heading = "LANDING SITE";
  skp->Text(charWidth_, line * lineHeight_, heading, static_cast<int>(strlen(heading)));
  ++line;
  skp->SetTextColor(0x00FF00);

  // The bases, nearest first, with the chosen one marked. Bounded so a planet
  // with fifty bases cannot run off the bottom of a 256 pixel display.
  const int rows = 6;
  int first = ctx.siteIndex - rows / 2;
  if (first < 0) first = 0;
  if (first + rows > static_cast<int>(ctx.sites.size())) {
    first = static_cast<int>(ctx.sites.size()) - rows;
  }
  if (first < 0) first = 0;

  for (int i = first; i < static_cast<int>(ctx.sites.size()) && i < first + rows; ++i) {
    const deorb::adapter::LandingSite &site = ctx.sites[i];
    double longest = 0.0;
    for (const deorb::nav::Runway &r : site.runways) longest = std::max(longest, r.length);
    std::snprintf(text, sizeof(text), "%c %-16.16s %5.0f km %5.0f m",
                  i == ctx.siteIndex ? '>' : ' ', site.name.c_str(), site.range / 1000.0,
                  longest);
    if (i == ctx.siteIndex) skp->SetTextColor(0xFFFFFF);
    skp->Text(charWidth_, line * lineHeight_, text, static_cast<int>(strlen(text)));
    if (i == ctx.siteIndex) skp->SetTextColor(0x00FF00);
    ++line;
  }

  ++line;
  skp->SetTextColor(0x00FFFF);
  const char *rwyHeading = "RUNWAY";
  skp->Text(charWidth_, line * lineHeight_, rwyHeading, static_cast<int>(strlen(rwyHeading)));
  ++line;
  skp->SetTextColor(0x00FF00);

  const deorb::adapter::LandingSite &chosen = ctx.sites[ctx.siteIndex];
  for (std::size_t r = 0; r < chosen.runways.size(); ++r) {
    for (int end = 0; end < 2; ++end) {
      const bool here = static_cast<int>(r) == ctx.runwayIndex && end == ctx.runwayEnd;
      const deorb::Target t = chosen.runways[r].target(end);
      std::snprintf(text, sizeof(text), "%c %02d   %5.0f m   %5.1f deg",
                    here ? '>' : ' ', chosen.runways[r].designator(end),
                    chosen.runways[r].length, t.heading * 57.29577951308232);
      if (here) skp->SetTextColor(0xFFFFFF);
      skp->Text(charWidth_, line * lineHeight_, text, static_cast<int>(strlen(text)));
      if (here) skp->SetTextColor(0x00FF00);
      ++line;
    }
  }

  ++line;
  // What the autopilot will actually do with this, which is not the same
  // question as what is highlighted: an unpinned choice leaves the selection
  // free to change its mind about the end from the energy it has.
  const char *state = ctx.runwayPinned ? "pinned - the autopilot keeps this end"
                                       : "automatic - it chooses end and side";
  skp->Text(charWidth_, line * lineHeight_, state, static_cast<int>(strlen(state)));
  ++line;

  if (!message_.empty()) {
    skp->SetTextColor(saved_ ? 0x00FF00 : 0x0000FF);
    skp->Text(charWidth_, line * lineHeight_, message_.c_str(),
              static_cast<int>(message_.size()));
  }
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

  // Anything wrong is said in red, at the top, before the numbers.
  //
  // The reason is what this display is for. A status line that reads
  // "DEORBIT: no ignition point reaches the acceptance window" in the same
  // green as the altitude is a sentence nobody notices, and the whole point of
  // an instrument is that a problem announces itself rather than waiting to be
  // deduced from figures that all look plausible.
  const std::string &status = ctx.autopilot.status();
  const bool engaged = ctx.autopilot.engaged();
  const bool bad = !ctx.profileError.empty() || !ctx.siteError.empty() ||
                   (!engaged && status.find(':') != std::string::npos) ||
                   status.find("NO ") == 0;

  skp->SetTextColor(GetDefaultColour(bad ? 3 : 2));
  writeLine(skp, line++, "STATUS", status.c_str());

  // The reason, spelled out, and wrapped: these messages name a missing profile
  // key or a base with no runway, and truncating them to the width of the
  // display would remove exactly the part that says which.
  if (bad) {
    std::string detail = !ctx.profileError.empty()
                             ? ctx.profileError
                             : (!ctx.siteError.empty() ? ctx.siteError : std::string());

    // A failed burn search gets its own account rather than the one-line
    // status. The status says the search found nothing; these lines say what
    // it was asked for and what stopped every candidate, which is the
    // difference between knowing there is a problem and knowing which one.
    const std::vector<std::string> &report = ctx.autopilot.burnReport();
    if (detail.empty() && !report.empty()) {
      for (std::size_t i = 0; i < report.size(); ++i) {
        detail += report[i];
        if (i + 1 < report.size()) detail += " / ";
      }
    }

    if (!detail.empty()) {
      const std::size_t width = 26;
      for (std::size_t at = 0; at < detail.size() && line < 10; at += width) {
        writeLine(skp, line++, at == 0 ? "REASON" : "", detail.substr(at, width).c_str());
      }
    }
  }

  // The phase, and inside the terminal phase the leg as well. They are not the
  // same statement: the phase says which law is flying, the leg says which part
  // of the approach it is in, and an approach that is stuck in one leg is the
  // single most useful thing this display can show.
  {
    const deorb::terminal::TaemTerminal *taem =
        dynamic_cast<const deorb::terminal::TaemTerminal *>(ctx.autopilot.terminalStrategy());
    if (taem && !deorb::isEntryPhase(ctx.autopilot.phase())) {
      std::snprintf(text, sizeof(text), "%s / %s", deorb::phaseName(ctx.autopilot.phase()),
                    deorb::terminal::TaemTerminal::legName(taem->leg()));
      writeLine(skp, line++, "PHASE", text);
    } else {
      writeLine(skp, line++, "PHASE", deorb::phaseName(ctx.autopilot.phase()));
    }
  }
  const bool haveTarget = !ctx.targetName.empty() && !ctx.runways.empty();
  skp->SetTextColor(GetDefaultColour(haveTarget ? 2 : 3));
  writeLine(skp, line++, "TARGET", haveTarget ? ctx.targetName.c_str() : "NONE");
  skp->SetTextColor(GetDefaultColour(2));

  // The burn, while there is one to watch.
  //
  // A countdown and a remaining delta-v are the two numbers that say whether
  // the burn is going to happen and whether it is going the way it was solved.
  // They are the autopilot's own, so what is displayed is what the cutoff will
  // act on.
  if (deorb::isDeorbitPhase(ctx.autopilot.phase())) {
    const deorb::deorbit::Solution &burn = ctx.autopilot.deorbitSolution();
    const double countdown = ctx.autopilot.burnCountdown();
    const bool burning = ctx.autopilot.phase() == deorb::Phase::DeorbitBurn;

    if (burning) {
      // Amber while the engine is lit, because it is the one part of this
      // flight where the vehicle is spending something it cannot get back.
      skp->SetTextColor(GetDefaultColour(4));
      writeLine(skp, line++, "IGNITION", "BURNING");
    } else {
      const int total = static_cast<int>(countdown < 0.0 ? 0.0 : countdown);
      std::snprintf(text, sizeof(text), "T-%02d:%02d", total / 60, total % 60);
      writeLine(skp, line++, "IGNITION", text);
    }

    std::snprintf(text, sizeof(text), "%.1f of %.1f m/s", ctx.autopilot.burnRemaining(),
                  burn.deltaV);
    writeLine(skp, line++, "DV LEFT", text);
    skp->SetTextColor(GetDefaultColour(2));

    std::snprintf(text, sizeof(text), "%.0f km, %.0f km off", burn.entryRange / 1000.0,
                  burn.entryCrossrange / 1000.0);
    writeLine(skp, line++, "AT ENTRY", text);
  }

  ++line;

  if (!ctx.stateValid) {
    skp->SetTextColor(GetDefaultColour(3));
    writeLine(skp, line++, "STATE", "unavailable");
    return;
  }

  // Altitude, airspeed, ground speed, Mach, flight path angle and dynamic
  // pressure used to be listed here and are not any more.
  //
  // Every one of them is on Orbiter's own Surface MFD, and a panel has a fixed
  // number of lines. Spending them on figures the pilot can already read
  // elsewhere pushes out the ones only this autopilot knows: what it is
  // regulating, what it wants, what it is getting, and what is stopping it.
  // Drag went with them because it appears below as the regulated quantity.

  skp->SetTextColor(GetDefaultColour(1));
  formatValue(text, sizeof(text), "%.1f km", nav.rangeToGo / 1000.0);
  writeLine(skp, line++, "RANGE", text);
  formatValue(text, sizeof(text), "%.1f deg", nav.azimuthError * kRadToDeg);
  writeLine(skp, line++, "AZ ERROR", text);
  formatValue(text, sizeof(text), "%.1f km", nav.crossrange / 1000.0);
  writeLine(skp, line++, "CROSSRNG", text);
  formatValue(text, sizeof(text), "%.1f km", nav.energyPerWeight / 1000.0);
  writeLine(skp, line++, "E/W", text);
  ++line;

  // What this phase is regulating, what it wants, what it has, and the error
  // between them. Every phase regulates a different quantity, so the row is
  // labelled with the quantity's own name rather than assuming one: the entry
  // holds drag, the terminal holds altitude, and a later strategy will hold
  // something else again.
  //
  // The error is the number worth watching. A phase whose error will not come
  // down is a phase that has lost its authority, and that shows here long
  // before it shows in the trajectory.
  const char *quantity = "";
  double reference = 0.0;
  double actual = 0.0;
  double error = 0.0;
  const char *limiter = "";

  if (deorb::isEntryPhase(ctx.autopilot.phase())) {
    const deorb::guidance::IGuidance *g = ctx.autopilot.guidanceStrategy();
    if (g) {
      const deorb::guidance::Diagnostics &d = g->diagnostics();
      quantity = d.regulatedQuantity;
      reference = d.reference;
      actual = d.actual;
      error = d.error;
    }
  } else {
    const deorb::terminal::ITerminal *t = ctx.autopilot.terminalStrategy();
    if (t) {
      const deorb::terminal::Diagnostics &d = t->diagnostics();
      quantity = d.regulatedQuantity;
      reference = d.reference;
      actual = d.actual;
      error = d.error;
    }
    const deorb::terminal::TaemTerminal *taem =
        dynamic_cast<const deorb::terminal::TaemTerminal *>(t);
    if (taem) limiter = taem->terminalState().limiter;
  }

  if (quantity && quantity[0] != '\0') {
    skp->SetTextColor(GetDefaultColour(2));
    writeLine(skp, line++, "REGULATING", quantity);

    skp->SetTextColor(GetDefaultColour(0));
    formatValue(text, sizeof(text), "%.3f", reference);
    writeLine(skp, line++, "WANTED", text);
    formatValue(text, sizeof(text), "%.3f", actual);
    writeLine(skp, line++, "ACTUAL", text);

    // In words as well as in sign, because a sign has to be interpreted and a
    // word does not.
    //
    // A number on its own invites the reading its sign suggests, and the
    // suggestion was wrong in the one case that matters. On 2026-08-26 the
    // vehicle sat thirty metres UNDER its glide slope all the way to the
    // ground while this line read a small positive number, because the field
    // had quietly become the sink rate error at the start of the flare. Anyone
    // reading it concluded the vehicle was high. It flew into the ground short
    // of the runway.
    //
    // So: the height error, always, said outright. LOW means below the path and
    // there is no arithmetic to do.
    const bool low = error < 0.0;
    skp->SetTextColor(GetDefaultColour(std::fabs(error) > 0.0 ? 3 : 1));
    if (std::strcmp(quantity, "ALTITUDE") == 0) {
      std::snprintf(text, sizeof(text), "%+.0f m %s", error,
                    std::fabs(error) < 1.0 ? "ON PATH" : (low ? "LOW" : "HIGH"));
    } else {
      formatValue(text, sizeof(text), "%+.3f", error);
    }
    writeLine(skp, line++, "ERROR", text);

    // The sink rate BESIDE the height error, never instead of it.
    //
    // Both are needed and they answer different questions: the height says
    // where the vehicle is, the sink rate says whether it is coming back. A
    // vehicle low and sinking slower is recovering; one low and sinking faster
    // is not, and the two look identical on the height line alone.
    if (!deorb::isEntryPhase(ctx.autopilot.phase())) {
      const deorb::terminal::ITerminal *t = ctx.autopilot.terminalStrategy();
      if (t) {
        const deorb::terminal::Diagnostics &d = t->diagnostics();
        skp->SetTextColor(GetDefaultColour(0));
        std::snprintf(text, sizeof(text), "%+.1f of %+.1f m/s", d.altitudeRate,
                      d.referenceAltitudeRate);
        writeLine(skp, line++, "SINK", text);
      }
    }

    // The energy margin, next to the altitude error, because the two disagree
    // regularly and only one of them decides what the speedbrake does.
    //
    // Being below the reference altitude is not being short of energy. A
    // vehicle low and fast has a surplus and must spend it; one high and slow
    // has a deficit despite the height. Shown alone, an altitude error of minus
    // seventy metres beside a fully extended speedbrake reads as a fault, and
    // on 2026-08-25 it was reported as one: the energy margin at that instant
    // was plus two hundred and sixteen metres and the brake was right. The
    // panel was simply not showing the quantity the decision was made on.
    //
    // Signed and coloured like the error above: green for a surplus, which is
    // spendable, amber for a deficit, which is not recoverable.
    if (!deorb::isEntryPhase(ctx.autopilot.phase())) {
      const deorb::terminal::ITerminal *t = ctx.autopilot.terminalStrategy();
      if (t) {
        const double margin = t->diagnostics().energyMargin;
        skp->SetTextColor(GetDefaultColour(margin >= 0.0 ? 2 : 4));
        std::snprintf(text, sizeof(text), "%+.0f m", margin);
        writeLine(skp, line++, "ENERGY", text);
      }
    }

    if (limiter && limiter[0] != '\0') {
      skp->SetTextColor(GetDefaultColour(1));
      writeLine(skp, line++, "LIMITED BY", limiter);
    }
  }
}

void ReentryMFD::drawDragProfile(oapi::Sketchpad *skp, int top,
                                 const deorb::guidance::IGuidance *g, double radius) {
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

  // The reference curve first, so the flown trace is drawn over it.
  //
  // Without it this page shows that the vehicle slowed down, which was never in
  // question. Everything the picture has to say is in the distance between the
  // two lines: above the reference the vehicle is spending energy faster than
  // planned, below it slower, and the shape of the gap says which way the range
  // is going.
  {
    if (g && radius > 0.0) {
      skp->SetPen(GetDefaultPen(2));
      bool drawn = false;
      const int steps = 60;
      for (int i = 0; i <= steps; ++i) {
        const double v = maxSpeed * static_cast<double>(i) / steps;
        if (v < 1.0) continue;
        const double d = g->referenceAt(v, radius);
        if (d <= 0.0) continue;
        const int x = left + static_cast<int>(spanX * (1.0 - v / maxSpeed));
        const int y = bottom - static_cast<int>(spanY * std::min(d / maxDrag, 1.2));
        if (!drawn) {
          skp->MoveTo(x, y);
          drawn = true;
        } else {
          skp->LineTo(x, y);
        }
      }
    }
  }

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

void ReentryMFD::drawPlanView(oapi::Sketchpad *skp) {
  deorb::adapter::VesselContext &ctx = deorb::adapter::System::instance().context(pV);
  const deorb::terminal::ITerminal *terminal = ctx.autopilot.terminalStrategy();
  if (!terminal) return;
  const deorb::terminal::Diagnostics &d = terminal->diagnostics();

  const int left = charWidth_;
  const int right = static_cast<int>(W) - charWidth_;
  const int top = lineHeight_ * 2;
  const int bottom = static_cast<int>(H) - lineHeight_ * 2;
  if (right <= left || bottom <= top) return;

  char text[64];

  // Nothing to draw until the terminal phase has an opinion. Saying so is
  // better than an empty box, which reads as a broken display rather than as
  // a page that is not applicable yet.
  if (d.hacRadius <= 0.0) {
    skp->SetTextColor(GetDefaultColour(1));
    skp->Text(left, top, "PLAN VIEW", 9);
    skp->Text(left, top + lineHeight_ * 2, "no alignment path yet", 21);
    skp->SetTextColor(GetDefaultColour(1));
    skp->Text(left, top + lineHeight_ * 3, "available in the terminal phase", 31);
    return;
  }

  // The frame is the runway's: x along the landing direction with the threshold
  // at the origin, y to the right of it. An arriving vehicle has negative x.
  // Drawn with x running up the screen so the picture matches the way the
  // approach is flown and the way it is drawn in every approach plate.
  //
  // Scale so that everything that matters fits: the vehicle, the whole
  // alignment circle, and the final straight. Recomputed every frame rather
  // than fixed, because this view is useful from a hundred kilometres out and
  // again at two, and no single scale serves both.
  double spanX = 1.0, spanY = 1.0, midX = 0.0, midY = 0.0;
  {
    const double xs[4] = {d.vehicleX, d.hacCentreX - d.hacRadius, d.hacCentreX + d.hacRadius,
                          2500.0};
    const double ys[4] = {d.vehicleY, d.hacCentreY - d.hacRadius, d.hacCentreY + d.hacRadius,
                          0.0};
    double minX = xs[0], maxX = xs[0], minY = ys[0], maxY = ys[0];
    for (int i = 1; i < 4; ++i) {
      minX = std::min(minX, xs[i]);
      maxX = std::max(maxX, xs[i]);
      minY = std::min(minY, ys[i]);
      maxY = std::max(maxY, ys[i]);
    }
    spanX = std::max(maxX - minX, 1000.0) * 1.15;
    spanY = std::max(maxY - minY, 1000.0) * 1.15;

    // Centre on the middle of what is being drawn, not on the threshold.
    //
    // Anchoring the origin at the threshold and scaling to the span are two
    // different statements, and holding both at once only agrees when the
    // vehicle happens to be near the runway. At a hundred and forty kilometres
    // out it put the vehicle off the top of the plot, so the page showed a path
    // with nothing flying it.
    midX = 0.5 * (minX + maxX);
    midY = 0.5 * (minY + maxY);
  }

  // One scale for both axes. A plan view with different scales on x and y turns
  // a circle into an ellipse and a forty five degree intercept into something
  // else, which defeats the purpose of drawing it at all.
  const double pixelsPerMetre =
      std::min((right - left) / spanY, (bottom - top) / spanX);
  const int originX = (left + right) / 2;
  const int originY = (top + bottom) / 2;

  auto sx = [&](double y) {
    return originX + static_cast<int>((y - midY) * pixelsPerMetre);
  };
  auto sy = [&](double x) {
    return originY - static_cast<int>((x - midX) * pixelsPerMetre);
  };

  skp->SetTextColor(GetDefaultColour(2, 1));
  skp->Text(left, lineHeight_,
            d.sTurning ? "PLAN VIEW  -  S-TURN, NOT YET ON THE PATH" : "PLAN VIEW",
            d.sTurning ? 40 : 9);

  // The two numbers that decide the landing, on this page as well.
  //
  // A plan view answers where the vehicle is going and says nothing about
  // whether it will get there. Both questions are live at once on an approach,
  // and having to change page to see the second one is how a vehicle ends up
  // thirty metres under its glide slope with a tidy looking ground track.
  {
    char text[64];
    const int right = static_cast<int>(W) - charWidth_ * 26;
    skp->SetTextColor(GetDefaultColour(0));
    std::snprintf(text, sizeof(text), "%+.0f m %s", d.altitudeError,
                  std::fabs(d.altitudeError) < 1.0
                      ? "ON PATH"
                      : (d.altitudeError < 0.0 ? "LOW" : "HIGH"));
    skp->SetTextColor(GetDefaultColour(std::fabs(d.altitudeError) > 1.0 ? 3 : 1));
    skp->Text(right, lineHeight_, text, static_cast<int>(std::strlen(text)));

    skp->SetTextColor(GetDefaultColour(0));
    std::snprintf(text, sizeof(text), "%+.1f of %+.1f m/s", d.altitudeRate,
                  d.referenceAltitudeRate);
    skp->Text(right, 2 * lineHeight_, text, static_cast<int>(std::strlen(text)));

    std::snprintf(text, sizeof(text), "E %+.0f m", d.energyMargin);
    skp->SetTextColor(GetDefaultColour(d.energyMargin < 0.0 ? 1 : 0));
    skp->Text(right, 3 * lineHeight_, text, static_cast<int>(std::strlen(text)));
  }

  // Extended centreline, drawn across whatever the view currently covers, and
  // the runway itself as a short solid stub beyond the threshold.
  skp->SetPen(GetDefaultPen(2, 1));
  skp->Line(sx(0.0), sy(midX - spanX), sx(0.0), sy(midX + spanX));
  skp->SetPen(GetDefaultPen(2));
  skp->Line(sx(0.0), sy(0.0), sx(0.0), sy(2500.0));

  // The alignment SPIRAL, not a circle.
  //
  // RTURN = RF + R1 psi. It is widest where the vehicle meets it and tightens
  // to RF at rollout, and it is tangent to the extended centreline only there,
  // at the rollout point, where its radius has come down to the offset of its
  // own centre. Drawn as one circle at the current radius it is 8.4 km wide
  // around a centre 6.0 km off the centreline, so it crosses the runway and the
  // page shows a path the guidance never intended to fly.
  //
  // Psi is measured from rollout backwards, which is the same sense the turn
  // angle is reported in, so the locus below runs from the runway outwards.
  skp->SetPen(GetDefaultPen(1));
  {
    const int steps = 64;
    const double turns = 2.0 * 3.14159265358979323846;
    int px = 0, py = 0;
    for (int i = 0; i <= steps; ++i) {
      const double psi = turns * i / steps;
      const double r = d.hacRolloutRadius + d.hacRadiusGain * psi;
      // At psi = 0 the vehicle sits at the rollout point, which is directly
      // "below" the centre in the runway frame: at radial -hacSide from it.
      const double a = -d.hacSide * (0.5 * 3.14159265358979323846) +
                       (d.hacSide > 0 ? -psi : psi);
      const double x = d.hacCentreX + r * std::cos(a);
      const double y = d.hacCentreY + r * std::sin(a);
      const int cx = sx(y), cy = sy(x);
      if (i == 0) {
        skp->MoveTo(cx, cy);
      } else {
        skp->Line(px, py, cx, cy);
      }
      px = cx;
      py = cy;
    }
  }

  // The path still to fly, in the order it is flown: in to the tangent, around
  // the spiral to the rollout point, then down the final straight. This is the
  // whole point of the page. Everything else on it is context.
  skp->SetPen(GetDefaultPen(0));
  {
    // Rollout sits on the centreline at finalDistance, which is where the
    // circle touches it.
    const double rolloutX = -d.finalDistance;
    const double rolloutY = 0.0;

    // Entry to the turn: the TANGENT point, which is where a straight leg can
    // actually join a circle.
    //
    // This used to project the vehicle's radial onto the circle and draw a line
    // to that. The nearest point of a circle along its own radius is where a
    // path meets it at a right angle, which is the one place a turn cannot be
    // joined from, and the picture showed a straight line burying itself in the
    // circle instead of touching it.
    //
    // Built the way the acquisition leg steers, so the drawing cannot disagree
    // with the law: the offset from the bearing to the centre is asin(R/D) and
    // it is applied against the side, exactly as desiredHeading is formed.
    const double toCx = d.hacCentreX - d.vehicleX;
    const double toCy = d.hacCentreY - d.vehicleY;
    const double dist = std::sqrt(toCx * toCx + toCy * toCy);
    double entryX = rolloutX, entryY = rolloutY;
    if (dist > d.hacRadius) {
      const double offset = -d.hacSide * std::asin(d.hacRadius / dist);
      const double reach = std::sqrt(dist * dist - d.hacRadius * d.hacRadius);
      // x is along the runway and y to its right, so a positive angle turns
      // towards y: the same sense the bearings above are measured in.
      const double ca = std::cos(offset), sa = std::sin(offset);
      const double ux = (toCx * ca - toCy * sa) / dist;
      const double uy = (toCx * sa + toCy * ca) / dist;
      entryX = d.vehicleX + reach * ux;
      entryY = d.vehicleY + reach * uy;
      // Dashed while the S-turn is running, because then this is not the
      // path. The vehicle is banking away from the cone on purpose and will
      // rejoin the tangent somewhere else entirely; drawn solid, the page
      // claims a plan the guidance has no intention of flying yet.
      if (d.sTurning) {
        const int steps = 9;
        for (int i = 0; i < steps; i += 2) {
          const double f0 = static_cast<double>(i) / steps;
          const double f1 = static_cast<double>(i + 1) / steps;
          skp->Line(sx(d.vehicleY + (entryY - d.vehicleY) * f0),
                    sy(d.vehicleX + (entryX - d.vehicleX) * f0),
                    sx(d.vehicleY + (entryY - d.vehicleY) * f1),
                    sy(d.vehicleX + (entryX - d.vehicleX) * f1));
        }

        // And the turn itself, solid, because that IS the path.
        //
        // Announcing "S-TURN" in the title and dashing the run-in says the plan
        // is not being flown without saying what is. The vehicle is on a circle
        // of a known radius and will hold it until it reaches the extended
        // centreline, which is where the leg is bounded. So: the arc from here
        // to that crossing, then the reversal marked where it happens.
        if (d.sTurnRadius > 1.0 && d.sTurnSide != 0) {
          // Centre of the turn, ninety degrees off the nose on the inside.
          const double side = static_cast<double>(d.sTurnSide);
          const double cx = d.vehicleX + d.sTurnRadius * -std::sin(d.vehicleHeading) * side;
          const double cy = d.vehicleY + d.sTurnRadius * std::cos(d.vehicleHeading) * side;

          // Walk the arc forward until it crosses the centreline or a half turn
          // has been drawn, whichever comes first. A half turn is the most the
          // leg can ever be asked for: past that it is pointing backwards.
          const double start = std::atan2(d.vehicleY - cy, d.vehicleX - cx);
          const int arcSteps = 36;
          double px = d.vehicleX, py = d.vehicleY;
          bool crossed = false;
          for (int i = 1; i <= arcSteps && !crossed; ++i) {
            const double sweep = side * kPi * static_cast<double>(i) / arcSteps;
            const double a = start + sweep;
            const double qx = cx + d.sTurnRadius * std::cos(a);
            const double qy = cy + d.sTurnRadius * std::sin(a);
            // The bound: the S-turn may not cross to the far side of the
            // centreline, because a reversal there costs more than the energy
            // it was spending.
            if (qy * d.hacSide <= 0.0 && py * d.hacSide > 0.0) crossed = true;
            skp->Line(sx(py), sy(px), sx(qy), sy(qx));
            px = qx;
            py = qy;
          }
          // Where it turns back.
          skp->Ellipse(sx(py) - 3, sy(px) - 3, sx(py) + 3, sy(px) + 3);
        }
      } else {
        skp->Line(sx(d.vehicleY), sy(d.vehicleX), sx(entryY), sy(entryX));
      }
    }

    // Around the spiral, from where the vehicle joins it down to rollout. The
    // radius shrinks with the turn still to fly, so this is drawn on the same
    // RTURN = RF + R1 psi the guidance flies rather than on a fixed radius: at
    // psi = 0 it arrives at the rollout point on the centreline, which is the
    // only place the path is tangent to it.
    const int steps = 40;
    const double a0 = -d.hacSide * (0.5 * 3.14159265358979323846);
    int px = sx(entryY), py = sy(entryX);
    for (int i = steps; i >= 0; --i) {
      const double psi = d.turnAngle * i / steps;
      const double r = d.hacRolloutRadius + d.hacRadiusGain * psi;
      const double a = a0 + (d.hacSide > 0 ? -psi : psi);
      const double x = d.hacCentreX + r * std::cos(a);
      const double y = d.hacCentreY + r * std::sin(a);
      const int nx = sx(y), ny = sy(x);
      skp->Line(px, py, nx, ny);
      px = nx;
      py = ny;
    }
    skp->Line(sx(rolloutY), sy(rolloutX), sx(0.0), sy(0.0));
  }

  // The vehicle: a triangle pointing where it is actually heading, so the
  // difference between where it is going and where the path goes is visible
  // rather than inferred.
  {
    const int vx = sx(d.vehicleY), vy = sy(d.vehicleX);
    const double size = std::max(4.0, lineHeight_ * 0.45);

    // One forward vector, in screen coordinates, and one perpendicular to it.
    // Everything else is built from those two, which is the only way to be sure
    // the nose points where the vehicle is going.
    //
    // vehicleHeading is measured from the landing direction, and the landing
    // direction is +x in the runway frame, which this view draws upwards. So a
    // vehicle on runway heading has forward = (0, -1) on screen: straight up.
    const double h = d.vehicleHeading;
    const double fx = std::sin(h), fy = -std::cos(h);
    const double pxv = -fy, pyv = fx;  // f rotated right, screen y being down

    const int tipX = vx + static_cast<int>(1.8 * size * fx);
    const int tipY = vy + static_cast<int>(1.8 * size * fy);
    const int leftX = vx + static_cast<int>(size * (-0.8 * fx - 0.7 * pxv));
    const int leftY = vy + static_cast<int>(size * (-0.8 * fy - 0.7 * pyv));
    const int rightX = vx + static_cast<int>(size * (-0.8 * fx + 0.7 * pxv));
    const int rightY = vy + static_cast<int>(size * (-0.8 * fy + 0.7 * pyv));

    skp->SetPen(GetDefaultPen(3));
    skp->Line(tipX, tipY, leftX, leftY);
    skp->Line(leftX, leftY, rightX, rightY);
    skp->Line(rightX, rightY, tipX, tipY);
  }

  // Scale and the two numbers that say whether the picture is the plan or a
  // departure from it.
  skp->SetTextColor(GetDefaultColour(2, 1));
  std::snprintf(text, sizeof(text), "%.0f km across", spanY / 1000.0);
  skp->Text(left, static_cast<int>(H) - lineHeight_, text, static_cast<int>(strlen(text)));

  std::snprintf(text, sizeof(text), "TURN %.0f  PATH %.1f km", d.turnAngle * kRadToDeg,
                d.predictedRange / 1000.0);
  skp->Text(left, static_cast<int>(H) - lineHeight_ * 2, text, static_cast<int>(strlen(text)));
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

  if (page_ == Page::Site) {
    drawSitePage(skp);
    return true;
  }

  if (page_ == Page::Plan) {
    drawPlanView(skp);
  } else if (page_ == Page::Route) {
    drawRoutePage(skp);
    return true;
  }

  int line = 2;
  drawStatusBlock(skp, line);
  drawDragProfile(skp, (line + 1) * lineHeight_, ctx.autopilot.guidanceStrategy(),
                  ctx.autopilot.planet().meanRadius + ctx.state.altitude);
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

void ReentryMFD::drawRoutePage(oapi::Sketchpad *skp) {
  deorb::adapter::VesselContext &ctx = deorb::adapter::System::instance().context(pV);
  const deorb::plan::FlightPlan &plan = ctx.autopilot.flightPlan();

  const int left = charWidth_;
  const int right = static_cast<int>(W) - charWidth_;
  const int top = lineHeight_ * 2;
  const int bottom = static_cast<int>(H) - lineHeight_ * 2;
  skp->SetTextColor(GetDefaultColour(1));
  skp->Text(left, lineHeight_ / 2, "ROUTE", 5);

  if (plan.boundaries.size() < 2) {
    skp->Text(left, top + lineHeight_, "no flight plan yet", 18);
    skp->Text(left, top + lineHeight_ * 2, "engage to build one", 19);
    return;
  }

  // Everything drawn in an equirectangular frame around the route. Longitudes
  // are unwrapped against the first boundary so a route across the date line
  // stays one line.
  const double lat0 = plan.boundaries.front().lat;
  const double lon0 = plan.boundaries.front().lon;
  const double cosLat = std::max(std::cos(lat0), 0.2);
  const auto unwrap = [&](double lon) {
    while (lon - lon0 > kPi) lon -= 2.0 * kPi;
    while (lon0 - lon > kPi) lon += 2.0 * kPi;
    return lon;
  };

  double minX = 1e9, maxX = -1e9, minY = 1e9, maxY = -1e9;
  const auto take = [&](double lat, double lon) {
    const double x = unwrap(lon) * cosLat;
    minX = std::min(minX, x);
    maxX = std::max(maxX, x);
    minY = std::min(minY, lat);
    maxY = std::max(maxY, lat);
  };
  for (const deorb::plan::BoundaryState &b : plan.boundaries) take(b.lat, b.lon);
  take(ctx.state.lat, ctx.state.lon);
  if (plan.aim.valid) take(plan.aim.lat, plan.aim.lon);

  const double spanX = std::max(maxX - minX, 1e-4);
  const double spanY = std::max(maxY - minY, 1e-4);
  const double scale = std::min((right - left) / spanX, (bottom - top) / spanY) * 0.9;
  const double midX = 0.5 * (minX + maxX);
  const double midY = 0.5 * (minY + maxY);
  const auto px = [&](double lat, double lon) {
    return static_cast<int>((left + right) / 2 + (unwrap(lon) * cosLat - midX) * scale);
  };
  const auto py = [&](double lat) {
    return static_cast<int>((top + bottom) / 2 - (lat - midY) * scale);
  };

  // The route: boundary positions joined along great circles, eight samples a
  // leg, which at this screen size is indistinguishable from the true arc.
  skp->SetPen(GetDefaultPen(2));
  for (std::size_t i = 0; i + 1 < plan.boundaries.size(); ++i) {
    const deorb::plan::BoundaryState &a = plan.boundaries[i];
    const deorb::plan::BoundaryState &b = plan.boundaries[i + 1];
    double prevLat = a.lat, prevLon = a.lon;
    for (int k = 1; k <= 8; ++k) {
      const double f = static_cast<double>(k) / 8.0;
      // Spherical interpolation through unit vectors.
      const double ax = std::cos(a.lat) * std::cos(a.lon);
      const double ay = std::cos(a.lat) * std::sin(a.lon);
      const double az = std::sin(a.lat);
      const double bx = std::cos(b.lat) * std::cos(b.lon);
      const double by = std::cos(b.lat) * std::sin(b.lon);
      const double bz = std::sin(b.lat);
      const double dot = std::clamp(ax * bx + ay * by + az * bz, -1.0, 1.0);
      const double ang = std::acos(dot);
      double vx, vy, vz;
      if (ang < 1e-9) {
        vx = bx; vy = by; vz = bz;
      } else {
        const double s0 = std::sin((1.0 - f) * ang) / std::sin(ang);
        const double s1 = std::sin(f * ang) / std::sin(ang);
        vx = s0 * ax + s1 * bx;
        vy = s0 * ay + s1 * by;
        vz = s0 * az + s1 * bz;
      }
      const double lat = std::asin(vz / std::sqrt(vx * vx + vy * vy + vz * vz));
      const double lon = std::atan2(vy, vx);
      skp->Line(px(prevLat, prevLon), py(prevLat), px(lat, lon), py(lat));
      prevLat = lat;
      prevLon = lon;
    }
  }

  // Boundary marks.
  for (const deorb::plan::BoundaryState &b : plan.boundaries) {
    const int x = px(b.lat, b.lon);
    const int y = py(b.lat);
    skp->Rectangle(x - 2, y - 2, x + 2, y + 2);
  }

  // The aim, and the corridor either side of it.
  //
  // The aim is the whole reason the rest of this page has a shape: it is where
  // the entry has to end, and everything above it on the map is the line to it.
  // The two dashes are the corridor edges the lateral law reverses at, drawn at
  // the aim and square to the line, so a glance says how much of the width the
  // vehicle is using.
  if (plan.aim.valid) {
    const int ax = px(plan.aim.lat, plan.aim.lon);
    const int ay = py(plan.aim.lat);
    skp->Ellipse(ax - 4, ay - 4, ax + 4, ay + 4);
    skp->Text(ax + 6, ay - lineHeight_, "AIM", 3);

    const double corridor = ctx.autopilot.profile().guidance.lateralCorridor;
    if (corridor > 0.0) {
      // Across the line, in the same equirectangular units the map is drawn in.
      const double across = plan.aim.heading + 0.5 * kPi;
      double eLat = 0.0, eLon = 0.0;
      deorb::nav::destination(plan.aim.lat, plan.aim.lon, across, corridor,
                              ctx.autopilot.planet().meanRadius, eLat, eLon);
      const int ex = px(eLat, eLon) - ax;
      const int ey = py(eLat) - ay;
      skp->Line(ax + ex, ay + ey, ax + ex / 2, ay + ey / 2);
      skp->Line(ax - ex, ay - ey, ax - ex / 2, ay - ey / 2);
    }
  }

  // The runway: the plan's last boundary sits on it.
  {
    const deorb::plan::BoundaryState &end = plan.boundaries.back();
    const int x = px(end.lat, end.lon);
    const int y = py(end.lat);
    skp->Line(x - 5, y, x + 5, y);
    skp->Line(x, y - 5, x, y + 5);
    skp->Text(x + 6, y - lineHeight_ / 2, "RWY", 3);
  }

  // The vehicle, with its heading.
  {
    const int x = px(ctx.state.lat, ctx.state.lon);
    const int y = py(ctx.state.lat);
    skp->Ellipse(x - 3, y - 3, x + 3, y + 3);
    const double h = ctx.state.heading;
    const int hx = x + static_cast<int>(12.0 * std::sin(h));
    const int hy = y - static_cast<int>(12.0 * std::cos(h));
    skp->Line(x, y, hx, hy);
  }

  // The numbers a route page owes: how far and how far off.
  char text[64];
  std::snprintf(text, sizeof(text), "range %.0f km", ctx.autopilot.navSolution().rangeToGo / 1000.0);
  skp->Text(left, bottom + lineHeight_ / 4, text, static_cast<int>(std::strlen(text)));
  const deorb::guidance::Diagnostics *gd =
      ctx.autopilot.guidanceStrategy() ? &ctx.autopilot.guidanceStrategy()->diagnostics() : nullptr;
  if (gd && gd->aimCorridor > 0.0) {
    // Across the LINE, not across the runway centreline. They are different
    // questions and only this one is the thing the lateral law is holding.
    std::snprintf(text, sizeof(text), "line %+.0f/%.0f km", gd->aimCrossTrack / 1000.0,
                  gd->aimCorridor / 1000.0);
  } else {
    std::snprintf(text, sizeof(text), "cross %.0f km",
                  ctx.autopilot.navSolution().crossrange / 1000.0);
  }
  skp->Text(left + (right - left) / 2, bottom + lineHeight_ / 4, text,
            static_cast<int>(std::strlen(text)));

  // Where the vehicle stands against the capture zone, right now. IN or OUT and
  // the window it is being judged against, because a bare verdict cannot be
  // argued with.
  if (ctx.autopilot.zoneWindow().open()) {
    std::snprintf(text, sizeof(text), "zone %s %.0f-%.0f km",
                  ctx.autopilot.inCaptureZone() ? "IN " : "OUT",
                  ctx.autopilot.zoneWindow().heightLow / 1000.0,
                  ctx.autopilot.zoneWindow().heightHigh / 1000.0);
  } else {
    std::snprintf(text, sizeof(text), "zone SHUT");
  }
  skp->Text(left, bottom + lineHeight_ + lineHeight_ / 4, text,
            static_cast<int>(std::strlen(text)));
}

void ReentryMFD::ReadStatus(FILEHANDLE scn) {
  // Read before anything is flown, so the site the scenario names is in place
  // by the time the autopilot is engaged - by hand or by DEORB_AUTOENGAGE.
  //
  // oapiReadScenario_nextline hands back each line of this mode's block until
  // the block ends. Lines this mode does not recognise are ignored rather than
  // rejected, because a scenario written for a later version has to load in an
  // earlier one.
  std::string site;
  int runway = 0;

  char *line = nullptr;
  while (oapiReadScenario_nextline(scn, line)) {
    if (!line) continue;
    std::string text(line);
    const std::size_t first = text.find_first_not_of(" \t");
    if (first == std::string::npos) continue;
    text = text.substr(first);

    if (text.rfind("TARGET", 0) == 0) {
      std::string value = text.substr(6);
      const std::size_t start = value.find_first_not_of(" \t");
      if (start != std::string::npos) {
        value = value.substr(start);
        const std::size_t end = value.find_last_not_of(" \t\r\n");
        site = end == std::string::npos ? value : value.substr(0, end + 1);
      }
    } else if (text.rfind("RUNWAY", 0) == 0) {
      runway = std::atoi(text.c_str() + 6);
    }
  }

  if (!site.empty()) {
    deorb::adapter::System &system = deorb::adapter::System::instance();
    system.requestSite(system.context(pV), site, runway);
  }
}

void ReentryMFD::WriteStatus(FILEHANDLE scn) const {
  // Written so that a scenario saved from a running session keeps its target,
  // and so that a scenario edited by hand has an example of the syntax in every
  // file this add-on has ever saved.
  const deorb::adapter::VesselContext &ctx =
      deorb::adapter::System::instance().context(pV);
  if (ctx.targetName.empty()) return;
  oapiWriteScenario_string(scn, const_cast<char *>("TARGET"),
                           const_cast<char *>(ctx.targetName.c_str()));
  if (ctx.siteChoice.runway != 0) {
    oapiWriteScenario_int(scn, const_cast<char *>("RUNWAY"), ctx.siteChoice.runway);
  }
}
