#include "deorb/adapter/System.h"

#include <windows.h>

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <cstdlib>
#include <memory>

#include "Orbitersdk.h"
#include "deorb/adapter/Install.h"
#include "deorb/adapter/OrbiterAdapter.h"
#include "deorb/core/guidance/DragProfileGuidance.h"
#include "deorb/core/terminal/TaemTerminal.h"

namespace deorb {
namespace adapter {

namespace {

// The default landing site for version one. The scope is one site, selectable
// but not required to be configured, and this is the one the shipped scenario
// aims at. A base of this name that the planet does not have falls back to the
// nearest, which is what an unfamiliar planet would want anyway.
const char *const kDefaultSite = "Cape Canaveral";

// Unattended runs, and the time acceleration they need to finish.
//
// A deorbit from 400 km is about fifty minutes of simulated time. At real time
// a batch run of a dozen dispersion cases is half a day, which is another way of
// saying the harness does not exist. DEORB_TIMEWARP names the largest
// acceleration an unattended run may use; unset, nothing here does anything.
//
// This schedules the INTEGRATION STEP and derives the acceleration from it,
// which is the opposite of what it used to do, and the reason is measured.
//
// Orbiter's step is the frame time multiplied by the acceleration, so the
// acceleration on its own says nothing about accuracy: it is one half of a
// product whose other half is the frame rate, and the frame rate changes by an
// order of magnitude between a rendered session and a console one. The old
// table capped the upper entry at ten because the pilot had flown it by hand at
// ten and the flight was good. That reasoning was wrong in a way that cost the
// batch harness its whole purpose - the pilot's ten was good at sixty frames,
// where it is a 0.167 s step, and the same ten headless at two and a half
// thousand frames is a 0.004 s step. The number that was carried over was the
// one that does not transfer.
//
// Measured 2026-08-29, console mode, entry from 90 km flown to TAEM:
//
//   above 20 km   acceleration 100, step 0.038 s, 2576 s of flight in 26 s
//   below 20 km   acceleration 1 by the old rule, step 0.0001 s, 171 s in 171 s
//
// So the terminal phase spent 171 of the run's 200 seconds producing a step ten
// thousand times finer than anything the guidance needs, purely because the old
// table named an acceleration instead of a step. Orbiter reaches ten thousand
// frames a second down there; at acceleration 100 the step would still be
// 0.01 s.
//
// What remains a physical judgement, and stays:
//
//   the burn      none. Thrust integrated over a coarse step puts the vehicle on
//                 a different orbit from the one the solver planned, and the
//                 burn is the one place in the flight where that is not
//                 recoverable.
//   on the ground none. Rollout is a contact problem and the step that suits
//                 free flight does not suit it.
//
// Everything else is the step, and the step alone.
//
// DEORB_TIMESTEP names it, in seconds, defaulting to a value finer than any
// time constant this guidance regulates: the flare is decided in the last thirty
// metres at about 50 m/s, so 0.02 s is thirty samples across it.
// The time acceleration, as a table of phases.
//
// Rewritten to the project owner's specification on 2026-09-01, replacing a
// schedule that had grown sink-rate gates, two interacting ceilings, a slew
// term and a frame-rate estimate that between them delivered a 5.4 second step
// on final approach. The owner's judgement, and it is right: simpler is more
// reliable.
//
// The table is stated as multipliers WITH RENDERING - what the flight would
// look like at sixty frames a second - and turned into a target integration
// step, because a multiplier does not transfer between rendered and headless
// at all. Ten times rendered is 0.167 s a step; ten times headless at three
// thousand frames is 0.003 s and means nothing.
//
//     pointing retrograde        x1     until the error is small and has
//                                       STAYED small for ten seconds
//     waiting for ignition       x10    and x1 for the last minute
//     burning                    x1
//     pointing to entry attitude x1     same settling rule
//     coasting down to 90 km     x100
//     below 90 km to wheel stop  x10
//
// The acceleration that produces a target step is target divided by how long a
// frame actually takes, so the caller passes the measured frame rate and the
// answer follows. Nothing else is consulted.
// The module's own diagnostic file, and the reason it exists is a dead vehicle.
//
// oapiWriteLog costs about 11.7 ms on this install - measured over 825 calls -
// and OrbiterAPI.h says in as many words not to write to the log continuously
// from inside the simulation loop. At an acceleration of five hundred, one call
// is a simulated step of five and a half seconds. Measured on the Habana
// deorbit of 2026-09-01: on final approach at 320 m and Mach 0.52 a single
// frame delivered 5.402 s while the wall clock advanced eleven milliseconds -
// one log line - and the vehicle came out of that step at 91 m with minus
// seventy-two degrees of angle of attack. The line that did it was the time
// acceleration line, which is written BEFORE the change and so is charged at
// the old, high acceleration.
//
// This writes to its own file with fopen and no per-line flush, the pattern
// FlightRecorder already uses to write a hundred columns ten times a second
// without ever appearing in the frame budget. Orbiter.log keeps what has to
// survive a crash: module load, configuration and failures.
std::FILE *diagFile() {
  static std::FILE *file = nullptr;
  static bool tried = false;
  if (!tried) {
    tried = true;
    // From the Orbiter root like every other file this module writes, not
    // from whatever the working directory happens to be.
    file = std::fopen((orbiterRoot() + "\\DeorbMFD.log").c_str(), "w");
    if (file) {
      oapiWriteLog(const_cast<char *>(
          "DeorbMFD: in-flight diagnostics are written to DeorbMFD.log, not here"));
    } else {
      // Named loudly, because this failure cost a whole flight's diagnostics:
      // a broken escape in the path literal sent the file to C:'s root, the
      // open failed, `tried` latched, and every diagLog for 76000 seconds went
      // silently nowhere. A file that cannot be opened must say so once.
      oapiWriteLog(const_cast<char *>(
          "DeorbMFD: FAILED to open DeorbMFD.log - in-flight diagnostics are LOST"));
    }
  }
  return file;
}

void diagLog(const char *format, ...) {
  std::FILE *file = diagFile();
  if (!file) return;
  va_list args;
  va_start(args, format);
  std::vfprintf(file, format, args);
  va_end(args);
  std::fputc(0x0A, file);
  // Flushed, because the harness kills Orbiter with taskkill /F and an
  // unflushed buffer is simply lost - the first version of this file came back
  // zero bytes long. These lines are events rather than telemetry, a few tens
  // per flight, so a flush each is a write of a hundred bytes and nothing like
  // the 11.7 ms an oapiWriteLog costs.
  std::fflush(file);
}

double wallSeconds() {
  LARGE_INTEGER f, t;
  if (!QueryPerformanceFrequency(&f) || !QueryPerformanceCounter(&t)) return 0.0;
  return f.QuadPart > 0 ? static_cast<double>(t.QuadPart) / static_cast<double>(f.QuadPart)
                        : 0.0;
}

double batchTimeWarp(bool headless, const VehicleState &state, const Command &command,
                     double heightAboveRunway, double burnCountdown, bool burnAhead,
                     double framesPerSecond, double pointingError) {
  if (!headless) return 0.0;
  const char *requested = std::getenv("DEORB_TIMEWARP");
  if (!requested || requested[0] == '\0' || requested[0] == '0') return 0.0;
  const double ceiling = std::atof(requested);
  if (!(ceiling > 1.0)) return 0.0;

  // The three steps the table is written in, at sixty frames a second.
  constexpr double kStepX1 = 1.0 / 60.0;     // 0.0167 s
  constexpr double kStepX10 = 10.0 / 60.0;   // 0.167 s
  constexpr double kStepX100 = 100.0 / 60.0; // 1.67 s

  // Where the coast stops being a coast. The owner's number.
  constexpr double kAtmosphere = 90000.0;

  // Out of acceleration this long before ignition, so the burn is entered at a
  // step the attitude loop can settle at rather than arriving mid-slew.
  constexpr double kQuietBeforeBurn = 60.0;  // [s]

  // How small a pointing error counts as settled, and how long it has to stay
  // there. Ten seconds is the owner's number and the point of it is that an
  // error passing THROUGH the band on its way somewhere else does not count.
  constexpr double kSettledError = 2.0 * 3.14159265358979323846 / 180.0;
  constexpr double kSettledFor = 10.0;  // [s]

  // The settling timer. Static because it is a property of the flight and not
  // of the call, and there is one vehicle being flown.
  static double settledSince = -1.0;
  const double now = wallSeconds();
  if (pointingError > 0.0 && pointingError < kSettledError) {
    if (settledSince < 0.0) settledSince = now;
  } else {
    settledSince = -1.0;
  }
  const bool settled = settledSince >= 0.0 && now - settledSince >= kSettledFor;

  double target = 0.0;
  if (state.onGround || heightAboveRunway < 100.0) {
    target = kStepX1;
  } else if (command.throttle > 0.0) {
    // Burning.
    target = kStepX1;
  } else if (burnAhead && burnCountdown < kQuietBeforeBurn) {
    target = kStepX1;
  } else if (burnAhead && !settled) {
    // Still swinging onto retrograde. Nothing may be accelerated through a
    // slew: the attitude is what the burn is aimed with.
    target = kStepX1;
  } else if (burnAhead) {
    // Pointed and waiting for the moment.
    target = kStepX10;
  } else if (heightAboveRunway > kAtmosphere) {
    // Above the atmosphere with the burn behind. Either still settling onto the
    // entry attitude, or coasting down.
    target = settled ? kStepX100 : kStepX1;
  } else {
    // In the air, being flown, down to the ground.
    target = kStepX10;
  }

  if (!(framesPerSecond > 0.0)) return 1.0;

  // The acceleration that makes a frame last the target step. Snapped down to
  // one of Orbiter's own stops so the number in the log is the number a pilot
  // would recognise, and never above what the caller allowed.
  // THE MULTIPLIER MATTERS TOO, not only the step, and that had to be measured.
  //
  // The table is written in multipliers and this code turned it into a step and
  // then let the acceleration go wherever the frame rate allowed. Measured on
  // the Terminal area case of 2026-09-01: at 22 km the schedule chose ONE
  // THOUSAND because a headless frame is a tenth of a millisecond, the
  // delivered step was 0.136 s - exactly the 0.167 the table asks for - and the
  // vehicle was destroyed anyway. The next line of the log reads height
  // 91683236910 m. Orbiter does not integrate the same way at that compression
  // and a fine step does not save it.
  //
  // So the acceleration is capped at the largest multiplier the owner's table
  // asks for anywhere. Nothing in the flight needs more than a hundred, and
  // beyond it the simulator stops being the thing being tested.
  constexpr double kMultiplierCap = 100.0;
  const double want = std::min(target * framesPerSecond, kMultiplierCap);
  const double stops[] = {1.0, 2.0, 5.0, 10.0, 20.0, 50.0, 100.0};
  double chosen = 1.0;
  for (double stop : stops) {
    if (stop <= want + 1e-9 && stop <= ceiling + 1e-9) chosen = stop;
  }
  return chosen;
}


}  // namespace

namespace {

// The site a scenario names, read from the scenario FILE.
//
// There is no SDK call that hands a plugin the running scenario - OrbiterAPI.h
// has oapiReadScenario_nextline and nothing that says which file to read it
// from - and MFD2::ReadStatus, which does get one, is only called when the mode
// is instantiated. A console session displays no MFD at all, so in the one mode
// that most needs a scenario to name its own target, that route never fires.
//
// The command line is the remaining honest source, and it is the one a batch
// run uses anyway. Verified 2026-08-29: Orbiter_ng.exe spawns
// "Modules\Server\Orbiter.exe -s \"DeorbMFD\Touchdown trial, twenty metres
// out\"", so the child does receive it.
//
// Returns false when there is no -s at all, which is the launchpad case; there
// the MFD is on screen and ReadStatus covers it.
bool scenarioSiteFromCommandLine(std::string &site, int &runway, std::string &scenario) {
  site.clear();
  runway = 0;
  scenario.clear();

  const char *raw = GetCommandLineA();
  if (!raw) return false;
  const std::string cmd(raw);

  // -s, then the name, quoted if it has spaces and it always does.
  const std::size_t flag = cmd.find("-s ");
  if (flag == std::string::npos) return false;
  std::size_t i = cmd.find_first_not_of(' ', flag + 3);
  if (i == std::string::npos) return false;
  if (cmd[i] == '"') {
    const std::size_t end = cmd.find('"', i + 1);
    if (end == std::string::npos) return false;
    scenario = cmd.substr(i + 1, end - i - 1);
  } else {
    scenario = cmd.substr(i);
  }
  if (scenario.empty()) return false;

  const std::string path = orbiterRoot() + "\\Scenarios\\" + scenario + ".scn";
  std::ifstream in(path);
  if (!in) {
    oapiWriteLogV("DeorbMFD: cannot read the scenario at %s", path.c_str());
    return false;
  }

  // Only inside this mode's own MFD block. A scenario carries a TARGET in its
  // camera block too, and taking that one would aim the vehicle at itself.
  bool inBlock = false;
  bool ourMode = false;
  std::string line;
  while (std::getline(in, line)) {
    const std::size_t first = line.find_first_not_of(" \t");
    if (first == std::string::npos) continue;
    std::string text = line.substr(first);
    const std::size_t last = text.find_last_not_of(" \t\r\n");
    if (last != std::string::npos) text = text.substr(0, last + 1);

    if (text.rfind("BEGIN_MFD", 0) == 0) { inBlock = true; ourMode = false; continue; }
    if (text.rfind("END_MFD", 0) == 0) { inBlock = false; ourMode = false; continue; }
    if (!inBlock) continue;

    if (text.rfind("MODE", 0) == 0 && text.find("Reentry AP") != std::string::npos) {
      ourMode = true;
    } else if (ourMode && text.rfind("TARGET", 0) == 0) {
      std::string value = text.substr(6);
      const std::size_t start = value.find_first_not_of(" \t");
      if (start != std::string::npos) site = value.substr(start);
    } else if (ourMode && text.rfind("RUNWAY", 0) == 0) {
      runway = std::atoi(text.c_str() + 6);
    }
  }
  return !site.empty();
}

}  // namespace

namespace {

// Wall clock seconds. The schedule's own timers have to run on this and not on
// simulation time, because simulation time is the thing being accelerated: a
// dwell of two SIMULATED seconds is four milliseconds of real time at an
// acceleration of five hundred, which is no dwell at all. That was the second
// version of this oscillation and it looked exactly like the first.

}  // namespace

System &System::instance() {
  static System system;
  return system;
}

VesselContext &System::context(VESSEL *vessel) {
  auto it = contexts_.find(vessel);
  if (it != contexts_.end()) return it->second;

  VesselContext &ctx = contexts_[vessel];
  ctx.vessel = vessel;

  const char *className = vessel->GetClassName();
  ctx.vesselClass = className ? className : "";

  // The strategies. The autopilot deliberately does not create its own, so that
  // the core can be flown against a stub in the harness, but that means the
  // plugin has to install them and this is the only place that can.
  ctx.autopilot.setGuidance(std::make_unique<guidance::DragProfileGuidance>());
  ctx.autopilot.setTerminal(std::make_unique<terminal::TaemTerminal>());

  VehicleProfile profile;
  if (loadProfileForClass(ctx.vesselClass, profile, ctx.profileError)) {
    ctx.autopilot.setProfile(profile);
    oapiWriteLogV("DeorbMFD: loaded profile for vessel class %s", ctx.vesselClass.c_str());
  } else {
    oapiWriteLogV("DeorbMFD: %s", ctx.profileError.c_str());
  }

  // The landing site choice, read once. Absent means the autopilot decides.
  // The scenario first, before site.json is even opened.
  {
    std::string scenarioSite, scenarioName;
    int scenarioRunway = 0;
    if (scenarioSiteFromCommandLine(scenarioSite, scenarioRunway, scenarioName)) {
      oapiWriteLogV("DeorbMFD: scenario '%s' names site '%s'", scenarioName.c_str(),
                    scenarioSite.c_str());
      ctx.siteChoice.site = scenarioSite;
      ctx.siteChoice.runway = scenarioRunway;
      ctx.siteChoice.loaded = true;
      ctx.siteFromScenario = true;
    }
  }

  if (ctx.siteFromScenario) {
    oapiWriteLogV("DeorbMFD: site.json not read, the scenario already named '%s'",
                  ctx.siteChoice.site.c_str());
  } else if (loadSiteChoice(ctx.siteChoice, ctx.siteChoiceError)) {
    oapiWriteLogV("DeorbMFD: site.json asks for site '%s', runway %s",
                  ctx.siteChoice.site.empty() ? "(nearest)" : ctx.siteChoice.site.c_str(),
                  ctx.siteChoice.runway == 0 ? "(autopilot chooses)"
                                             : std::to_string(ctx.siteChoice.runway).c_str());
  } else if (!ctx.siteChoiceError.empty()) {
    oapiWriteLogV("DeorbMFD: %s - flying the default site instead",
                  ctx.siteChoiceError.c_str());
  }

  ctx.aeroCheck.start(ctx.vesselClass);
  refreshEnvironment(ctx);
  return ctx;
}

// Builds the list of landable bases and picks the one the choice asks for.
//
// The list is the whole planet's, ordered by distance. Which one is SELECTED is
// then a separate question with a defined answer for every case: the site named
// in site.json if it matches one, otherwise the shipped default if that matches,
// otherwise the nearest. An unknown name degrades to something flyable rather
// than to nothing, and the log says which happened.
void System::refreshSites(VesselContext &ctx) {
  double lon = 0.0, lat = 0.0, radius = 0.0;
  if (!ctx.vessel || ctx.vessel->GetEquPos(lon, lat, radius) == nullptr) return;

  std::string error;
  if (!listLandingSites(ctx.referenceBody, lat, lon, ctx.sites, error)) {
    ctx.siteError = error;
    ctx.runways.clear();
    return;
  }
  ctx.siteError.clear();

  const std::string wanted =
      ctx.siteChoice.site.empty() ? std::string(kDefaultSite) : ctx.siteChoice.site;

  ctx.siteIndex = 0;
  for (std::size_t i = 0; i < ctx.sites.size(); ++i) {
    if (ctx.sites[i].name.find(wanted) != std::string::npos) {
      ctx.siteIndex = static_cast<int>(i);
      break;
    }
  }

  ctx.runways = ctx.sites[ctx.siteIndex].runways;
  ctx.targetName = ctx.sites[ctx.siteIndex].name;
  ctx.runwayIndex = 0;
  ctx.runwayEnd = 0;

  oapiWriteLogV("DeorbMFD: %d landable base%s on this planet, nearest %s at %.0f km; "
                "flying to %s",
                static_cast<int>(ctx.sites.size()), ctx.sites.size() == 1 ? "" : "s",
                ctx.sites.front().name.c_str(), ctx.sites.front().range / 1000.0,
                ctx.targetName.c_str());
}

// Moves to another base. The runway resets, because a runway number belongs to
// the field it is at and carrying it across would silently land the vehicle on
// a strip nobody chose.
void System::requestSite(VesselContext &ctx, const std::string &site, int runway) {
  if (site.empty()) {
    ctx.siteFromScenario = false;
    return;
  }
  ctx.siteChoice.site = site;
  ctx.siteChoice.runway = runway;
  ctx.siteChoice.loaded = true;
  ctx.siteFromScenario = true;
  oapiWriteLogV("DeorbMFD: the scenario asks for site '%s', runway %s - this "
                "outranks site.json",
                site.c_str(),
                runway == 0 ? "(autopilot chooses)" : std::to_string(runway).c_str());
  refreshSites(ctx);
  selectRequestedRunway(ctx);

  // AND HAND IT TO THE AUTOPILOT, which is the whole point and was missing.
  //
  // refreshSites builds the list and names the site, selectRequestedRunway
  // honours a designator - neither of them tells the autopilot anything.
  // applyRunway is the only place setTarget is called, and without it the
  // scenario's site changed the name on the MFD while the vehicle went on
  // flying to whatever site.json had already applied at startup.
  //
  // Measured in Orbiter.log on 2026-09-01, loading a scenario that asks for
  // Cape Canaveral: "flying to Cape Canaveral" at 13.287, and at 18.420 the
  // deorbit solver was handed --target 22.9787 -82.4275, which is Habana.
  applyRunway(ctx);
}

void System::cycleSite(VesselContext &ctx, int direction) {
  if (ctx.sites.empty() || direction == 0) return;
  const int n = static_cast<int>(ctx.sites.size());
  ctx.siteIndex = ((ctx.siteIndex + (direction > 0 ? 1 : -1)) % n + n) % n;

  ctx.runways = ctx.sites[ctx.siteIndex].runways;
  ctx.targetName = ctx.sites[ctx.siteIndex].name;
  ctx.runwayIndex = 0;
  ctx.runwayEnd = 0;
  ctx.runwayPinned = true;   // a hand made choice is a choice
  applyRunway(ctx);
}

// Moves through every END of every runway the current base has, which is what a
// pilot is actually choosing between: 33 and 15 are two different approaches to
// one strip and neither is a substitute for the other.
void System::cycleRunway(VesselContext &ctx, int direction) {
  if (ctx.runways.empty() || direction == 0) return;
  const int ends = static_cast<int>(ctx.runways.size()) * 2;
  int at = ctx.runwayIndex * 2 + (ctx.runwayEnd != 0 ? 1 : 0);
  at = ((at + (direction > 0 ? 1 : -1)) % ends + ends) % ends;
  ctx.runwayIndex = at / 2;
  ctx.runwayEnd = at % 2;
  ctx.runwayPinned = true;
  applyRunway(ctx);
}

// Writes the current selection to site.json, so it survives the session.
bool System::saveChoice(VesselContext &ctx, std::string &error) {
  ctx.siteChoice.site = ctx.targetName;
  ctx.siteChoice.runway =
      ctx.runways.empty() ? 0 : ctx.runways[ctx.runwayIndex].designator(ctx.runwayEnd);
  ctx.siteChoice.loaded = true;
  return saveSiteChoice(ctx.siteChoice, error);
}

// Gives the choice back to the autopilot: no site, no runway, decide for me.
// The file is written rather than deleted, so the state is explicit and a pilot
// who looks at it later sees a statement instead of an absence.
void System::clearChoice(VesselContext &ctx) {
  ctx.siteChoice = nav::SiteChoice{};
  ctx.siteChoice.loaded = true;
  ctx.runwayPinned = false;
  std::string error;
  saveSiteChoice(ctx.siteChoice, error);
  refreshSites(ctx);
  applyRunway(ctx);
}

// Honours a runway designator from site.json, if there is one.
//
// A designator names an END - 33 and 15 are the two ends of one strip and they
// face opposite ways - so this searches both ends of every runway the base has.
// Not finding it is not fatal: the log says so and the autopilot chooses, which
// is better than refusing to land because a number was mistyped.
void System::selectRequestedRunway(VesselContext &ctx) {
  ctx.runwayPinned = false;
  if (ctx.siteChoice.runway == 0 || ctx.runways.empty()) return;

  for (std::size_t i = 0; i < ctx.runways.size(); ++i) {
    for (int end = 0; end < 2; ++end) {
      if (ctx.runways[i].designator(end) != ctx.siteChoice.runway) continue;
      ctx.runwayIndex = static_cast<int>(i);
      ctx.runwayEnd = end;
      ctx.runwayPinned = true;
      return;
    }
  }

  oapiWriteLogV("DeorbMFD: site.json asks for runway %d and %s has none. "
                "The autopilot will choose.",
                ctx.siteChoice.runway, ctx.targetName.c_str());
}

void System::applyRunway(VesselContext &ctx) {
  if (ctx.runways.empty()) return;
  ctx.runwayIndex = std::max(0, std::min(ctx.runwayIndex,
                                         static_cast<int>(ctx.runways.size()) - 1));
  ctx.runwayEnd = ctx.runwayEnd != 0 ? 1 : 0;

  const nav::Runway &runway = ctx.runways[ctx.runwayIndex];
  const int designator = runway.designator(ctx.runwayEnd);
  const Target target = runway.target(ctx.runwayEnd);
  if (!target.valid) return;
  ctx.autopilot.setTarget(target);

  // Both ends, so the autopilot can choose between the four approaches rather
  // than fly the one this function happened to nominate. The nominated end
  // stays the initial target and remains what the entry aims at.
  //
  // The runway ALWAYS goes over. A named designator pins the END inside the
  // selection rather than replacing the selection.
  //
  // This used to withhold the runway entirely when the end was pinned, and the
  // comment claimed the side of the cone was still chosen. It was not: without
  // a runway the selector has nothing to select among, and hac_side, rwy_end
  // and appr_cost read zero for the whole of the Habana deorbit of 2026-08-28.
  // Four candidate approaches became one, the shortest of them, and the vehicle
  // arrived with 29.4 km of surplus energy height it had no path left to spend.
  // It overflew the threshold and hit the ground 10 km short.
  //
  // The side is worth tens of kilometres of path and it is the terminal phase's
  // only real lever against a surplus. A pilot who writes "33" has chosen a
  // direction, not a trajectory.
  ctx.autopilot.setRunway(runway, ctx.runwayPinned ? ctx.runwayEnd : -1);

  oapiWriteLogV("DeorbMFD: landing site %s runway %02d%s, heading %.1f deg, "
                // The WIDTH so that something downstream can say whether a
                // touchdown was on the strip. The harness used to call any
                // flight that reached rollout a landing, and reported a vehicle
                // that met the ground 52 km short and 51 km to the side as
                // "landed", which is the instrument flattering the machine.
                "length %.0f m, width %.0f m",
                ctx.targetName.c_str(), designator,
                ctx.runwayPinned ? " (end preferred, side chosen)"
                                 : " (autopilot chooses end and side)",
                target.heading * 180.0 / 3.14159265358979323846, runway.length,
                runway.width);
}

void System::refreshEnvironment(VesselContext &ctx) {
  if (!ctx.vessel) return;

  OBJHANDLE hRef = ctx.vessel->GetSurfaceRef();
  if (!hRef) hRef = ctx.vessel->GetGravityRef();
  if (!hRef) {
    ctx.lastError = "no reference body";
    return;
  }
  ctx.referenceBody = hRef;

  PlanetModel planet;
  if (!adapter::readPlanetModel(hRef, planet)) {
    ctx.lastError = "reference body is not a planet";
    return;
  }
  ctx.autopilot.setPlanet(planet);

  // The landing site, with its runway read from the simulator's own base
  // configuration. Taking the nearest base and leaving the heading at zero, as
  // this did before, gave the terminal phase a runway pointing due north at
  // whatever field happened to be closest at the moment of engaging: from an
  // entry interface over the Pacific that is a field on the west coast, not the
  // one the vehicle is aimed at.
  // One path, not two. refreshSites builds the whole planet's list and selects
  // the site the choice asks for; selectRequestedRunway honours a designator if
  // there is one; applyRunway hands the result to the autopilot. Running
  // findLandingSite alongside it, as this briefly did, meant two pieces of code
  // deciding the same thing and only one of them being visible in the log.
  refreshSites(ctx);
  if (ctx.sites.empty()) {
    oapiWriteLogV("DeorbMFD: landing site: %s", ctx.siteError.c_str());
  } else {
    selectRequestedRunway(ctx);
    applyRunway(ctx);
  }

  ctx.lastError.clear();
}

namespace {

// Places the vessel at the attitude the autopilot is asking for, exactly.
//
// Built as a rotation matrix rather than as the three angles a scenario file
// carries, because SetRotationMatrix states its own contract - columns
// orthonormal, local to global - while the Euler convention behind AROT is not
// written down in any header here and would have to be guessed at.
void applyCommandedAttitude(VesselContext &ctx) {
  const VehicleState &state = ctx.state;
  const Command &command = ctx.command;

  // Planet-fixed to the local horizon, whose axes Orbiter states on HorizonRot:
  // x east, y up, z north.
  const double cl = std::cos(state.lat), sl = std::sin(state.lat);
  const double co = std::cos(state.lon), so = std::sin(state.lon);
  const Vec3 vertical{cl * co, cl * so, sl};
  const Vec3 east{-so, co, 0.0};
  const Vec3 north = cross(vertical, east);

  const VECTOR3 noseHorizon = _V(dot(command.attitudeNose, east), dot(command.attitudeNose, vertical),
                                 dot(command.attitudeNose, north));
  const VECTOR3 upHorizon = _V(dot(command.attitudeUp, east), dot(command.attitudeUp, vertical),
                               dot(command.attitudeUp, north));

  // Horizon to global, as the SDK actually spells it: two transforms, not one,
  // and the first of them is the INVERSE of the one that was here.
  //
  // VesselAPI.h documents HorizonRot as taking a vector in local VESSEL
  // coordinates and returning it in local horizon coordinates - "\param [in]
  // rloc", "\param [out] rhorizon" - and names HorizonInvRot as the operation
  // in the other direction. This code held horizon vectors and fed them to
  // HorizonRot, then used the result as though it were global. So it applied
  // the wrong transform and then mislabelled its output, and the attitude the
  // vessel was placed at was neither the commanded one nor any fixed rotation
  // of it: it varied with the vessel's own attitude at the moment of the snap.
  //
  // Composed properly: horizon to vessel with HorizonInvRot, vessel to global
  // with GlobalRot, both taken from the header rather than from memory.
  VECTOR3 noseLocal{0.0, 0.0, 0.0}, upLocal{0.0, 0.0, 0.0};
  ctx.vessel->HorizonInvRot(noseHorizon, noseLocal);
  ctx.vessel->HorizonInvRot(upHorizon, upLocal);

  VECTOR3 nose{0.0, 0.0, 0.0}, up{0.0, 0.0, 0.0};
  ctx.vessel->GlobalRot(noseLocal, nose);
  ctx.vessel->GlobalRot(upLocal, up);

  const double noseLength = std::sqrt(dotp(nose, nose));
  if (noseLength < 1e-9) return;
  nose = nose / noseLength;
  up = up - nose * dotp(up, nose);
  const double upLength = std::sqrt(dotp(up, up));
  if (upLength < 1e-9) return;
  up = up / upLength;

  const VECTOR3 right = _V(up.y * nose.z - up.z * nose.y, up.z * nose.x - up.x * nose.z,
                           up.x * nose.y - up.y * nose.x);

  MATRIX3 R;
  R.m11 = right.x; R.m12 = up.x; R.m13 = nose.x;
  R.m21 = right.y; R.m22 = up.y; R.m23 = nose.y;
  R.m31 = right.z; R.m32 = up.z; R.m33 = nose.z;
  ctx.vessel->SetRotationMatrix(R);
  ctx.vessel->SetAngularVel(_V(0.0, 0.0, 0.0));
  oapiWriteLog(const_cast<char *>(
      "DeorbMFD: DEORB_TRIMSTART set, vessel placed at the commanded attitude and stopped"));
}

}  // namespace

bool engageAutopilot(VesselContext &ctx) {
  if (!ctx.vessel || !ctx.stateValid) return false;

  // Arm the burn with what this vessel can actually spend, surveyed off its own
  // engine rather than configured. Above the atmosphere that means the
  // autopilot flies the deorbit as well; inside it there is nothing to burn for
  // and the budget stays at zero, so it starts at the entry interface.
  const MainEngine engine = surveyMainEngine(ctx.vessel);
  const bool inSpace = ctx.state.dynPressure < 1.0;
  ctx.autopilot.setDeorbitBudget(inSpace ? engine.deltaV : 0.0, engine.acceleration,
                                 engine.exhaustVelocity);

  const bool ok = ctx.autopilot.engage(ctx.state);

  // The terminal geometry, once configure() has produced it.
  //
  // Here and not at runway selection: the geometry does not exist until the
  // autopilot engages, which is why the first attempt printed nothing. It is
  // written out because every hand reconstruction of these numbers during
  // 2026-08-25 came out slightly wrong, and each one produced a confident and
  // incorrect account of a flight - including a design drawing that disagreed
  // with the module that then flew it.
  if (const deorb::terminal::TaemTerminal *taem =
          dynamic_cast<const deorb::terminal::TaemTerminal *>(
              ctx.autopilot.terminalStrategy())) {
    if (!taem->geometryReport().empty()) {
      oapiWriteLogV("DeorbMFD: %s", taem->geometryReport().c_str());
    }
  }

  oapiWriteLogV("DeorbMFD: engage %s, status %s", ok ? "accepted" : "REFUSED",
                ctx.autopilot.status().c_str());
  oapiWriteLogV("DeorbMFD: engine %.0f m/s available, %.2f m/s2, %.0f kg propellant",
                engine.deltaV, engine.acceleration, engine.propellant);

  // The planet exactly as Orbiter reports it, and the state the window was
  // computed at. Anything reproducing this engagement offline has to start from
  // these and not from a textbook Earth, because the reference drag profile is
  // built on the atmosphere and the range window follows from the profile.
  const PlanetModel &p = ctx.autopilot.planet();
  oapiWriteLogV("DeorbMFD: planet R %.0f mu %.6e omega %.9e rho0 %.4f H %.0f a0 %.1f",
                p.meanRadius, p.mu, p.rotationRate, p.surfaceDensity, p.scaleHeight,
                p.speedOfSoundSL);
  oapiWriteLogV("DeorbMFD: probe --state %.4f %.4f %.0f %.1f %.4f %.1f --target %.4f %.4f %.1f"
                " --budget %.0f --mass %.0f --mach %.4f",
                ctx.state.lat * 57.29577951308232, ctx.state.lon * 57.29577951308232,
                ctx.state.altitude, ctx.state.groundSpeed, ctx.state.fpa * 57.29577951308232,
                ctx.state.heading * 57.29577951308232,
                ctx.autopilot.target().lat * 57.29577951308232,
                ctx.autopilot.target().lon * 57.29577951308232,
                ctx.autopilot.target().heading * 57.29577951308232,
                engine.deltaV, ctx.state.mass, ctx.state.mach);
  for (const std::string &line : ctx.autopilot.burnReport()) {
    oapiWriteLogV("DeorbMFD:   %s", line.c_str());
  }
  return ok;
}

void System::step(double simt, double simdt) {
  // Traced once, not every frame. A crash on the first step leaves a log that
  // ends wherever it got to, and without these the log ends at the last thing
  // Orbiter itself printed, which says nothing about which of our calls did it.
  static bool traced = false;
  const bool trace = !traced;
  traced = true;
  if (trace) oapiWriteLog(const_cast<char *>("DeorbMFD: first step entered"));

  for (auto &entry : contexts_) {
    VesselContext &ctx = entry.second;
    if (!ctx.vessel) continue;

    const OBJHANDLE hRef = ctx.vessel->GetSurfaceRef();
    if (hRef && hRef != ctx.referenceBody) refreshEnvironment(ctx);

    if (trace) oapiWriteLog(const_cast<char *>("DeorbMFD: reading vehicle state"));
    ctx.stateValid = adapter::readVehicleState(ctx.vessel, ctx.autopilot.planet(), simt, ctx.state);
    if (!ctx.stateValid) continue;
    if (trace) {
      oapiWriteLogV("DeorbMFD: state read: lat %.4f lon %.4f alt %.0f m, "
                    "ground %.1f m/s, fpa %.3f deg, heading %.1f deg",
                    ctx.state.lat * 57.29577951308232, ctx.state.lon * 57.29577951308232,
                    ctx.state.altitude, ctx.state.groundSpeed,
                    ctx.state.fpa * 57.29577951308232,
                    ctx.state.heading * 57.29577951308232);
    }

    // The attitude measurement owns the vessel while it runs. It is a
    // measurement and not a flight, so nothing else may write to the same
    // effectors underneath it.
    if (ctx.rcsCheck.start(ctx.vesselClass) && ctx.rcsCheck.step(ctx.vessel, ctx.autopilot.profile(), simt)) {
      continue;
    }

    // Headless engagement. A console run has no MFD and therefore nobody to
    // press ENG, and a batch harness that cannot start a flight can only ever
    // test the parts before the flight. Set DEORB_AUTOENGAGE to have the
    // autopilot engage itself on the first valid state.
    if (!ctx.autoEngageTried && !ctx.autopilot.engaged()) {
      const char *automatic = std::getenv("DEORB_AUTOENGAGE");
      if (automatic && automatic[0] != '0') {
        ctx.autoEngageTried = true;
        oapiWriteLog(const_cast<char *>("DeorbMFD: DEORB_AUTOENGAGE set, engaging"));
        engageAutopilot(ctx);
      }
    }

    ctx.aeroCheck.sample(ctx.vessel, ctx.autopilot.profile(), simt);
    if (trace) oapiWriteLog(const_cast<char *>("DeorbMFD: aero check sampled"));

    // What the pitch controls managed last step, handed to the guidance before
    // it decides what to ask for this step. This is the only feedback path from
    // the effectors back into the core, and it exists because the alternative is
    // modelling the vehicle's pitching moment, which nobody has measured.
    ctx.state.pitchAuthority = ctx.effectors.state().pitchAuthority;

    // The clock the module is being run at, before it decides anything. It
    // uses this to refuse expensive work inside an accelerated frame; see the
    // entry-start rebuild in Autopilot.
    ctx.autopilot.setTimeAcceleration(oapiGetTimeAcceleration());
    ctx.command = ctx.autopilot.update(ctx.state, simdt);

    // Time acceleration for unattended runs. Applied after the command, because
    // the burn arm of the schedule reads the throttle the guidance just asked
    // for rather than the one the engine had last step - a warp that drops one
    // step late has already integrated the ignition at the wrong resolution.
    //
    // Only ever set when it CHANGES. oapiSetTimeAcceleration broadcasts
    // opcTimeAccChanged to every loaded DLL, so writing the same number every
    // frame would be a message storm through the whole plugin set.
    {
      // The frame rate, taken as the WORST of a short window rather than as an
      // average of a long one.
      //
      // An average is the wrong statistic here and the project owner named why:
      // the harness has no business delivering a step the simulator would never
      // deliver, and an average lets it. Measured on 2026-09-01, with the
      // schedule asking for a 0.02 s step: a lagging mean of the cheap frames
      // let the acceleration sit at five hundred while the frames themselves
      // had become twelve times longer, and the delivered step reached 0.241 s
      // at eight kilometres. Every conclusion drawn about control loops under
      // that step was a conclusion about the test rig.
      //
      // The worst frame of the last second is the one the acceleration has to
      // survive, so that is what sizes it. It recovers when the slow frames age
      // out of the window, so a single expensive frame costs a second of
      // caution rather than the whole flight.
      {
        const double warpNow = oapiGetTimeAcceleration();
        if (simdt > 0.0 && warpNow > 0.0 && wallSeconds() - ctx.lastWarpChange > 0.5) {
          // REVERTED to the filtered mean on 2026-09-01.
          //
          // The reasoning for a peak hold stands and the owner's rule stands
          // with it - the harness may not deliver a step the simulator would
          // not - but two attempts at it both cost more than they bought. Worst
          // of a whole second collapsed the acceleration to one on a single
          // slow frame; a peak hold with a second of decay, changed at the same
          // time as the vacuum target, left the Habana deorbit flying a
          // thousand seconds in two minutes of wall clock. What survives is the
          // DIAGNOSTIC: the delivered step is in the log line, so the next
          // attempt is judged on a number instead of on an argument.
          const double sample = warpNow / simdt;
          ctx.frameRate = ctx.frameRate > 0.0 ? ctx.frameRate + 0.1 * (sample - ctx.frameRate)
                                              : sample;
        }
      }

      // Out of acceleration while the module has expensive work waiting.
      //
      // The schedule below is written in terms of where the vehicle is; this is
      // about what the MODULE is about to do inside one frame, which the
      // schedule cannot see. On the Habana deorbit of 2026-08-31 the plan
      // rebuild at the start of the entry took a quarter of a second of wall
      // clock at an acceleration of one hundred - a single step of 22.5
      // simulated seconds - and Orbiter's rotational integration did not
      // survive it. The vehicle came out of that step at minus thirty-three
      // degrees of angle of attack with a non-finite angular velocity and fell
      // to the ground 6355 km short.
      const double want =
          ctx.autopilot.needsQuietFrame() ? 1.0 : batchTimeWarp(headless_, ctx.state, ctx.command,
                        ctx.state.altitude - ctx.autopilot.target().elevation,
                        ctx.autopilot.burnCountdown(),
                        ctx.autopilot.phase() == Phase::DeorbitCoast,
                        ctx.frameRate,
                        ctx.effectors.state().pointingError);
      // Not while the simulation is paused.
      //
      // oapiGetTimeAcceleration returns 0 when paused, so the test below saw a
      // difference and set the acceleration - which resumes the simulation. The
      // module was taking the pause key away from the pilot, and the log has the
      // fingerprint: a "time acceleration 0 -> 1" line the moment it happened.
      //
      // A pause is the one command that must always belong to the person at the
      // keyboard.
      // Set it only when the SCHEDULE changes its mind, never to enforce it.
      //
      // This compared the schedule's wish against the current acceleration every
      // step, so any change the pilot made was undone within one frame: the
      // module held the time controls for the whole flight and would not give
      // them back. Reported from the cockpit as "I cannot set the acceleration
      // myself", which is exactly what it was.
      //
      // Now the module acts at its own phase boundaries - out of warp before
      // ignition, back up for the coast, down to ten for the entry, down to one
      // below twenty kilometres - and between them the pilot has the keys. If
      // they choose to sit at one through the coast, that is their flight.
      //
      // Not while paused either. oapiGetTimeAcceleration returns 0 when paused,
      // so the old test saw a difference and resumed the simulation. A pause is
      // the one command that must always belong to the person at the keyboard.
      const double now = oapiGetTimeAcceleration();
      const bool scheduleChanged = std::fabs(want - ctx.lastScheduledWarp) > 1e-6;

      // A minimum dwell between changes, in SIMULATION seconds so it does not
      // depend on how fast the machine is. Two seconds is longer than the one
      // frame it takes simdt to catch up with a new acceleration, which is the
      // whole of the oscillation, and shorter than any phase this schedules.
      // Two seconds of REAL time between changes. In simulated time this
      // timer is itself accelerated and vanishes at exactly the accelerations
      // that need it most.
      constexpr double kWarpDwell = 2.0;
      const bool settled = wallSeconds() - ctx.lastWarpChange >= kWarpDwell;

      // A demand for a quiet frame is not a schedule preference and does not
      // wait for the dwell. It exists because the module is about to do work
      // that would otherwise take a step Orbiter cannot integrate.
      //
      // BOTH halves of that work, measured. The frame that killed three Habana
      // entries cost 254.9 ms of wall clock and split almost exactly in two:
      // 128 ms in the aim search inside buildPlan, and 127 ms writing the ten
      // approach lines below. At an acceleration of 500 the whole frame is a
      // simulated step of 126.9 s. Gating only the planner would leave 128 ms,
      // which is still a 63.7 s step and still fatal, so the report drain is
      // held here as well and the acceleration stays at one until both are
      // done.
      const bool reportPending =
          ctx.approachReported < ctx.autopilot.approachReport().size();
      const bool safety = ctx.autopilot.needsQuietFrame() || reportPending;

      if (want > 0.0 && scheduleChanged && (settled || safety) && !oapiGetPause() &&
          now > 0.0 && std::fabs(now - want) > 1e-6) {
        // Remembered only once it has actually been applied.
        //
        // This used to be recorded every frame, whether or not the change went
        // through, so a change that arrived inside the dwell was DROPPED and
        // never retried - the schedule then believed it had got what it asked
        // for and stopped asking. Measured on the Habana deorbit of
        // 2026-08-31: the quiet-frame request landed two seconds after another
        // change, was thrown away, and the flight ran the whole entry at an
        // acceleration of five hundred with steps over a second. The angle of
        // attack swung between 24 and 42 degrees because no attitude loop holds
        // anything at that step, and the vehicle was lost.
        //
        // The pilot's own changes are still left alone: they move `now` without
        // moving `want`, so scheduleChanged stays false and nothing here fires.
        ctx.lastScheduledWarp = want;
        ctx.lastWarpChange = wallSeconds();
        // The delivered STEP is in the line, because that is the number that
        // decides whether the acceleration is safe and it is the one nobody
        // could read before. An acceleration on its own says nothing: five
        // hundred is harmless at twenty-five thousand frames a second and fatal
        // at two thousand.
        diagLog("DeorbMFD: time acceleration %.0f -> %.0f (step %.3f -> %.3f s, "
                "q %.0f Pa, height %.0f m)",
                now, want, simdt,
                ctx.frameRate > 0.0 ? want / ctx.frameRate : 0.0, ctx.state.dynPressure,
                ctx.state.altitude - ctx.autopilot.target().elevation);
        oapiSetTimeAcceleration(want);
      }
    }

    // The black box runs whether or not the autopilot is flying.
    //
    // It used to open on the first ENGAGED step, which means a hand flown
    // approach leaves no trace at all and cannot be compared with anything. That
    // is exactly backwards: a flight flown by the pilot is the one worth having
    // a recording of, because it is the only one that says what the guidance
    // SHOULD have done.
    //
    // Disengaged, the command columns carry what the guidance would have
    // commanded at that instant and the effector columns carry what the vehicle
    // was actually given. Reading the two side by side is the comparison, and it
    // costs nothing to keep.
    if (!ctx.recording) {
      ctx.recorder.start(ctx.vesselClass);
      ctx.recording = true;
    }
    ctx.recorder.sample(ctx.vessel, ctx.autopilot, ctx.state, ctx.command,
                        ctx.effectors.state(), simt, simdt);

    // Ballast overboard, once, after the burn and before the atmosphere.
    //
    // The guidance states the heaviest mass it can fly this entry at, from the
    // vehicle's own lift curve and the dynamic pressure its pitch effectors can
    // hold the scheduled attitude against. Above that figure there is no bank
    // angle and no attitude that saves the entry, because a glide simply needs
    // the pressure it needs, so the only remaining variable is the mass itself.
    //
    // Deliberately not at engage: while the burn is still to come its
    // propellant is not ballast, it is the mission. The reserve below is what
    // the remaining burn still needs by the rocket equation, so this can run at
    // any point without ever taking fuel the flight has a use for.
    const Phase phase = ctx.autopilot.phase();
    const bool burning = phase == Phase::DeorbitCoast || phase == Phase::DeorbitBurn;
    if (!ctx.dumped && ctx.autopilot.engaged() && !burning) {
      ctx.dumped = true;
      const guidance::IGuidance *strategy = ctx.autopilot.guidanceStrategy();
      // At the mean radius rather than at altitude: gravity is largest there
      // and the limit is therefore the tightest the entry will meet.
      const double limit =
          strategy ? strategy->maxEntryMass(ctx.autopilot.planet().meanRadius) : 0.0;
      if (limit > 0.0) {
        const MainEngine engine = surveyMainEngine(ctx.vessel);
        double reserve = 0.0;
        const double remaining = ctx.autopilot.burnRemaining();
        if (remaining > 0.0 && engine.exhaustVelocity > 0.0) {
          reserve = ctx.vessel->GetMass() * (1.0 - std::exp(-remaining / engine.exhaustVelocity));
        }
        const double before = ctx.vessel->GetMass();
        const double dumped = dumpMainPropellant(ctx.vessel, limit, reserve);
        oapiWriteLogV("DeorbMFD: entry mass %.0f kg, limit %.0f kg, dumped %.0f kg, reserve %.0f kg",
                      before, limit, dumped, reserve);
      }
    }

    // What the terminal phase decided about its own starting leg.
    if (!ctx.startReported) {
      const terminal::ITerminal *t = ctx.autopilot.terminalStrategy();
      if (t && !t->startReport().empty()) {
        diagLog("DeorbMFD: %s", t->startReport().c_str());
        ctx.startReported = true;
      }
    }

    // The approach report, as it is written rather than once.
    //
    // A flag said "already logged" and was set the first time the report was
    // non-empty, which is at engage, when the plan puts its boundaries in.
    // Everything appended after that - the approach candidates at the handover,
    // which the comment here used to claim were the whole point, and the
    // handover failsafe line added on 2026-08-30 - was never logged at all.
    // The failsafe fired on a real flight that day and left no trace.
    //
    // A count instead of a flag: whatever is new goes out, whenever it appears.
    // ONLY AT AN ACCELERATION OF ONE.
    //
    // oapiWriteLog costs about 11.7 ms a call on this install - measured over
    // 825 intervals across eight flight logs, and OrbiterAPI.h says in as many
    // words not to write to the log continuously from inside the simulation
    // loop. Ten of them in one frame is 127 ms, and 127 ms at an acceleration
    // of 500 is a simulated step of 63 seconds.
    //
    // Rate-limiting to one line a frame does not help and was measured not to:
    // it turns one 127 ms tail into ten tails of 12.7 ms, which at 500 is ten
    // consecutive steps of six seconds each. The step is the frame's WALL cost
    // times the acceleration, so the only thing that helps is to write when the
    // acceleration is one. The warp block above holds it there while anything
    // is pending, so this waits at most one dwell.
    const std::vector<std::string> &report = ctx.autopilot.approachReport();
    // The acceleration AND the step just taken, for the reason set out at the
    // plan gate in Autopilot: Orbiter charges a frame at the acceleration it
    // had when the frame began, so a frame that lowers the acceleration and
    // then writes ten log lines is still charged at the old one.
    const bool quiet = oapiGetTimeAcceleration() <= 1.0 + 1e-6 && simdt <= 0.5;
    for (std::size_t i = quiet ? ctx.approachReported : report.size();
         i < report.size(); ++i) {
      diagLog("DeorbMFD: approach %s", report[i].c_str());
    }
    ctx.approachReported = report.size();

    // Snap to the commanded attitude once, on the first engaged step, when the
    // harness asks for it.
    //
    // A scenario carries a position and a velocity but nothing about which way
    // the vehicle is facing, so a hand written entry scenario drops the glider
    // into the airflow at whatever attitude the file happened to leave it. From
    // fifty seven degrees the wrong way at Mach twenty four it takes the best
    // part of a minute to turn round, and during that minute it passes through
    // the low angles of attack where lift-to-drag is four times what the entry
    // wants. Measured: the vehicle left the interface at sixty kilometres and
    // was thrown back out to a hundred, with the drag it was supposed to be
    // holding down at a fiftieth of the reference.
    //
    // This is a test rig facility and not flight code: it sets the initial
    // condition a scenario cannot state, so a batch run exercises the guidance
    // rather than a transient the guidance was never given a chance to avoid.
    if (!ctx.trimmed && ctx.autopilot.engaged() && ctx.command.attitudeValid) {
      const char *trim = std::getenv("DEORB_TRIMSTART");
      if (trim && trim[0] != '0') {
        ctx.trimmed = true;
        applyCommandedAttitude(ctx);
      }
    }
    if (trace) oapiWriteLog(const_cast<char *>("DeorbMFD: guidance updated"));

    // And now it reaches the vessel. Everything above this line was a library;
    // this is the line that makes it an autopilot.
    //
    // Released once on the way out rather than held at zero afterwards. Writing
    // a level every step while disengaged would keep overwriting the permanent
    // setting the pilot is entitled to, and the whole point of the permanent
    // and transient split is that the two of us can share the surfaces.
    if (ctx.autopilot.engaged()) {
      ctx.effectors.apply(ctx.vessel, ctx.autopilot.profile(), ctx.state, ctx.command, simdt);

      ctx.flying = true;
    } else if (ctx.flying) {
      // Controls back to the pilot. The recorder stays open: disengaging is
      // precisely when what happens next is worth having on record.
      ctx.effectors.release(ctx.vessel);
      ctx.flying = false;
    }
  }
}

void System::attachFocusVessel() {
  VESSEL *focus = oapiGetFocusInterface();
  if (focus) context(focus);
}

void System::removeVessel(OBJHANDLE hVessel) {
  VESSEL *vessel = oapiGetVesselInterface(hVessel);
  if (!vessel) return;
  contexts_.erase(vessel);
}

void System::clear() { contexts_.clear(); }

}  // namespace adapter
}  // namespace deorb
