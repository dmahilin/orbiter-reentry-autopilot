// Per-vessel autopilot bookkeeping.
//
// One Autopilot instance per vessel that has ever opened the MFD. The
// simulation step drives every live context; the MFD only reads. Guidance never
// runs inside a draw call, because MFD repaint frequency is a user setting and
// has nothing to do with the integration step.

#ifndef DEORB_ADAPTER_SYSTEM_H
#define DEORB_ADAPTER_SYSTEM_H

#include <map>
#include <string>
#include <vector>

#include "deorb/adapter/AeroCheck.h"
#include "deorb/adapter/OrbiterAdapter.h"
#include "deorb/adapter/Effectors.h"
#include "deorb/adapter/RcsCheck.h"
#include "deorb/adapter/FlightRecorder.h"
#include "deorb/core/Autopilot.h"
#include "deorb/core/Types.h"
#include "deorb/core/nav/Runway.h"
#include "deorb/core/nav/SiteChoice.h"

class VESSEL;
typedef void *OBJHANDLE;

namespace deorb {
namespace adapter {

// Arms the deorbit budget from the vessel's own engine and engages, writing
// everything the decision rested on to the log.
//
// One function, called both by the MFD button and by the headless auto-engage,
// because two engage paths drift apart and then a batch run tests something the
// pilot never flies.
bool engageAutopilot(struct VesselContext &ctx);

struct VesselContext {
  VESSEL *vessel = nullptr;
  Autopilot autopilot;

  VehicleState state;
  Command command;

  OBJHANDLE referenceBody = nullptr;

  // The landing site, chosen before the autopilot is engaged and fixed for the
  // flight. Everything downstream is built in this runway's frame: the
  // alignment circles, the final approach, and the deorbit burn that has to put
  // the vehicle where the entry can reach it. Picking it after engaging would
  // mean recomputing all of that mid-flight for no operational reason.
  // Every landable base on the planet, nearest first, and which one is chosen.
  //
  // The list is what makes a CHOICE possible: the autopilot only ever needed
  // one site, but a pilot deciding where to go needs to see the alternatives
  // and how far away they are. Built once per planet, not per frame - it reads
  // and parses every base configuration file the planet has.
  std::vector<LandingSite> sites;
  int siteIndex = 0;

  std::vector<nav::Runway> runways;
  std::size_t approachReported = 0;  // how many report lines have reached the log
  int runwayIndex = 0;   // which runway at the base
  int runwayEnd = 0;     // which end of it, so which landing direction

  // The user's choice, read once from site.json, and whether it pinned an end.
  //
  // Pinning matters beyond the target: given both ends the autopilot chooses
  // among four approaches, two thresholds by two sides. A user who has named a
  // designator has already made half that choice and is entitled to have it
  // kept, so the runway is NOT handed over and the selection is left with the
  // side only.
  nav::SiteChoice siteChoice;

  // Set when a scenario named the site, so a later read of site.json cannot
  // undo it and the log can say which of the two won.
  bool siteFromScenario = false;
  bool runwayPinned = false;

  // What the batch time-warp schedule last asked for. It acts only when this
  // changes, so the pilot keeps the time controls between phase boundaries.
  double lastScheduledWarp = 0.0;

  // The frame rate, filtered, and when the acceleration was last changed.
  //
  // Both exist because the schedule oscillated without them. The frame rate is
  // estimated as acceleration divided by step, and immediately after a change
  // those two come from different moments: oapiGetTimeAcceleration already
  // returns the new value while simdt still belongs to the frame computed with
  // the old one. The estimate is then wrong by the ratio of the two
  // accelerations, the scheduler overcorrects, and the next frame overcorrects
  // back. Observed 2026-08-29 in a 400 km coast: 200, 2, 5, 2, 200, 2, 5, 2,
  // 200, every frame, with the vehicle doing nothing at all.
  // The frame rate the acceleration is sized against: the WORST of the last
  // second, not an average. An average lets the harness deliver a step the
  // simulator would never deliver, which is how a flight came to run at an
  // acceleration of five hundred with frames twelve times longer than the
  // estimate believed.
  double frameRate = 0.0;        // [1/s]
  double slowestFrameWall = 0.0;   // [s], peak held with about a second of decay
  double slowestFrameAt = 0.0;
  double lastWarpChange = -1e9;  // WALL clock of the last change [s]
  std::string siteChoiceError;
  std::string targetName;
  std::string siteError;
  std::string vesselClass;
  std::string profileError;  // empty when a profile was loaded
  std::string lastError;
  bool stateValid = false;
  bool autoEngageTried = false;
  bool trimmed = false;
  bool startReported = false;
  bool recording = false;  // the black box is open
  bool dumped = false;   // the entry mass check has run


  AeroCheck aeroCheck;
  RcsCheck rcsCheck;
  Effectors effectors;
  FlightRecorder recorder;

  // True while the effector layer holds the controls, so they can be handed
  // back exactly once when the autopilot is switched off.
  bool flying = false;
};

class System {
 public:
  static System &instance();

  // Returns the context for a vessel, creating it on first use.
  VesselContext &context(VESSEL *vessel);

  // Advances every live context. Called from clbkPreStep.
  void step(double simt, double simdt);

  // Creates a context for the vessel that currently has input focus. Called at
  // session start so headless runs collect telemetry without anyone opening
  // the MFD first.
  void attachFocusVessel();

  // Whether anybody is watching. RENDER_NONE is Orbiter's console mode, which is
  // how the batch harness runs and the only way a session has no pilot in it.
  //
  // The one facility that acts on the simulation rather than on the vehicle -
  // the batch time warp - is gated on this and not only on its environment
  // variable. A variable can be left set in a shell from a previous run, and was:
  // it took the time controls away from a hand-flown Habana deorbit for the
  // whole flight, and the comment above the facility claimed at the time that a
  // hand flown session was untouched. An interactive session must be incapable
  // of reaching that code, not merely unlikely to.
  void setHeadless(bool headless) { headless_ = headless; }
  bool headless() const { return headless_; }

  // Choosing where to land, from the MFD.
  //
  // The steps are separate on purpose. cycleSite moves between bases and
  // cycleRunway between the ends of the runways one base has, because those are
  // two different decisions: which airfield, and then which strip and which way
  // down it. Both apply immediately, so the plan view redraws and the pilot can
  // see the consequence before committing it.
  //
  // Nothing here writes a file. saveChoice does, and only when asked, because a
  // pilot cycling through eleven bases to look at them has not chosen ten of
  // them.
  // The site a SCENARIO asks for, which outranks site.json.
  //
  // site.json is a persisted choice written by this MFD, and it was silently
  // beating the scenario. Measured 2026-08-29: "Touchdown trial, twenty metres
  // out" places the vehicle twenty metres from the Shuttle Landing Facility
  // threshold and was flown at Habana 653 km away, where the approach selector
  // correctly refused all four approaches for want of energy. The two flights
  // before it went to Habana as well, both from scenarios named for the SLF.
  //
  // That breaks release principle 3 outright - load the shipped scenario, press
  // one key, watch it land - because what the vehicle does depends on where the
  // previous session went. A scenario that names its target must get it.
  //
  // Empty site clears the request and hands the decision back to site.json.
  void requestSite(VesselContext &ctx, const std::string &site, int runway);

  void cycleSite(VesselContext &ctx, int direction);
  void cycleRunway(VesselContext &ctx, int direction);
  bool saveChoice(VesselContext &ctx, std::string &error);
  void clearChoice(VesselContext &ctx);

  void removeVessel(OBJHANDLE hVessel);
  void clear();

 private:
  // Nobody at the controls. Set from clbkSimulationStart's render mode.
  bool headless_ = false;

  System() = default;

  // Refreshes planet and target data when the reference body changes.
  void refreshEnvironment(VesselContext &ctx);

  // Hands the chosen runway end to the autopilot as its target. Called when the
  // site is first read and whenever the selection changes.
  void selectRequestedRunway(VesselContext &ctx);
  void refreshSites(VesselContext &ctx);
  void applyRunway(VesselContext &ctx);

  std::map<VESSEL *, VesselContext> contexts_;
};

}  // namespace adapter
}  // namespace deorb

#endif  // DEORB_ADAPTER_SYSTEM_H
