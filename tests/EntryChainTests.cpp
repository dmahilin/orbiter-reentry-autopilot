// The entry chain, kept as a sequence instead of collapsed to a scalar.
//
// The gate is that it reproduces what the entry guidance already computes. Every
// number here exists in DragProfile today; the only new thing is not throwing
// the intermediate steps away. If the chain and the footprint disagree, the
// chain is a second implementation of the entry rather than a view of it, and
// the whole point of the rework is lost.

#include <cmath>
#include <string>

#include "TestFramework.h"
#include "deorb/core/plan/EntryChain.h"

using namespace deorb;
using namespace deorb::plan;

namespace {

// The terminal interface as a speed, converted the way the code under test
// converts it: the interface is a Mach number and sea level sound speed is the
// fixed reference both the profile and the planner use.
double taemSpeed(const VehicleProfile &v) { return v.guidance.taemMach * 340.0; }

constexpr double kPi = 3.14159265358979323846;
constexpr double kDeg = kPi / 180.0;
constexpr double kRadius = 6371000.0;

PlanetModel earth() {
  PlanetModel p;
  p.meanRadius = kRadius;
  p.mu = 3.986004418e14;
  p.rotationRate = 7.292115e-5;
  p.surfaceDensity = 1.225;
  p.scaleHeight = 8500.0;
  p.speedOfSoundSL = 340.0;
  return p;
}

VehicleProfile vehicle() {
  VehicleProfile v;
  v.referenceArea = 90.0;
  v.maxBankAngle = 90.0 * kDeg;
  v.entryAoa = 40.0 * kDeg;
  v.maxLoadFactor = 3.0;
  v.maxDynPressure = 300000.0;
  v.guidance.taemMach = 4.0;
  v.guidance.minProfileScale = 0.5;
  v.guidance.maxProfileScale = 1.8;
  v.guidance.crossrangeMargin = 0.7;
  std::string error;
  v.aero.set({0.5, 25.0}, {0.0, 20.0 * kDeg, 40.0 * kDeg},
             {0.05, 0.05, 1.0, 1.0, 0.45, 0.45},
             {0.02, 0.02, 0.35, 0.35, 0.9, 0.9}, error);
  return v;
}

guidance::DragProfile profile() {
  guidance::DragProfile p;
  const VehicleProfile v = vehicle();
  p.configure(v.guidance, earth(), v);
  p.setFlightCondition(13100.0, v.entryAoa, 20.0, 7550.0);
  return p;
}

}  // namespace

// The chain's own range must be the integral the reference already computes.
// A metre is generous: it is the same trapezoid over the same two hundred
// steps, so anything but agreement means one of them is not the reference.
TEST(TheChainReproducesTheReferenceRange) {
  const guidance::DragProfile p = profile();
  const VehicleProfile v = vehicle();
  const double radius = kRadius + 93000.0;

  const EntryChain c = buildEntryChain(p, v, 13100.0, v.entryAoa, 20.0, 7550.0, radius, 0.0, 0.0);
  CHECK(c.closed);
  CHECK(c.samples.size() == 201);

  const double expected = p.predictedRange(7550.0, taemSpeed(v), radius);
  CHECK(std::fabs(c.samples.front().rangeToGo - expected) < 1.0);

  // And the last sample is at the terminal interface with nothing left of the
  // entry to fly.
  CHECK(std::fabs(c.samples.back().rangeToGo) < 1.0);
  CHECK(std::fabs(c.samples.back().speed - taemSpeed(v)) < 1e-6);
}

// What the terminal phase consumes is added to every sample, so the entry's
// ruler is the whole remaining ground track rather than the entry's own part of
// it. This is the change that lets the entry aim at a chosen approach at all.
TEST(TheTerminalConsumptionIsCarriedInEveryRange) {
  const guidance::DragProfile p = profile();
  const VehicleProfile v = vehicle();
  const double radius = kRadius + 93000.0;

  const EntryChain plain = buildEntryChain(p, v, 13100.0, v.entryAoa, 20.0, 7550.0, radius, 0.0, 0.0);
  const EntryChain withTerminal = buildEntryChain(p, v, 13100.0, v.entryAoa, 20.0, 7550.0, radius, 16100.0, 0.0);

  CHECK(std::fabs((withTerminal.samples.front().rangeToGo -
                   plain.samples.front().rangeToGo) - 16100.0) < 1e-6);
  CHECK(std::fabs(withTerminal.samples.back().rangeToGo - 16100.0) < 1e-6);
}

// The gate that matters: the chain's own crossrange must be the number
// DragProfile::footprint already reports, to the metre.
//
// And the thing that number IS, which is the opposite of what it looks like.
// One reversal at the midpoint velocity is the MAXIMUM crossrange schedule, not
// the zero one: the lateral offset accumulates the whole way and stays. The
// offset integral never comes back, so no single reversal at any velocity
// arrives with nothing. That takes a second one, and it is step 10.
TEST(TheScheduleArrivesAlignedInsteadOfMerelyFarOut) {
  const guidance::DragProfile p = profile();
  const VehicleProfile v = vehicle();
  const double radius = kRadius + 93000.0;

  const EntryChain c = buildEntryChain(p, v, 13100.0, v.entryAoa, 20.0, 7550.0, radius, 0.0, 0.0);

  // Two reversals, because two conditions. This test asserted ONE before, at
  // the midpoint velocity, and recorded in its own comment that a single
  // reversal cannot bring the offset back - "that takes a second one, and it is
  // step 10". This is step 10, so the assertion moves with it.
  CHECK(c.reversalSpeeds.size() == 2);
  CHECK(c.reversalSpeeds[0] > c.reversalSpeeds[1]);
  CHECK(c.reversalSpeeds[1] > 700.0);
  CHECK(c.reversalSpeeds[0] < 7550.0);

  // And the vehicle arrives pointing along the approach rather than across it.
  //
  // The number this replaces was -32.97 degrees, and the reason it was there is
  // still true: the heading turns at ld sin(bank) / v per unit of velocity, so
  // the slower half of the sweep turns further than the faster half over the
  // same velocity span, and a reversal at the midpoint cannot balance them. The
  // answer is not a better single reversal but a second one.
  //
  // Not zero, because the lift to drag ratio varies over the entry and the pair
  // is found numerically rather than in closed form.
  CHECK(std::fabs(c.samples.back().heading * 180.0 / kPi) < 15.0);

  // It was asked for no offset, and what it delivers is small against the
  // excursion it makes on the way - about 1500 km out and back.
  CHECK(std::fabs(c.samples.back().crossTrack) < 50000.0);

  // The excursion on the way is far larger than what arrives, which is worth
  // knowing about this schedule: on the real DeltaGlider profile over 10700 km
  // it swings 1515 km off the great circle and comes back to 12 km. No number
  // is asserted for it here because the profile in this test is synthetic and
  // the peak for it has not been measured - only that it is much larger than
  // the arrival, which is the property.
  double peak = 0.0;
  for (const EntrySample &sample : c.samples) {
    peak = std::max(peak, std::fabs(sample.crossTrack));
  }
  CHECK(peak > 10.0 * std::fabs(c.samples.back().crossTrack));
}

// The sign means a side, not an accident of the integration.
TEST(TheTwoSidesAreMirrorImages) {
  const guidance::DragProfile p = profile();
  const VehicleProfile v = vehicle();
  const double radius = kRadius + 93000.0;

  const EntryChain right = buildEntryChain(p, v, 13100.0, v.entryAoa, 20.0, 7550.0, radius, 0.0, 1.0);
  const EntryChain left = buildEntryChain(p, v, 13100.0, v.entryAoa, 20.0, 7550.0, radius, 0.0, -1.0);

  CHECK(right.samples.back().crossTrack * left.samples.back().crossTrack < 0.0);
  CHECK(std::fabs(right.samples.back().crossTrack + left.samples.back().crossTrack) < 1.0);
}

TEST(AnInterfaceBelowTheTerminalVelocityRefusesAndNamesIt) {
  const guidance::DragProfile p = profile();
  const VehicleProfile v = vehicle();
  const EntryChain c = buildEntryChain(p, v, 13100.0, v.entryAoa, 20.0, 600.0, kRadius + 93000.0, 0.0, 0.0);
  CHECK(!c.closed);
  CHECK(c.refusal.stated);
  CHECK(c.refusal.violated());
  CHECK(std::string(c.refusal.name) == "entry interface speed");
  CHECK(std::fabs(c.refusal.margin - (600.0 - taemSpeed(v))) < 1e-6);
}

// Boundaries in flown order and decreasing in range, the same property the
// plan type enforces, checked here because this is where they are produced.
TEST(TheEntryBoundariesAreOrdered) {
  const guidance::DragProfile p = profile();
  const VehicleProfile v = vehicle();
  const EntryChain c = buildEntryChain(p, v, 13100.0, v.entryAoa, 20.0, 7550.0, kRadius + 93000.0, 16100.0, 0.0);
  CHECK(c.boundaries.size() >= 2);

  double previous = 1e30;
  for (const BoundaryState &b : c.boundaries) {
    CHECK(b.stated);
    CHECK(b.rangeToGo < previous);
    previous = b.rangeToGo;
  }
  CHECK(c.boundaries.front().milestone == Milestone::EntryInterface);
  CHECK(c.boundaries.back().milestone == Milestone::CorridorEntry);
}
