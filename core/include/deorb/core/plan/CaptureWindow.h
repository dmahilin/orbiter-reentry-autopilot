// The answer the capture zone gives, as a value.
//
// Apart from the class that computes it for the same reason HacGeometry sits
// apart from the strategy that flies it: the plan carries this, the MFD draws
// it, the recorder writes it out, and none of them should have to know how it
// was worked out or drag in the vehicle profile and the runway parser to say
// what a window is.

#ifndef DEORB_CORE_PLAN_CAPTUREWINDOW_H
#define DEORB_CORE_PLAN_CAPTUREWINDOW_H

namespace deorb {
namespace plan {

// The height band at one ground position, and the path that produced it.
struct CaptureWindow {
  double trackLength = 0.0;  // ground track from here to the threshold [m]
  double required = 0.0;     // reference energy height at that track [m]
  double corridor = 0.0;     // half width of the energy corridor [m]

  double heightLow = 0.0;   // lowest height in the zone here [m]
  double heightHigh = 0.0;  // highest [m]

  // Which of the eight the track came from, and how it splits. Carried so a
  // surprising answer can be read rather than guessed at.
  int runwayEnd = 0;
  int hacSide = 1;        // +1 puts the alignment circle right of the centreline
  int turnDirection = 0;  // +1 turns left (anticlockwise), -1 turns right
  double turnAngle = 0.0;      // the fitting arc [rad]
  double tangentLength = 0.0;  // [m]
  double coneAngle = 0.0;      // [rad]

  bool pathExists = false;  // some candidate closed

  // Open means the band has width: there is a height here from which the
  // terminal phase can land. A path can exist and the window still be shut,
  // which is the ordinary case far from the runway, where the energy needed
  // exceeds anything the pressure limits allow the vehicle to carry.
  bool open() const { return pathExists && heightHigh > heightLow; }
  double width() const { return open() ? heightHigh - heightLow : 0.0; }
};

// A place to steer at, inside the zone.
struct CaptureAim {
  double lat = 0.0;      // [rad]
  double lon = 0.0;      // [rad]
  double heading = 0.0;  // the heading the window was evaluated at [rad]
  CaptureWindow window;
  bool valid = false;
};

}  // namespace plan
}  // namespace deorb

#endif  // DEORB_CORE_PLAN_CAPTUREWINDOW_H
