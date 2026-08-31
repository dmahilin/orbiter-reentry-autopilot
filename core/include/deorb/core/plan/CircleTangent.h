// The tangent common to two ORIENTED circles.
//
// Orientation is the whole point. Two circles have four common tangents, but a
// vehicle already turning one way and a turn it must arrive into turning
// another way can join exactly one of them: the one that runs the way it is
// going and the way the second circle is flown. Taking any other sends it round
// the back of its own circle, which is what the terminal phase used to do.
//
// This lived inside CaptureZone::windowAt, where it was written once and
// verified against drawn geometry. It is here because the route builder needs
// the same construction and the project has been bitten before by two parties
// pricing the same geometry separately - see the comment on corridorHalfWidth,
// which was made a free function for exactly this reason.

#ifndef DEORB_CORE_PLAN_CIRCLETANGENT_H
#define DEORB_CORE_PLAN_CIRCLETANGENT_H

namespace deorb {
namespace plan {

// A circle a vehicle flies around, in a local plane.
//
// direction is +1 for anticlockwise. The pair (centre, direction) is what makes
// the circle a turn rather than a locus: a vehicle on it at a point has one
// velocity direction, not two.
struct OrientedCircle {
  double x = 0.0;
  double y = 0.0;
  double radius = 0.0;
  int direction = 1;
};

// One admissible tangent: where it leaves the first circle, where it meets the
// second, and how long the straight between them is.
struct CircleTangent {
  double fromX = 0.0, fromY = 0.0;  // touch point on the first circle
  double toX = 0.0, toY = 0.0;      // touch point on the second
  double dirX = 0.0, dirY = 0.0;    // unit direction of travel along it
  double length = 0.0;              // [m], always positive
};

// Writes the admissible tangents into out, and returns how many there are: 0,
// 1 or 2. A tangent is admissible when it is traversed in the direction both
// circles are flown, which is why a segment running backwards is dropped rather
// than returned with a negative length.
int orientedTangents(const OrientedCircle &from, const OrientedCircle &to,
                     CircleTangent out[2]);

// The angle swept going from one point of a circle to another IN ITS OWN
// DIRECTION, in [0, 2pi). A vehicle that has to go the long way round gets the
// long way round, because that is what it will fly and what it will burn.
double arcSweep(const OrientedCircle &circle, double fromX, double fromY, double toX,
                double toY);

// The direction of travel at a point of an oriented circle. Unit length.
void circleHeadingAt(const OrientedCircle &circle, double x, double y, double &dirX,
                     double &dirY);

}  // namespace plan
}  // namespace deorb

#endif
