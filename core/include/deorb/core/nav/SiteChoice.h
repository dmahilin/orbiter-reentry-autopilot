// Which landing site the user wants, and which runway at it.
//
// NOT a runway database. Release principle 5 says read the landing sites from
// Orbiter's own configuration and never keep a list of our own, and that still
// holds: every coordinate, heading and length comes from
// Config/<planet>/Base/<base>.cfg through nav::parseBaseRunways. This file
// carries only the user's CHOICE - a name and a runway number - which is
// information Orbiter does not have.
//
// It lives in core because it is text handling with no Orbiter in it, which
// means it can be tested against real file contents with no simulator. Finding
// the file is the adapter's job, as it is for the base configuration.
//
// The format is JSON, relaxed in one way: a line may carry a // or # comment.
// Strict JSON has no comments, and a configuration file nobody can annotate is
// one where every number is a mystery six months later - which is the failure
// this whole project is written against.
//
//     {
//       "site":   "Cape Canaveral",   // substring of the base name
//       "runway": 33                  // the designator you want to land on
//     }
//
// Both fields are optional and each has a defined meaning when absent:
//
//   site absent or empty   the nearest base that actually has a runway
//   runway absent or 0     the autopilot chooses - the longest strip at the
//                          site, and the approach selection picks which end
//                          and which side from the energy available
//
// Naming a designator names an END, which is how a pilot says it: 33 and 15 are
// the two ends of one strip and they are not interchangeable. Pinning one gives
// up the autopilot's choice of end, deliberately, because that is what the user
// asked for.

#ifndef DEORB_CORE_NAV_SITECHOICE_H
#define DEORB_CORE_NAV_SITECHOICE_H

#include <iosfwd>
#include <string>

namespace deorb {
namespace nav {

struct SiteChoice {
  // Matched as a SUBSTRING of the base name, not for equality. Orbiter names
  // the object "Cape Canaveral" while its file is Canaveral.cfg, and taking one
  // for the other is what once put a vehicle on approach to Vandenberg, four
  // thousand kilometres from where it was aimed.
  std::string site;

  // Runway designator, 1 to 36, naming the end to land on. Zero means the
  // autopilot chooses.
  int runway = 0;

  // True when a file was read and parsed. A choice that was never made is not
  // the same as a choice of nothing, and the log line says which.
  bool loaded = false;
};

// Reads the choice. Returns false and fills error on malformed input; an empty
// stream is not malformed and yields a choice with loaded set and both fields
// at their defaults, which means "decide for me".
bool parseSiteChoice(std::istream &in, SiteChoice &choice, std::string &error);

// Writes the choice back, in the same relaxed JSON the reader accepts and with
// the comments a human needs to understand it later.
//
// The MFD writes this file, which is why it exists: a choice made with a button
// and lost at the next session is not a setting, it is a gesture. What is
// written is the CHOICE and never the runway data - the coordinates stay
// Orbiter's, exactly as when the file is written by hand.
bool writeSiteChoice(std::ostream &out, const SiteChoice &choice);

}  // namespace nav
}  // namespace deorb

#endif  // DEORB_CORE_NAV_SITECHOICE_H
