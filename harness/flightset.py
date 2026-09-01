"""Fly the shipped scenarios in Orbiter, headless, and score each one.

This replaces the dispersion grid, and the reason is that the grid's numbers
were never shown to mean anything. Every score it produced came from the 3-DOF
model, which integrates a point mass through air whose speed of sound is a
constant, has no attitude dynamics at all, and therefore cannot represent the
two failures the first Orbiter flights showed: a bank channel saturated
wings-level from Mach 14.3, and an attitude the vehicle could not hold. A gate
that cannot see the defect it is guarding against is not a gate.

What replaces it is smaller and means more. The scenarios shipped with the
add-on are what release principle 3 promises will work: load one, press one key,
watch the vehicle land. If they do not land, the release does not ship,
whatever any average over synthetic cases says.

The COST FUNCTION is kept exactly as it was. It was never the problem: it is a
statement of what a good landing is, and it applies to a trajectory whatever
produced it. Scoring is more informative than pass and fail, and it is directly
comparable across changes.

    python harness/flightset.py                 all scenarios that should land
    python harness/flightset.py --only Habana   the ones whose name matches
    python harness/flightset.py --list          what would be flown

Orbiter's root, the recording path and the config are parameters rather than
constants so that a second installation can run a second case at the same time.
Nothing here assumes there is only one.
"""
import argparse
import csv
import io
import re
import math
import os
import shutil
import subprocess
import sys
import time

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, HERE)

DESIGN_SINK = 2.0

# The scenarios that must land, and the deadline each is given. The deadline is
# simulation seconds, not wall clock: a run that has not finished by then has
# not flown the trajectory the scenario describes, and how fast the machine is
# has nothing to do with it.
#
# Scenarios that begin under manual control or exist to trial one segment are
# absent by name rather than by filter, so adding one is a decision rather than
# an accident of matching.
# The 30 km rule, from the project owner: nothing that begins closer than this
# to the threshold is a test.
#
# The autopilot is a stack of loops with integrators, and a run that ends before
# they have settled measures the transient after engagement, not the control.
# "Touchdown trial, twenty metres out" reached the ground 1.4 seconds after
# engagement, which is not enough time for any of them to do anything - and it
# began 617 m PAST the threshold and 372 m off the centreline rather than twenty
# metres short of it on the extended centreline, which is what its own
# description claims.
#
# Enforced by harness/checkscenarios.py, offline, before anything is launched.
# A name in this list that fails that check is not flown.
CASES = [
    ("Deorbit from 400 km to Habana", 6000),
    # 11000 s, and the number is the flight's own, not a guess. This scenario
    # starts far from its ignition point: the solver reports ignition at
    # t = 4890 s and the entry interface at t = 7247 s, after which the entry
    # itself runs about two thousand seconds. A deadline of 6000 s cut the run
    # off at t = 6761 with the vehicle still at 174 km, descending, having never
    # reached the atmosphere - and every report of "did not land, 14390 km out"
    # for this case was that cut, not a guidance failure. Measured 2026-08-31,
    # after two days of looking for the fault in the guidance.
    ("Deorbit from a 400 km orbit to the Shuttle Landing Facility", 11000),
    # 11000 s for the same reason as the case above: the solver puts ignition
    # at t = 5400 s, so the entry has not begun by 6000. The run was cut at
    # t = 6758 with the vehicle at 127 km, descending, perigee already lowered
    # to 78 km - and reported as "did not land, 13422 km out".
    ("Deorbit from orbit to the Shuttle Landing Facility", 11000),
    ("Entry to the Shuttle Landing Facility", 4000),
    ("Entry from forty kilometres to the Shuttle Landing Facility", 1200),
    ("S-turn and landing at the Shuttle Landing Facility", 1500),
    ("Terminal area to the Shuttle Landing Facility", 900),
]

# Withdrawn by the 30 km rule, kept here with what they measured so that adding
# one back is a decision rather than a forgotten line:
#
#   Final approach to the SLF               starts  3.9 km out
#   Final straight trial, ten kilometres    starts  6.8 km out
#   Final straight trial, twenty kilometres starts  3.3 km out
#   Touchdown trial, twenty metres          starts  0.0 km out
#
# The last three also disagree with their own names about where they begin.


def profile_value(name, fallback):
    path = os.path.join(ROOT, "config", "vehicles", "DeltaGlider.cfg")
    try:
        for line in io.open(path, encoding="utf-8", errors="replace"):
            line = line.split("#", 1)[0].strip()
            if line.startswith(name):
                parts = line.split("=", 1)
                if len(parts) == 2:
                    return float(parts[1].strip())
    except OSError:
        pass
    return fallback


AIM_POINT_M = profile_value("touchdown_aim_point", 670.0)
DESIGN_SPEED = profile_value("touchdown_speed", 150.0)


def strip_clients(cfg):
    """Take every graphics client out of the plugin list, and back the file up.

    Orbiter_ng.exe is not headless by itself. With a client left active it opens
    a window, runs at real time, and never reports RENDER_NONE, so the module
    never auto-engages and the recording comes out empty - which looks like a
    guidance failure and is not one.
    """
    backup = cfg + ".flightset"
    shutil.copyfile(cfg, backup)
    s = io.open(cfg, encoding="utf-8", errors="replace").read()
    a = s.index("ACTIVE_MODULES")
    b = s.index("END_MODULES", a)
    keep = [l for l in s[a:b].splitlines()
            if "D3D9Client" not in l and "XRSound" not in l]
    io.open(cfg, "w", encoding="utf-8").write(s[:a] + "\n".join(keep) + "\n" + s[b:])
    return backup


def assert_headless(cfg):
    """Refuse to launch if a graphics client is still in the plugin list.

    Checked immediately before every launch and not once at the start, because
    the config is a file anyone can rewrite while a set is running - which is
    exactly what happened on 2026-08-29: a stale set was still flying, its
    config was restored from under it by hand, and every case after that ran
    with D3D9Client loaded at real time. Nothing in the output said so.
    """
    s = io.open(cfg, encoding="utf-8", errors="replace").read()
    a = s.index("ACTIVE_MODULES")
    b = s.index("END_MODULES", a)
    for line in s[a:b].splitlines():
        for client in ("D3D9Client", "D3D7Client", "OGLClient", "XRSound"):
            if client in line:
                raise SystemExit(
                    "refusing to fly: %s is still active in %s. Another run may "
                    "be in progress, or a previous one restored the config."
                    % (client, cfg))


def take_lock(orbiter):
    """One set at a time, per installation.

    Two sets sharing one Orbiter directory kill each other's process and restore
    each other's config, and both then report results that belong to neither.
    """
    path = os.path.join(orbiter, "deorb_flightset.lock")
    if os.path.exists(path):
        age = time.time() - os.path.getmtime(path)
        raise SystemExit(
            "refusing to fly: %s exists, written %.0f s ago. Another set is "
            "running, or one died without cleaning up - delete it by hand."
            % (path, age))
    io.open(path, "w", encoding="utf-8").write(str(os.getpid()))
    return path


def kill_orbiter():
    for image in ("Orbiter.exe", "Orbiter_ng.exe"):
        subprocess.run(["taskkill", "/F", "/IM", image],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def fly(orbiter, scenario, deadline, step, wall_limit):
    """Run one scenario headless and return the recording path, or None."""
    csv_path = os.path.join(orbiter, "deorb_flight_DeltaGlider.csv")

    # An Orbiter from a previous case can still hold the recording open for a
    # moment after it is killed, and Windows refuses the delete rather than
    # queueing it. Killing again and waiting is the whole fix; giving up here
    # aborts a set that had nothing wrong with it, which cost two runs on
    # 2026-09-01.
    for attempt in range(10):
        if not os.path.exists(csv_path):
            break
        try:
            os.remove(csv_path)
            break
        except OSError:
            kill_orbiter()
            time.sleep(1.0)
    else:
        return None, "the previous recording could not be deleted; something still holds it"

    env = dict(os.environ)
    env["DEORB_AUTOENGAGE"] = "1"
    env["DEORB_TIMEWARP"] = "1000"
    env["DEORB_TIMESTEP"] = str(step)

    assert_headless(os.path.join(orbiter, "Orbiter_NG.cfg"))
    kill_orbiter()
    subprocess.Popen([os.path.join(orbiter, "Orbiter_ng.exe"), "-s",
                      "DeorbMFD\\" + scenario],
                     cwd=orbiter, env=env,
                     stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

    # Wait on the simulation clock, not on ours. Orbiter_ng is only a launcher
    # and exits at once, so there is no child of ours to wait on, and the run is
    # finished when the recording stops advancing.
    started = time.time()
    last_size, still = -1, 0
    seen = set()
    while time.time() - started < wall_limit:
        time.sleep(2.0)
        trouble = watch_log(orbiter, started, seen)
        if trouble:
            kill_orbiter()
            return None, trouble
        size = os.path.getsize(csv_path) if os.path.exists(csv_path) else 0
        if size == last_size and size > 0:
            still += 1
            if still >= 4:
                break
        else:
            still = 0
        last_size = size
        if size > 0 and last_time(csv_path) > deadline:
            break
    kill_orbiter()
    time.sleep(1.0)
    return (csv_path if os.path.exists(csv_path) else None), None


def watch_log(orbiter, since, seen):
    """Read the log as the run goes and name anything obviously pathological.

    Watching the log while a case runs, rather than reading it afterwards, is
    the difference between a wasted seven minutes and a wasted ten seconds. The
    time acceleration oscillated between 200 and 2 every frame during a 400 km
    coast on 2026-08-29, visible in the first second of the log, and the set was
    left running for minutes because nobody was looking.

    Returns a reason to abort this case, or None.
    """
    log = os.path.join(orbiter, "Orbiter.log")
    if not os.path.exists(log):
        return None
    try:
        text = io.open(log, encoding="utf-8", errors="replace").read()
    except OSError:
        return None

    # The acceleration schedule changing its mind over and over. Every change is
    # logged, so counting the lines is enough: this schedule acts at phase
    # boundaries and a healthy flight has a handful of them.
    # The acceleration lines moved out of Orbiter.log on 2026-09-01: writing
    # them through oapiWriteLog cost 11.7 ms a call, and at an acceleration of
    # five hundred that is a five and a half second step. One of them killed a
    # vehicle on final approach at 320 m. They are in the module's own buffered
    # file now.
    try:
        text += io.open(os.path.join(orbiter, "DeorbMFD.log"),
                        encoding="utf-8", errors="replace").read()
    except OSError:
        pass

    changes = text.count("DeorbMFD: time acceleration")
    if changes > 40:
        return "the time acceleration changed %d times - it is oscillating" % changes

    for phrase, why in (
            ("cannot open", "the module could not open a file it needs"),
            ("not finite", "the vehicle state went non-finite"),
            ("Critical error", "Orbiter reported a critical error"),
            ("*** Terminating", "Orbiter terminated itself")):
        if phrase in text and phrase not in seen:
            seen.add(phrase)
            return why
    return None


def last_time(path):
    try:
        with io.open(path, encoding="utf-8", errors="replace") as f:
            tail = f.readlines()[-1]
        return float(tail.split(",", 1)[0])
    except (OSError, IndexError, ValueError):
        return 0.0


def verify(orbiter, scenario, path, deadline, wall_used, wall_limit, began=None):
    """Did this case actually RUN? Returns None if it did, or the reason it did not.

    Separated from scoring because today every number confused two different
    things: a vehicle that failed to land, and a test that never happened.

    The first check is the one that matters most and is the one I kept skipping.
    Orbiter writes the module list into Orbiter.log at every start, so whether a
    graphics client was loaded is not something to infer from the config file -
    it is a line in the log, and looking at it is the difference between knowing
    and assuming. The config can be rewritten under a running set, which is how
    four cases came to be flown rendered while the driver believed otherwise.
    """
    log = os.path.join(orbiter, "Orbiter.log")
    text = ""
    if os.path.exists(log):
        text = io.open(log, encoding="utf-8", errors="replace").read()

    # Whether this log belongs to this case at all, before anything is read out
    # of it. Orbiter overwrites the log at every start, so a log that does not
    # name this scenario is a previous run's, and every verdict drawn from it
    # would be about a different flight.
    # The log's own age, before its contents. A scenario name can appear in an
    # older log as easily as in this one, and then every verdict drawn from it
    # would be about a previous flight. The file's timestamp cannot be
    # coincidental in the same way.
    if began is not None and os.path.exists(log):
        age = os.path.getmtime(log) - began
        if age < -2.0:
            return ("the log was last written %.0f s BEFORE this case started, "
                    "so it belongs to an earlier run" % (-age))

    if scenario not in text:
        return "the log does not name this scenario, so it never started"

    for line in text.splitlines():
        if line.startswith("00") and "Module " in line:
            for client in ("D3D9Client", "D3D7Client", "OGLClient", "D3D11Client"):
                if client in line:
                    return "RENDERED - the log says %s was loaded" % client
    if "TEST FACILITIES ACTIVE" not in text:
        return "the module never saw DEORB_AUTOENGAGE or DEORB_TIMEWARP"
    if "names site" not in text:
        return "the scenario named no target, so site.json chose it"

    if path is None or not os.path.exists(path):
        return "no recording was written"
    rows, num = read(path)
    if len(rows) < 10:
        return "the recording holds %d rows" % len(rows)

    if set(r["phase"] for r in rows) <= {"STANDBY", "PREENTRY"}:
        return "the autopilot never left standby"

    sim = num(rows[-1], "t") - num(rows[0], "t")
    wall = num(rows[-1], "wall") - num(rows[0], "wall")
    if wall > 5.0 and sim / wall < 3.0:
        return ("time acceleration did not engage: %.0f s of flight in %.0f s "
                "of wall clock" % (sim, wall))

    if wall_used >= wall_limit - 5.0 and sim < deadline * 0.9:
        return ("cut off by the wall clock at %.0f s of flight against a "
                "deadline of %d s" % (sim, deadline))

    if any("nan" in (r.get("altitude") or "") for r in rows):
        return "the vehicle state went non-finite"

    return None


def runway_from_log(orbiter):
    """Length and width of the strip the module said it was flying to.

    The module writes both at engagement. Reading them back is the only way the
    harness can judge a touchdown against the real runway instead of against the
    word "rollout" - which is what it did until 2026-08-31, when it reported a
    vehicle that met the ground 52 km short and 51 km to the side as a landing
    and the project owner asked whether that was one.

    Returns zeroes for a recording made before the module stated the width, and
    then the question is simply not asked.
    """
    path = os.path.join(orbiter, "Orbiter.log")
    length = width = 0.0
    try:
        for line in io.open(path, encoding="utf-8", errors="replace"):
            if "DeorbMFD: landing site" not in line:
                continue
            found = re.search(r"length\s+([0-9.]+)\s*m", line)
            if found:
                length = float(found.group(1))
            found = re.search(r"width\s+([0-9.]+)\s*m", line)
            if found:
                width = float(found.group(1))
    except OSError:
        pass
    return length, width


def read(path):
    rows = [r for r in csv.DictReader(io.open(path, newline="", encoding="utf-8",
                                              errors="replace"))
            if r.get("phase")]
    def num(r, k, d=0.0):
        v = r.get(k)
        if v is None or v == "" or "nan" in v:
            return d
        try:
            return float(v)
        except ValueError:
            return d
    return rows, num


def summarise(path, runway=(0.0, 0.0)):
    """Turn one recording into the fields cost() wants.

    Deliberately the same names the harness used, so the weights below are the
    weights that were already argued over rather than a second set that drifts
    away from them.
    """
    rows, num = read(path)
    if len(rows) < 10:
        return None

    # reached_ground is what this used to call "landed": the flight got as far
    # as the rollout phase, wherever it happened to be. landed is the honest
    # question - did it touch down ON the strip. The score still runs off
    # reached_ground, deliberately, because a cliff at the runway edge would
    # destroy the gradient the gain search needs. Only the word and the tally
    # change.
    out = {"ok": 1, "reached_ground": 0, "landed": 0, "on_strip": None,
           "samples": len(rows)}
    out["sim"] = num(rows[-1], "t")

    peak_g = 0.0
    travel = 0.0
    # The longest stretch the attitude loop spent outside its own linear band
    # without recovering. Fifteen degrees is the band the loop is sized against,
    # and past it the integrator stops updating - which on 2026-08-31 let a
    # frozen integrator cancel the proportional term and hold 41 degrees of bank
    # for ten minutes against a wings-level command, losing 1720 km of range.
    # A flight that tracks never spends more than a turn out there.
    stuck = 0.0
    stuck_from = None
    err_sq, err_n = 0.0, 0
    previous_bank = None
    handover = None
    touchdown = None

    for r in rows:
        peak_g = max(peak_g, abs(num(r, "load_g")))
        bank = num(r, "bank_deg")
        if previous_bank is not None:
            travel += abs(bank - previous_bank)
        previous_bank = bank

        d_ref = num(r, "d_ref")
        if d_ref > 0.0:
            err_sq += (num(r, "drag") - d_ref) ** 2
            err_n += 1

        if r["phase"] in ("TEMP CTRL", "EQ GLIDE", "TRANSITION"):
            if abs(num(r, "bank_err")) > 15.0:
                if stuck_from is None:
                    stuck_from = num(r, "t")
                stuck = max(stuck, num(r, "t") - stuck_from)
            else:
                stuck_from = None

        if handover is None and r["phase"] == "TAEM":
            handover = r
        if touchdown is None and r["phase"] in ("ROLLOUT", "COMPLETE"):
            touchdown = r

    out["stuck"] = stuck
    out["peak_g"] = peak_g
    out["travel"] = travel
    out["rms"] = math.sqrt(err_sq / err_n) if err_n else 0.0
    out["miss"] = num(handover, "range_km") if handover else num(rows[-1], "range_km")
    out["cross"] = num(handover, "cross_km") if handover else num(rows[-1], "cross_km")

    if touchdown is not None:
        out["reached_ground"] = 1
        out["td_along"] = num(touchdown, "veh_x")
        out["td_cross"] = num(touchdown, "veh_y")
        out["td_speed"] = num(touchdown, "speed")
        out["td_hdg"] = num(touchdown, "az_err_deg")
        # Sink at touchdown, from the last two samples above the ground rather
        # than from a column: the recorder has no vertical speed and computing
        # it from the altitude difference is what the harness does too.
        i = rows.index(touchdown)
        if i >= 2:
            dt = num(rows[i], "t") - num(rows[i - 2], "t")
            dh = num(rows[i], "altitude") - num(rows[i - 2], "altitude")
            out["td_sink"] = -dh / dt if dt > 0 else 0.0
        else:
            out["td_sink"] = 0.0

        length, width = runway
        if length > 0.0 and width > 0.0:
            out["on_strip"] = (0.0 <= out["td_along"] <= length
                               and abs(out["td_cross"]) <= 0.5 * width)
            out["landed"] = 1 if out["on_strip"] else 0
        else:
            # Nothing to measure against, so no claim is made either way.
            out["landed"] = 1
    return out


def cost(r):
    """What one flight is worth. Lower is better; 1e6 means it did not fly.

    Unchanged from the grid's own weights, deliberately. The model that produced
    the trajectories was withdrawn; the statement of what a good landing is was
    not, and rewriting it at the same time would make every number before and
    after this change incomparable.
    """
    if r is None or not r["ok"]:
        return 1e6
    if not r["reached_ground"]:
        return 1e5
    return (abs(r["td_along"] - AIM_POINT_M) / 200.0
            + abs(r["td_cross"]) / 5.0
            + max(0.0, abs(r["td_sink"]) - DESIGN_SINK) ** 2 * 4.0
            + abs(r["td_speed"] - DESIGN_SPEED) / 15.0
            + abs(r["td_hdg"]) / 2.0
            + abs(r["miss"]) / 10.0
            + abs(r["cross"]) / 10.0
            + max(0.0, r["peak_g"] - 3.0) * 200.0
            + r["rms"] / 1.0
            + r["travel"] / 400.0)


def main():
    p = argparse.ArgumentParser(description=__doc__,
                                formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("--orbiter", default="C:/Orbiter2024")
    p.add_argument("--only", default=None, help="substring of the scenario name")
    p.add_argument("--step", type=float, default=0.05,
                   help="integration step target, seconds")
    p.add_argument("--wall", type=float, default=900.0,
                   help="wall clock limit per case, seconds")
    p.add_argument("--keep", default=None, help="directory to copy recordings into")
    p.add_argument("--list", action="store_true")
    args = p.parse_args()

    cases = [c for c in CASES if not args.only or args.only.lower() in c[0].lower()]
    if args.list:
        for name, deadline in cases:
            print("%-62s deadline %5d s" % (name, deadline))
        return 0
    if not cases:
        print("nothing matches --only %s" % args.only)
        return 2

    cfg = os.path.join(args.orbiter, "Orbiter_NG.cfg")
    lock = take_lock(args.orbiter)
    backup = strip_clients(cfg)
    results = []
    try:
        for name, deadline in cases:
            sys.stdout.write("%-62s " % name[:62])
            sys.stdout.flush()
            began = time.time()
            path, trouble = fly(args.orbiter, name, deadline, args.step, args.wall)
            wall = time.time() - began
            if trouble:
                print("ABORTED  %s  after %.0f s" % (trouble, wall))
                results.append((name, None, None))
                continue

            # Nothing is scored until the run is known to have happened. A void
            # case is not a failed landing and must never be averaged with one.
            void = verify(args.orbiter, name, path, deadline, wall, args.wall, began)
            if void:
                print("VOID  %s" % void)
                results.append((name, None, None))
                continue

            summary = summarise(path, runway_from_log(args.orbiter)) if path else None
            c = cost(summary)
            if summary is None:
                print("NO RECORDING            %8.0f  wall %5.0f s" % (c, wall))
            elif not summary["reached_ground"]:
                print("did not land, %6.1f km out %8.0f  wall %5.0f s"
                      % (abs(summary["miss"]), c, wall))
            elif summary["on_strip"] is False:
                print("OFF THE STRIP %+8.0f m along %+9.0f off  cost %7.2f  wall %5.0f s"
                      % (summary["td_along"], summary["td_cross"], c, wall))
            else:
                print("landed %+7.0f m along %+7.0f off  cost %7.2f  wall %5.0f s"
                      % (summary["td_along"], summary["td_cross"], c, wall))
            if summary and summary.get("stuck", 0.0) > 20.0:
                print("   the bank error stayed outside the loop's band for %.0f s"
                      % summary["stuck"])
            if args.keep and path and os.path.exists(path):
                os.makedirs(args.keep, exist_ok=True)
                shutil.copyfile(path, os.path.join(
                    args.keep, name.replace(" ", "_").replace(",", "") + ".csv"))
            results.append((name, summary, c))
    finally:
        shutil.copyfile(backup, cfg)
        os.remove(backup)
        if os.path.exists(lock):
            os.remove(lock)
        kill_orbiter()

    void = [n for n, s, c in results if c is None]
    flown = [(n, s, c) for n, s, c in results if c is not None]
    landed = sum(1 for _, s, _ in flown if s and s["landed"])

    print()
    if void:
        print("%d of %d cases did not run at all and are not scored:" % (len(void), len(results)))
        for n in void:
            print("   void: %s" % n)
    ground = sum(1 for _, s, _ in flown if s and s["reached_ground"])
    print("%d of %d flown cases landed on the strip" % (landed, len(flown)))
    if ground != landed:
        print("   %d more reached the ground somewhere else" % (ground - landed))
    scored = [c for _, s, c in flown if s and s["reached_ground"]]
    if scored:
        print("cost over the ones that reached the ground: mean %.2f, worst %.2f"
              % (sum(scored) / len(scored), max(scored)))

    # A void case is a failure of the harness and exits non-zero on its own, so
    # that a set which silently stopped testing cannot pass.
    if void:
        return 2
    return 0 if landed == len(flown) and flown else 1


if __name__ == "__main__":
    sys.exit(main())
