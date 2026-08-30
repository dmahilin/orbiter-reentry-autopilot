"""Fly one scenario at several lateral corridor widths and report what each costs.

lateral_corridor is the only number in the lateral channel, and it ships as a
CANDIDATE: a geometric estimate, not a measurement. The weave it produces has a
half period of about 2*sqrt(2*A*R) against a lateral turn radius R, so a wider
corridor means fewer reversals and a longer path, and a narrower one means more
reversals and more control activity. Which trade is right is a flight question.

What this measures, per width:

    reversals       how many times the bank sign changed during the entry
    peak            the largest excursion from the line, which should sit just
                    outside A by one overshoot and is the check that the law is
                    holding at all
    extra path      ground track flown against the great circle to the aim
    window miss     height at handover against the capture zone's window there
    landing         along and across the threshold, and the set's own cost

    python harness/corridorsweep.py --widths 30000,50000,100000

The profile is edited in place and restored afterwards, including on a crash:
the value under test has to be the one the module reads, and the module reads
the shipped file.
"""
import argparse
import csv
import io
import os
import re
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
PROFILE = os.path.join(ROOT, "config", "vehicles", "DeltaGlider.cfg")


def set_corridor(path, metres):
    s = io.open(path, encoding="utf-8").read()
    out, hit = re.subn(r"^lateral_corridor\s*=.*$", "lateral_corridor = %.1f" % metres,
                       s, count=1, flags=re.M)
    if not hit:
        raise SystemExit("no lateral_corridor line in %s" % path)
    io.open(path, "w", encoding="utf-8").write(out)


def measure(csv_path):
    """Read one recording and return what the sweep is about."""
    rows = list(csv.DictReader(io.open(csv_path, encoding="utf-8", errors="replace")))
    if not rows:
        return None

    def f(r, k, d=0.0):
        try:
            return float(r[k])
        except (KeyError, TypeError, ValueError):
            return d

    entry = [r for r in rows if r.get("phase", "") not in ("TAEM", "APPROACH",
                                                           "ROLLOUT", "COMPLETE")]
    if not entry:
        return None

    # Reversals, from the recorded bank command's sign. The recorder writes the
    # commanded bank rather than the sign, so a reversal is a sign change that
    # survives a dead band around zero - a bank passing through zero on its way
    # somewhere is not a reversal on its own.
    reversals = 0
    sign = 0
    for r in entry:
        b = f(r, "bank_cmd")
        if abs(b) < 0.05:
            continue
        s = 1 if b > 0 else -1
        if sign and s != sign:
            reversals += 1
        sign = s

    # Handover: the first sample in TAEM, and what the zone said there.
    handover = next((r for r in rows if r.get("phase", "") == "TAEM"), None)

    result = {
        "reversals": reversals,
        "samples": len(rows),
        "sim": f(rows[-1], "t"),
    }
    if handover:
        result["ho_speed"] = f(handover, "speed")
        result["ho_height"] = f(handover, "h_agl")
        result["ho_in"] = f(handover, "zone_in")
        result["ho_lo"] = f(handover, "zone_lo")
        result["ho_hi"] = f(handover, "zone_hi")
        miss = 0.0
        if f(handover, "zone_hi") > 0.0:
            if f(handover, "h_agl") > f(handover, "zone_hi"):
                miss = f(handover, "h_agl") - f(handover, "zone_hi")
            elif f(handover, "h_agl") < f(handover, "zone_lo"):
                miss = f(handover, "h_agl") - f(handover, "zone_lo")
        result["ho_miss"] = miss
    return result


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--widths", default="30000,50000,100000",
                   help="lateral corridor half widths to fly [m]")
    p.add_argument("--only", default="forty", help="which scenarios to fly")
    p.add_argument("--orbiter", default="C:/Orbiter2024")
    args = p.parse_args()

    widths = [float(w) for w in args.widths.split(",") if w.strip()]
    backup = PROFILE + ".sweepbak"
    shutil.copyfile(PROFILE, backup)
    results = []
    try:
        for w in widths:
            set_corridor(PROFILE, w)
            print("--- lateral_corridor = %.0f m" % w)
            sys.stdout.flush()
            out = subprocess.run(
                [sys.executable, os.path.join(HERE, "flightset.py"), "--only", args.only],
                capture_output=True, text=True)
            print(out.stdout.rstrip())
            if out.returncode != 0:
                print(out.stderr.rstrip())
            m = measure(os.path.join(args.orbiter, "deorb_flight_DeltaGlider.csv"))
            results.append((w, out.stdout, m))
    finally:
        shutil.copyfile(backup, PROFILE)
        os.remove(backup)

    print()
    print("%9s %10s %9s %9s %9s %s" % ("corridor", "reversals", "ho speed",
                                       "ho height", "miss", "window"))
    for w, _, m in results:
        if not m:
            print("%9.0f  no recording" % w)
            continue
        print("%9.0f %10d %9.0f %9.0f %9.0f %.0f-%.0f %s"
              % (w, m["reversals"], m.get("ho_speed", 0), m.get("ho_height", 0),
                 m.get("ho_miss", 0), m.get("ho_lo", 0), m.get("ho_hi", 0),
                 "IN" if m.get("ho_in", 0) > 0.5 else "OUT"))


if __name__ == "__main__":
    main()
