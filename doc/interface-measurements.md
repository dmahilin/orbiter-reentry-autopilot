# What the entry actually hands over, measured

Two flights, two different failures, and one cause underneath both.

## The correction that had to come first

`deorb_entrysim --range` is in KILOMETRES. Three diagnostic runs made on
2026-08-28 passed metres, so they simulated an entry 8.2 million kilometres out
and produced trajectories that mean nothing. Everything derived from those runs
is withdrawn, specifically the claim that the approach choice went live 154 km
from the runway.

`harness/sweep.py` passes the units correctly, so every SCORE quoted on this
day stands: 23.2 baseline, 582.8 choosing at the footprint boundary, 1028.3
choosing at the first opportunity, 243.1 with the terminal allowance following
the chosen turn, 244.2 with the reachability ratchet left ungated. The scores
were right; one of the explanations attached to them was not.

## The reachability test is not slightly miscalibrated

Grid worst case, 8200 km, no crossrange, fpa -1.0, 13100 kg, shipped gains:

    t=222   6554 km to go   mask 15 -> 11
    t=223   6546 km to go   mask 11 -> 3
    t=226   6522 km to go   mask  3 -> 2
    t=234   6466 km to go   mask  2 -> 0

All four approaches are declared out of reach within twelve seconds, six and a
half thousand kilometres out, on a flight that goes on to land 1477 m along the
runway and 417 m off the centreline. The test is not off by a margin that could
be trimmed; it is answering a different question from the one it is being asked.

It compares an approach's ground track to the runway against the footprint's
minRange, and at 7550 m/s the steepest profile this vehicle can hold still flies
further than the range remaining. That is a true statement about the reference
profile and a false one about the vehicle, which reaches the field by holding a
scale the footprint's endpoints do not describe.

## What the interface actually looks like

Same case, at the handover:

| | |
| --- | --- |
| fired on | speed, 700 m/s, the taem_velocity in the profile |
| range still to go | 176.3 km |
| range the terminal wants | about 16 km - the entry arrives 160.2 km long |
| crossrange still to fly | -174.1 km |
| vehicle | 32327 m, 700 m/s, energy height 57266 m |
| the landing glide slope wants | 63424 m - the vehicle is 31.1 km BELOW it |
| what the terminal regulates wants | 29475 m - the vehicle is 2.9 km above it |
| the two references, at that range | 33.9 km apart |

And on the Habana deorbit of the same day the same interface produced the
opposite error: the handover fired on RANGE at 82.4 km with the vehicle 12.6 km
ABOVE the reference the terminal regulates.

## Why picking one of the two curves cannot be the fix

`consumedRangeFrom` places the handover by inverting `referenceAltitude`, the
landing glide slope. `TaemTerminal` regulates `referenceSplitAltitude` until
that slope is captured. They are not two estimates of one quantity:

    range to go      referenceAltitude      referenceSplitAltitude
      8200 km            2 983 829 m                 66 931 m
      1225 km              445 192 m                 49 972 m
       176 km               63 424 m                 29 475 m
        23 km                7 722 m                  6 878 m

The glide slope is a straight line through the aim point. Extrapolated to the
entry it asserts a height of two thousand nine hundred kilometres, and the
energy line built on top of it inherits that. Neither curve is a statement about
where a vehicle at 7550 m/s should be, and the entry has been placing its
handover by inverting one of them.

So the interface has to be a STATE that both phases are built to - a height, a
speed, a range and a crossrange - rather than a range one phase derives by
inverting a curve belonging to the other. That is the next change.
