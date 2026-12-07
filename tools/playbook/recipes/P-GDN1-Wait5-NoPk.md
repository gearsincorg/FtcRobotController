# P-GDN1-Wait5-NoPk

| Match | Role | Partner | Replaces |
|---|---|---|---|
| P | 1 (first tipper only if the partner hasn't), both ends | expected to do the first tip in the first 5 s | Garden-Wait_Playoff |

**Summary**
1. Waits at Tilt check for 5 s, then tip-checks.
   - **Up** (the partner didn't tip): shoots the preload, then goes straight to the garden corner for more pollen
     and takes it across. There is no check after this shot (H1 is optional), as in the original.
   - **Tipped:** keeps the preload.
2. Crosses on the x 32 lane, from wherever it is (Tilt check or the garden corner), then does a full Top flower
   cycle. The lane replaces the old sweep, whose timeout was too short.
3. Returns for the Left flower and checks at Left flower.
   - **Up:** shoots it into the garden side and checks again.
   - **Tipped:** shoots it from Flower lane.

A playoff plan: no park, and it never ends carrying pollen.

## Moves (`build.py` `gdn1_wait5`)
```
start garden
goto Tilt check h-90 max55
wait 5000
tipCheck here
  up:     shoot                            (plain: S2; the old plan used a 1500 ms minimum here)
          afterGardenShot check=no
          harvest gardenCorner from tiltCheck
          cross toLoading from gardenCorner
  tipped: (keep the preload)
          cross toLoading from tiltCheck
          (the crossing is in each branch, V1: its vias are fitted to that branch's start)
topFlowerCycle from topFlowerShot
cross toGarden
harvest leftFlower from gardenLane
tipCheck here
  up:     shootAt tiltCheck from leftFlower (flower up) ; tipCheck afterShot {}
  tipped: cross toLoadingShot h90 ; shoot
park none
```

## Check (`check.py`, 2026-12-06)
Passes every rule: 6 runs, expected 20.7–25.9 s, worst case 31.7 s. With one check at the start, as in the
original, the longest run is 3.4 s shorter than with the check-and-retry version.
