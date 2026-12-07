# Q-LOD2-Both-PkR

| Match | Role | Partner | Replaces |
|---|---|---|---|
| Q | 2 (second tipper), then both ends | should do the first tip; it waits at most 6 s | Loading-Solo, Loading-Xtra |

**Summary**
1. At Loading shot 1 it waits up to 6 s for the partner's first tip, then shoots. **Fallback: shoot anyway.**
2. Top flower cycle.
3. Crosses for the Left flower and checks there.
   - **Up:** shoots at Tilt check and checks again.
     - **Still up:** retries with garden pollen.
     Then parks right.
   - **Tipped:** shoots from Flower lane, then parks right.

## Moves (`build.py` `lod2_both`)
```
start loading
preload loadingShot1 waitForPartner 6000 (fallback: shoot anyway)
topFlowerCycle from loadingShot1
cross toGarden
harvest leftFlower from gardenLane
tipCheck here
  up:     shootAt tiltCheck from leftFlower (flower up)
          tipCheck afterShot
            up:     retry gardenCorner
          park right from tiltCheck        (h90 via 30,60; 24,92)
  tipped: cross toLoadingShot h-180 ; shoot
          park right from flowerLane       (h-180 via 26.5,94)
```

## Check (`check.py`, 2026-12-06)
Passes every rule: 4 runs, expected 21.2–**29.1 s**, worst case 35.0 s.
- **Tight on time** in the retry run. If the partner is late, the 6 s wait comes on top of that.
- **Decision for you:** the fallback after the wait. "Shoot anyway" is the simplest choice; the other is to go and
  do the first tip ourselves.
