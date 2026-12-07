# Loading-Solo → proposed `Q-LOD2-Both-PkR`

| Match | Role | Partner | Locked |
|---|---|---|---|
| Q | 2 (second tipper), then both ends | **must** do the first tip (the wait never times out) | yes |

**Summary**
1. Starts at the loading wall and waits for the first tip, then shoots the loading side.
2. Does a Top flower cycle.
3. Crosses to the garden end for the Left flower and checks the hive there.
   - **Up** (the garden side needs a tip): shoots at Tilt check, collects garden pollen, shoots again, parks right.
   - **Tipped:** returns to Flower lane, shoots, parks Mid.

## Moves
```
start loading
preload loadingShot1                       (waitForPartner timeout 0: see W1)
topFlowerCycle from loadingShot1
cross toGarden
harvest leftFlower from gardenLane
tipCheck here
  up:     shootAt tiltCheck                (h-90 t3000, flower up before the shot)
          harvest gardenCorner from tiltCheck
          shootAt tiltCheck                (h100 via 19.5,14 max40 t1500)
          park right                       (h100 t2500)
  tipped: cross toLoadingShot h-180
          shoot
          park mid                         (h-180 max50 t2000)
```

## Tuned values
- `topFlowerCycle from loadingShot1`: as the default.
- The second `shootAt tiltCheck`: `goto [Tilt check](24,24,h100) via 19.5,14 max40 t1500`.
- `park right` from Tilt check: `goto [Park right](13,96.5,h100) t2500` (no via, no speed cap).
- `park mid` from Flower lane: `goto [Park Mid](15,110,h-180) max50 t2000`.

## Rule breaks (`check.py`, 2026-12-06)
- **W1:** `waitHiveUp` has no timeout. With no partner first tip, nothing happens all auto, so it isn't really "solo".
- **K1:** the parks differ (right / Mid).
- **K2:** Park Mid straddles the loading-zone halves.
- **H1 (up):** the second Tilt check shot is not checked before parking.
- **T1:** Top flower t3000 (about 0.6 s expected), Left flower t2500, Garden corner t1500.
- **F2:** the Left flower approach is 6° off square (minor).
- **N1:** name.

## Notes
Loading-Xtra (deleted in the working tree on 2026-12-06) was this plan with Park right on both branches.
