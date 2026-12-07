# Garden-Solo → proposed `Q-GDN1-Solo-Pk?` (choose one park)

| Match | Role | Partner | Locked |
|---|---|---|---|
| Q | 1 (first tipper), both ends | none needed | yes (template) |

**Summary**
1. Starts at the garden end and shoots the preload into the garden side.
2. Collects garden pollen and tip-checks at Tilt check.
   - **Up** (the first tip didn't happen): shoots again, then takes Left flower pollen on the way across.
   - **Tipped:** crosses straight away and remembers that the Left flower was skipped.
3. At the loading end, a Top flower cycle.
4. If the Left flower was skipped, it goes back for it and checks the hive again:
   - **Up:** parks carrying the pollen.
   - **Tipped:** shoots it from Flower lane, then parks.

## Moves
```
start garden
preload gardenClose
harvest gardenCorner                       (from Garden close)
tipCheck tiltCheck remember "Flower Full"  (from Garden corner)
  up:     shoot
          harvest leftFlower from tiltCheck
          cross toLoading from leftFlower
  tipped: cross toLoading from tiltCheck
topFlowerCycle creep 1000
if "Flower Full":
  cross toGarden
  harvest leftFlower from gardenLane
  tipCheck here
    up:     park right                     (flower up 1000 ms into the drive)
    tipped: cross toLoadingShot h90
            shoot
            park mid
else:
  park left
```

## Tuned values (differ from the move defaults)
- `cross toLoading from leftFlower`: the Flower lane leg is max55.
- `topFlowerCycle`: creep wait 1000 ms (the other Garden plans use 500).
- `cross toGarden`: Garden lane t3500 (changed in the planner 2026-12-06; default 3000).
- `park right` from Left flower: `goto [Park right](13,96.5,h-90) via 21.5,54 t3000` (no speed cap).
- `park mid` from Flower lane: `goto [Park Mid](15,110,h90) max40 t2000`.
- `park left` from Top flower Shot: `goto [Park left](15,120,h0) via 49,118.5 max40 t4000`.

## Rule breaks (`check.py`, 2026-12-06)
- **K1:** three different parks (left / right / Mid). Pick one; the name needs it.
- **K2:** Park Mid straddles both halves of the loading zone.
- **B1 (tipped, then up):** parks carrying the Left flower pollen. OK for a qualifier only.
- **H1 (up):** the second Tilt check shot is not checked before the robot leaves the garden end.
- **S1:** the creep into Top flower runs alongside the shoot, which may pin it.
- **T1:**
  - Garden corner t1500 (about 0.3 s expected)
  - Left flower t2500 from Garden lane
  - Top flower t1000 (about 0.3 s)
- **T2:** the Top flower Shot back-out t500 is about 0.3 s expected. That's borderline, probably fine.
- **F2:** the Left flower approaches end 6–8° off square (minor).
- **N1:** name.

## Notes
ParkLeft and SLOW are this plan with a single park. Once the parks are unified, Solo duplicates one of them.
