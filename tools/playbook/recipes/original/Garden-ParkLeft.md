# Garden-ParkLeft → proposed `Q-GDN1-Solo-PkL`

| Match | Role | Partner | Locked |
|---|---|---|---|
| Q | 1 (first tipper), both ends | none needed | no |

**Summary:** the same as Garden-Solo, but every branch parks at Park left.

## Moves
```
start garden
preload gardenClose
harvest gardenCorner
tipCheck tiltCheck remember "Flower Full"
  up:     shoot
          harvest leftFlower from tiltCheck
          cross toLoading from leftFlower
  tipped: cross toLoading from tiltCheck
topFlowerCycle creep 500
if "Flower Full":
  cross toGarden
  harvest leftFlower from gardenLane
  tipCheck here
    up:     park left                      (flower up 1000 ms into the drive)
    tipped: cross toLoadingShot h90
            shoot
            park left
else:
  park left
```

## Tuned values
- `cross toLoading from leftFlower`: the Flower lane leg is max60.
- `park left` from Left flower: `goto [Park left](15,120,h-90) via 47,49.5;38.5,125.5 t3000`. Its first via point is
  next to the hive leg foot, so check the footprint in the planner.
- `cross toLoadingShot` from Left flower: via 36.5,47.5.
- `park left` from Flower lane: `goto (h90) max40 t2000`.
- `park left` from Top flower Shot: `goto (h0) via 49,118.5 max40 t4000`.

## Rule breaks (`check.py`, 2026-12-06)
- **B1 (tipped, then up):** parks carrying the Left flower pollen. OK for a qualifier only.
- **H1 (up):** the second Tilt check shot is not checked before the robot leaves.
- **S1:** the creep into Top flower runs alongside the shoot.
- **T1:** Garden corner t1500, Left flower t2500 from Garden lane, Top flower t1000.
- **T2:** the Top flower Shot back-out t500 (borderline).
- **F2:** the Left flower approaches end 6–8° off square (minor).
- **N1:** name.
