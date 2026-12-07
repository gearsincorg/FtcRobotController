# Garden-SLOW → proposed `Q-GDN1-Solo-PkR`

| Match | Role | Partner | Locked |
|---|---|---|---|
| Q | 1 (first tipper), both ends | none needed | no |

**Summary:** the same as Garden-Solo, but every branch parks at Park right. Despite its name it is **not** slower:
its timings match ParkLeft (creep 500, Flower lane max60). Garden-Solo, with creep 1000, is the slower one.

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
    up:     park right                     (flower up 1000 ms into the drive)
    tipped: cross toLoadingShot h90
            shoot
            park right
else:
  park right
```

## Tuned values
- `cross toLoading from leftFlower`: the Flower lane leg is max60.
- `park right` from Left flower: `goto [Park right](13,96.5,h-90) via 21.5,54 t3000`.
- `park right` from Flower lane: `goto (h90) via 27.5,95 max40 t2000`.
- `park right` from Top flower Shot: `goto (h0) via 49,118.5;32.5,99.5 max40 t4000`.

## Rule breaks (`check.py`, 2026-12-06)
- **B1 (tipped, then up):** parks carrying pollen. OK for a qualifier only.
- **H1 (up):** the second Tilt check shot is not checked.
- **S1:** the creep runs alongside the shoot.
- **T1:** Garden corner, Left flower from Garden lane, Top flower.
- **T2:** the Top flower Shot back-out (borderline).
- **F2:** the Left flower approaches are 6–8° off square (minor).
- **N1:** name (and "SLOW" is misleading).
