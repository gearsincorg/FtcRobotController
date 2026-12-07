# Q-GDN1-Solo-PkL (and Q-GDN1-Solo-PkR)

| Match | Role | Partner | Replaces |
|---|---|---|---|
| Q | 1 (first tipper), both ends | none needed | Garden-ParkLeft (PkL); Garden-SLOW and Garden-Solo (PkR) |

**Summary**
1. Shoots the preload into the garden side, collects garden pollen, and tip-checks at Tilt check.
   - **Still up:** shoots again and checks again.
     - **Still up:** retries with Left flower pollen from Tilt check, then crosses.
     - **Tipped:** takes the Left flower pollen across.
   - **Tipped:** crosses at once and remembers that the Left flower was skipped.
2. At the loading end, a Top flower cycle: shoot, then in, out, shoot.
3. If the Left flower was skipped, it comes back for it and checks the hive at Left flower.
   - **Up:** shoots it at Tilt check, checks again, then parks.
   - **Tipped:** shoots it from Flower lane, then parks.

Every run parks at the same point: Park left for PkL, Park right for PkR.

## Moves (`build.py` `gdn1_solo`)
```
start garden
preload gardenClose
harvest gardenCorner                      (from Garden close)
goto Tilt check h100                      (from Garden corner)
tipCheck here remember "Flower Full"
  up:     shoot
          tipCheck afterShot
            up:     harvest leftFlower from tiltCheck
                    shootAt tiltCheck from leftFlower      (h-90)
                    tipCheck afterShot {}
                    cross toLoading from tiltCheck
            tipped: harvest leftFlower from tiltCheck
                    cross toLoading from leftFlower
  tipped: cross toLoading from tiltCheck
topFlowerCycle from topFlowerShot
if "Flower Full":
  cross toGarden
  harvest leftFlower from gardenLane
  tipCheck here
    up:     shootAt tiltCheck from leftFlower (flower up)
            tipCheck afterShot {}
            park <P> from tiltCheck
    tipped: cross toLoadingShot h90 ; shoot
            park <P> from flowerLane
else:
  park <P> from topFlowerShot
```

## Tuned values
Park routes (the via points keep each route off the other half of the loading zone, rule K2):

| From | Park left (PkL) | Park right (PkR) |
|---|---|---|
| Tilt check | h90 via 30,60; 30,112 | h90 via 30,60; 24,92 |
| Flower lane | h90 via 24,116 | h90 via 27.5,95 |
| Top flower Shot | h180 via 40,124; 28,120 | h180 via 49,118.5; 32.5,99.5 |

## Check (`check.py`, 2026-12-06)
Passes every rule.
- PkL: 6 runs, expected 19.1–24.1 s, worst case 31.9 s if every goto times out.
- PkR: 6 runs, expected 19.4–23.3 s, worst case 30.8 s.
