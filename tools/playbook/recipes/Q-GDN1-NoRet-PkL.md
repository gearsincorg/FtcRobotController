# Q-GDN1-NoRet-PkL

| Match | Role | Partner | Replaces |
|---|---|---|---|
| Q | 1 (first tipper), both ends, one pass | none needed | Garden-NoReturn |

**Summary**
1. Preload from "better shot", then Left flower pollen straight away, then a tip check at Tilt check.
   - **Up:** shoots and checks again.
     - **Still up:** retries with garden pollen, then checks again.
     - **Tipped:** crosses.
   - **Tipped:** carries the Left flower pollen across.
2. Crosses, does a Top flower cycle, and parks left. It never returns.

## Moves (`build.py` `gdn1_noret`)
```
start garden
shootAt betterShot                        (h180 via 28.5,14 max40)
harvest leftFlower from betterShot        (now with a 1000 ms jiggle)
goto Tilt check h-90 via 18.5,40.5
tipCheck here
  up:     shoot
          tipCheck afterShot
            up:     retry gardenCorner     (harvest, shootAt tiltCheck h100, tipCheck afterShot {})
            tipped: (cross)
  tipped: (carry it across)
cross toLoading from tiltCheck
topFlowerCycle from topFlowerShot
park left from topFlowerShot              (h180 via 40,124; 28,120)
```

## Check (`check.py`, 2026-12-06)
Passes every rule: 4 runs, expected 15.0–23.2 s, worst case 29.4 s.
