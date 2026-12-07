# my_RightMary → proposed `Q-WALM-Pre-PkR`

| Match | Role | Partner | Locked |
|---|---|---|---|
| Q | M (preload only) | either | no |

**Summary:** starts on the alliance wall and tip-checks from Park right.
- **Up:** drives to Top flower Shot, shoots, and returns to Park right.
- **Tipped:** drives to Tilt check, shoots the first tip, and returns to the Alliance Wall start point.

## Moves
```
start allianceWall
goto Park right                            (h-180 t1000)
tipCheck here
  up:     shootAt topFlowerShot            (h180 via 42,95.5;32.5,120 t2000)
          park right                       (h180 via 37.5,119.5;38,96 t2000)
  tipped: shootAt tiltCheck                (h90 via 24,76.5 t3000)
          park wall                        (h90 via 24,82 t3000)
```

## Rule breaks (`check.py`, 2026-12-06)
- **K1:** the parks differ (Park right / Alliance Wall).
- **H1 (tipped):** the first-tip shot is not checked before returning.
- **N1:** name.
