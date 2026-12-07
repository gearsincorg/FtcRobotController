# my_LeftMary → proposed `Q-CORM-Pre-PkL`

| Match | Role | Partner | Locked |
|---|---|---|---|
| Q | M (preload only) | either | no |

**Summary:** starts in the loading-end corner and tip-checks from Flower lane.
- **Up** (the partner did the first tip): shoots the preload there, then parks left.
- **Tipped:** drives the inside lane (x ≈ 38) to Tilt check, shoots the first tip, and drives back to park left.

## Moves
```
start corner
goto Flower lane                           (h-180 t1000)
tipCheck here
  up:     shoot
          park left                        (h180 via 30,121 t2000)
  tipped: shootAt tiltCheck                (h90 via 37,90.5;39,30 t3000)
          park left                        (h-175 via 41.5,48;39.5,126.5 t3000)
```

## Rule breaks (`check.py`, 2026-12-06)
- **H1 (tipped):** the first-tip shot is not checked before parking.
- **N1:** name.

## Notes
- The tipped branch uses x ≈ 37–41, closer to the hive legs than the usual x 32 lane. The planner's leg check passes
  it.
- Flower lane is open, t1000 for about 0.7 s expected, which is fine.
