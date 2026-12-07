# Q-CORM-Pre-PkL (and Q-WALM-Pre-PkR)

| Match | Role | Partner | Replaces |
|---|---|---|---|
| Q | M (preload, plus one retry) | either | my_LeftMary (CORM-PkL); my_RightMary (WALM-PkR) |

**Summary:** the robot tip-checks first.
- **Up** (the partner did the first tip): shoots the preload at the loading end, then parks.
- **Tipped:** shoots the first tip from Tilt check and checks again.
  - **Still up:** retries with garden pollen.
  - Then parks.

Each plan parks at one point on every run.

## Moves (`build.py` `mary`, `corm_pre`, `walm_pre`)
```
start corner | allianceWall
goto Flower lane h-180 | Park right h-180
tipCheck here
  up:     shoot (CORM: at Flower lane) | shootAt Top flower Shot h180 via 42,95.5; 32.5,120 (WALM)
          park
  tipped: goto Tilt check h-90 (CORM via 37,90.5; 39,30 | WALM via 24,76.5) ; shoot
          tipCheck afterShot
            up: retry gardenCorner
          park
```

## Tuned values

| Plan | Up branch park | Tipped branch park |
|---|---|---|
| CORM | Park left h180 via 30,121 | Park left h-175 via 41.5,48; 39.5,126.5 |
| WALM | Park right h180 via 37.5,119.5; 38,96 | Park right h90 via 30,60; 24,92 |

my_RightMary's tipped branch parked at the Alliance Wall start point; it now parks at Park right.

## Check (`check.py`, 2026-12-06)
Both pass every rule.
- CORM: expected 2.7–13.2 s.
- WALM: expected 3.7–11.6 s.
