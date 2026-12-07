# Garden-NoReturn → proposed `Q-GDN1-NoRet-PkL`

| Match | Role | Partner | Locked |
|---|---|---|---|
| Q | 1 (first tipper), both ends, one pass | none needed | yes |

**Summary**
1. Shoots the preload from "better shot" and takes Left flower pollen straight away.
2. Tip-checks at Tilt check.
   - **Up:** shoots it.
   - **Tipped:** carries it across.
3. Crosses to the loading end, does a Top flower cycle, and parks left. It never comes back.

## Moves
```
start garden
preload betterShot
harvest leftFlower from betterShot
tipCheck tiltCheck                         (from Left flower)
  up:     shoot
  tipped: (nothing: carry the pollen across)
flower down                                (redundant: already down)
cross toLoading from leftFlower            (but starting at Tilt check)
topFlowerCycle creep 750
park left
```

## Tuned values
- `harvest leftFlower from betterShot`: `goto [Left flower](15.5,48,h180) via 25.5,50.5 t2000`, then
  `collect 2000/0`, then `prune 0.4 250`.
- `tipCheck` from Left flower: `goto [Tilt check](24,24,h90) via 18.5,40.5 t2000`.
- `cross toLoading`: the Flower lane leg is max60 t2200.
- `park left` from Top flower Shot: `goto [Park left](15,120,h90) t2000`.

## Rule breaks (`check.py`, 2026-12-06)
- **F3:** the Left flower collect has no jiggle (jiggleMs 0).
- **H1 (up):** the Tilt check shot is not checked before crossing.
- **S1:** the creep runs alongside the shoot.
- **T1:** Left flower t2000 (about 0.8 s expected), Top flower t1000.
- **T2:** the Top flower Shot back-out t500 (borderline).
- **N1:** name.

## Notes
- The `cross toLoading` path starts from Tilt check, not Left flower. Its first leg to Garden lane reuses the via
  points tuned for a Left flower start, so look at the curve in the planner.
- The second `flower down` does nothing.
