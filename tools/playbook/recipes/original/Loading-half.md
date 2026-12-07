# Loading-half → proposed `Q-LOD2-Half-PkL`

| Match | Role | Partner | Locked |
|---|---|---|---|
| Q | 2 (second tipper), loading end only | **must** do the first tip and the garden end | no |

**Summary:** starts at the loading wall and waits for the first tip, then shoots the loading side. Then a Top flower
cycle, then parks left.

## Moves
```
start loading
preload loadingShot1                       (waitForPartner timeout 0: see W1)
topFlowerCycle from loadingShot1
park left                                  (h-180 via 32.5,124;31.5,119.5 max50 t3000)
```

## Rule breaks (`check.py`, 2026-12-06)
- **W1:** `waitHiveUp` has no timeout. Give it one and a fallback, such as shooting the loading side anyway, or
  driving to Tilt check to do the first tip.
- **T1:** Top flower t3000 (about 0.6 s expected).
- **N1:** name.
