# Q-LOD2-Half-PkL

| Match | Role | Partner | Replaces |
|---|---|---|---|
| Q | 2 (second tipper), loading end only | does the first tip and the garden end; we wait at most 6 s | Loading-half |

**Summary:** waits up to 6 s for the first tip, then shoots (fallback: shoot anyway). Then a Top flower cycle, then
parks left.

## Moves (`build.py` `lod2_half`)
```
start loading
preload loadingShot1 waitForPartner 6000 (fallback: shoot anyway)
topFlowerCycle from loadingShot1
park left from topFlowerShot              (h-180 via 32.5,124; 31.5,119.5 max50)
```

## Check (`check.py`, 2026-12-06)
Passes every rule: expected 13.5 s (including the full 6 s wait), worst case 15.9 s.
