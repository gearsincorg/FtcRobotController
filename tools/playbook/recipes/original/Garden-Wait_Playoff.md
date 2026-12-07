# Garden-Wait_Playoff → proposed `P-GDN1-Wait5-NoPk`

| Match | Role | Partner | Locked |
|---|---|---|---|
| P | 1 (first tipper, only if the partner hasn't tipped), both ends | expected to do the first tip early | no |

**Summary**
1. Drives to Tilt check and waits 5 s for the partner, then tip-checks.
   - **Up:** shoots the preload (the first tip) and collects garden pollen.
   - **Tipped:** keeps the preload.
2. Sweeps to the loading end and shoots, then collects Top flower pollen.
3. Returns for the Left flower, then checks the hive again:
   - **Up:** shoots it at Tilt check.
   - **Tipped:** keeps it.
4. No park.

## Moves
```
start garden
goto Tilt check                            (h-90 max55 t3000)
wait 5000
tipCheck here
  up:     shoot 1500
          harvest gardenCorner from tiltCheck
  tipped: (nothing)
goto Top flower Shot                       (sweep: via 56,43;15.5,113 t1500)
flower down
shoot
goto Top flower; collect 2000/1000         (topFlowerCycle from loadingShot1, but with no back-out and no shot)
flower up
cross toGarden
harvest leftFlower from gardenLane
tipCheck here
  up:     shootAt tiltCheck                (h-90 t3000, flower up before the shot)
  tipped: (nothing)
park none
```

## Rule breaks (`check.py`, 2026-12-06)
- **B1 (second check tipped):** ends carrying the Left flower pollen, and also the Top flower pollen, which is never
  shot. **A bug in a playoff.**
- **F4:** after the Top flower collect it drives 77 in to Garden lane with no back-out and stop.
- **T2:** the sweep to Top flower Shot has timeout 1.5 s for about 2.3–2.8 s expected, so it is cut off mid-field.
- **H1:**
  - **Up branch:** the first-tip shot at Tilt check is not checked before the robot crosses.
  - **Last shot:** it is never checked.
- **K1:** no park. That's allowed in a playoff, but name it `NoPk`.
- **T1:** Garden corner t1500, Left flower t2500, Top flower t3000 (about 0.3 s expected).
- **F2:** the Left flower approach is 6° off square (minor).
- **N1:** name.

## Notes
- The Top flower pollen is collected and then never shot before the robot leaves. Most likely a `shoot` at Top flower
  Shot is missing; the full `topFlowerCycle` would add it.
- The plan's `note` still says "Re-creation of Path_L1A", which is stale.
