# Auto planner

1. Open `tools/planner/index.html` in a browser (no server needed).
2. Set the start pose, add blocks (`+ goto`, `+ shoot`, ...), or use **Click to add goto** and click the field.
   Drag points on the field: ● target, ■ via point (bends the line into a curve), small dot = heading.
   Click a list heading (`if hive up`, `children`) to add blocks into that branch.
3. Draw partner **keep-out** rectangles. The Check panel warns when a goto's robot footprint (15 x 12 in plus 1 in clearance by default; change it under Partner keep-out zones) touches one or the hive legs and shows the worst-case time against 30 s.
4. **Save** (downloads `<name>.json`), move it into `tools/plans/`, commit it.
5. On the hub's Wi-Fi: `python tools/plan_push.py push`.
6. In the Driver Hub auto menu, go to **Path** and press left/right until `PLAN <name>` shows (block count, start pose and any warnings appear under it).

RED side only: plans are used exactly as drawn. See `CLAUDE.md`, "Autonomous plans", for the block list and robot-side classes.
