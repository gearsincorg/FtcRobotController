# Auto planner

1. Open `tools/planner/index.html` in a browser (no server needed).
2. Set the start pose, add blocks (`+ goto`, `+ shoot`, ...), or use **Click to add goto** and click the field.
   Drag points on the field: ● target, ■ via point (bends the line into a curve), small dot = heading.
   Add a via point (max 2 per goto) by double-clicking the path, or with **+ via** on the selected goto; remove one with right-click or double-click on its ■.
   Click a list heading (`if hive up`, `children`) to add blocks into that branch.
   **Named points** (purple diamonds): dragging a goto or the start pose near one snaps to it and links it, so editing the point later moves everything using it. Hold Alt to place freely. Edit or add points in the Named points card, then **Save points file**, move it over `tools/planner/points.js` and commit it. `plan_push.py push` applies the current points to what it pushes.
3. Draw partner **keep-out** rectangles. The Check panel warns when a goto's robot footprint (15 x 12 in plus 1 in clearance by default; change it under Partner keep-out zones) touches one or the hive legs and shows the worst-case time against 30 s.
4. **Save** (downloads `<name>.json`), move it into `tools/plans/`, commit it.
5. On the hub's Wi-Fi: `python tools/plan_push.py push`.
6. In the Driver Hub auto menu, go to **Path** and press left/right until `PLAN <name>` shows (block count, start pose and any warnings appear under it).

RED side only: plans are used exactly as drawn. See `CLAUDE.md`, "Autonomous plans", for the block list and robot-side classes.
