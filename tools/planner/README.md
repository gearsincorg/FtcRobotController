# Auto planner

1. Open `tools/planner/index.html` in Chrome (no server needed). The first time, click **Set project folder** and pick the `FtcRobotController` folder (the one with `TeamCode` and `tools`). After that **Save** writes the plan straight to `tools/plans/<name>.json`, **Open plan…** lists what is in that folder, **Delete…** removes the open plan's file from it (asks first; no Recycle Bin, and the copy on the hub stays until `plan_push.py delete NAME`), **Save points file** writes `tools/planner/points.js`, and the robot size and snapping are kept in `tools/planner/settings.json` (commit it to share them). Chrome asks permission again each session: click **Reconnect**. Without a folder, Save downloads the file and **Load…** opens one from anywhere.
2. Set the start pose, add blocks (`+ goto`, `+ shoot`, ...), or use **Add Goto** under the map and click the field. **Add Named Pt** works the same way and creates a point called "New Point 1", "New Point 2", … (rename it in the Named points card).
   Drag points on the field: ● target, ■ via point (bends the line into a curve), small dot = heading.
   Click a path to select its goto: it is highlighted in the Blocks list (and scrolled into view).
   Add a via point (max 2 per goto) by double-clicking the path, or with **+ via** on the selected goto; remove one with right-click or double-click on its ■.
   Click a list heading (`if hive up`, `children`) to add blocks into that branch.
   **Named points** (purple diamonds): dragging a goto or the start pose near one snaps to it and links it, so editing the point later moves everything using it. Hold Alt to place freely. Edit or add points in the Named points card, then **Save points file**, move it over `tools/planner/points.js` and commit it. `plan_push.py push` applies the current points to what it pushes.
3. Draw partner **keep-out** rectangles. The Check panel warns when a goto's robot footprint (15 x 12 in plus 1 in clearance by default; change it under Partner keep-out zones) touches one or the hive legs and shows the worst-case time against 30 s.
4. The header shows **● unsaved** while the plan differs from its file. Chrome warns if you close the tab with unsaved changes, and New / Open plan… / Load… ask before replacing a plan with unsaved changes. **Save** (it goes into `tools/plans/`; with no project folder set it downloads and you move it there), commit it.
5. On the hub's Wi-Fi: `python tools/plan_push.py push`.
6. In the Driver Hub auto menu, go to **Path** and press left/right until `PLAN <name>` shows (block count, start pose and any warnings appear under it).

RED side only: plans are used exactly as drawn. See `CLAUDE.md`, "Autonomous plans", for the block list and robot-side classes.
