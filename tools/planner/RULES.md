# Goal planner rules

The rules Stinger's goal planner follows when it turns a plan's **goals** (Goals tab: start, harvest order, tip order,
park) into moves and blocks. This file is the readable source: Mr Phil reads it and asks Claude to add or change a
rule, and Claude keeps the code (`tools/planner/goals.js`, `tools/planner/moves.js`) in step with it. It is not edited
by hand, and there is no rule editor in Stinger.

Design: the "Stinger goal-based auto planner" doc (claude.ai artifact QeZA3bkxHisvk9SSMfgBqF), section 5.

Three kinds of rule:

- **Must**: a plan that breaks it is refused, with the reason.
- **How**: how a kind of goal or step is carried out.
- **Prefer**: nudges the choice when several plans would work.
- **Warn**: Stinger doesn't guess; it shows a warning so the goals can be reordered.

**Status** says what the code does today. *Phase 1* (2026-12-14) is the goal model and Goals tab using today's moves
and standard routes only; "later" rules are written down now and built in later phases.

## Carried over from the playbook

These are defined in `tools/playbook/PLAYBOOK.md` ("Rules") and checked by `tools/playbook/check.py`. They apply to
goal plans exactly as to playbook plans, because a goal plan is built from playbook moves:

F1 flower down before the approach, F2 square approach, F3 jiggle at a flower, F4 back out and stop,
K1 one park point, K2 loading-zone halves, T1 until stopped into something solid, T2 generous timeout,
H2 each pollen location once a run, H3 no P/L from a loading-end start, W1 waits with no timeout (note), B1 shoot every ball, S1 no shoot beside a goto,
S2 minimum shoot time only after Top flower, N1 naming code, R1 no turret flip, V1 a goto with vias has one start,
O1 clear of the hive legs, T3 fits in 30 s.

## Goal planner rules

| Id | Kind | Rule | Numbers | Status |
|---|---|---|---|---|
| FL1 | Must | **Flower down before the final approach.** The flower-down command starts at least the servo's travel time before the robot comes within 8 in of the flower contact pose. Lowering it much earlier is fine. | 0.2 s travel, 8 in | Met by today's harvest moves (flower down before the approach path). Not checked separately yet. |
| FL2 | Must | **Square final approach.** The last 8 in into a flower run roughly normal to the wall, with the robot heading pointing at the wall (Left flower 180°, Top flower 90°). PLAYBOOK F2 asks for only the last ~2 in; FL2 widens that to 8 in. | 8 in | Met by today's moves (Left flower ends through a via 7.5 in straight out). Not checked separately yet. |
| FL3 | Must | **Raise after leaving.** Once the robot has moved 8 in away from the flower contact pose, the flower is raised. A plan block can only wait on time, so the "flower up on the way" wait stands in for the 8 in. | 8 in = about 650 ms from rest at 40 in/s² | Done: `FLOWER_UP_DELAY_MS` 650 in `moves.js` (was 500 = only about 5 in), 2026-12-14. |
| FL4 | Must | **Flower up at the start.** The flower is up when auto starts and is not lowered until the robot has moved 4 in away from the field perimeter. | 4 in, about 450 ms from rest | Met: no goal plan lowers the flower before its first drive. Not checked yet. |
| FL5 | Must | **Full engagement at a flower.** A flower contact move must not end on the first bit of resistance: it ends only once the tool is fully pressed in and the flower can release its balls. The plain EN1 stop is not enough here. | to be set | Open: how to detect it (tighter stop, timed press, drive current, first ball sensor) is design doc section 9. The auto event log records how each flower goto ended. |
| F3 | How | **Jiggle during a flower collect.** | jiggle 1000 ms | Done (today's moves). |
| F4 | How | **Back out and stop (prune) after a flower collect**, before driving anywhere else. | prune 0.4, 250 ms | Done (today's moves). |
| SH1 | Must | **Shoot only at a side that is up.** Every volley goes at the side the plan is working on (the first tip in the Tip order not done on that branch); after a partner's tip the robot waits for the next side to be up before shooting. | | Done in `goals.js`. |
| SH2 | Prefer | **Shot spot in the legal zone with the least travel.** 45 to 65 in from the goal of the side that is up, offset within ±50° of the goal's normal (±60° limit), cheapest to reach from the harvest just done and on to the next goal. | 45 to 65 in; ±50° (limit ±60°) | Later (phase 4). Phase 1 uses fixed spots: garden side Tilt check, Garden close, Garden shot, Garden shot 2 (the first with a standard route from where the robot is); loading side Top flower Shot, Loading shot 1, Flower lane. |
| HC1 | How | **Pick up, then check.** A check straight after a shot is too early, so once a tip has had its planned volleys the robot first collects the next harvest, then checks the hive nearby on the way: at Tilt check from a garden-end harvest, from Top flower Shot from a loading-end one. A check at the other end reads the other side of the see-saw, so its branches are swapped. Tipped: carry the balls to the next tip. | | Done in `goals.js`. |
| OR1 | Warn | **Order warning** when the goal order leaves the robot holding pollen with no side up to shoot at (e.g. harvesting while waiting for the partner's tip). | | Done in `goals.js` (warning on the Goals tab). |
| H3 | Must | **No preload harvest from a loading-end start.** Starting at L1 or the PL corner, Alliance P/L and Corner P/L are never harvested: the partner starts at the garden end and shoots its preload at the garden hive first. | | Done: `goals.js` skips them with a warning (the Goals tab shows them off), the Playbook tab doesn't offer them, `check.py` flags them. |
| PT1 | How | **A partner's tip that times out can be ours.** With "if not up in time: we tip it" the robot drives to the partner's side (garden: Tilt check on its standard route, or by the standard crossing to Garden lane first from a loading spot that has none; loading: the first loading shot spot with a route) and checks the hive after 0.75 s. Still up: shoot there, then go straight on to the next tip: that shot is **not** checked or retried. Already down (the partner was only late, or the camera doesn't see the hive): keep the pollen, go back and shoot at the next side. Default: park. | 750 ms | Done in `goals.js`. |
| RT1 | How | **One retry, then assume.** Still up at that check: shoot the balls just collected at the same side, then move on **without checking again**. That is 2 volleys on a first tip and 3 on a later one, which almost always tips it (a ball may miss). No harvest left, or "check & retry" off: assume it tipped. A retry always takes the next unused harvest. (A per-tip "retry pollen" source was removed 2026-12-14; it may be put back later.) | 1 per tip | Done in `goals.js`. |
| HS1 | Which | **Order picks, driving sequences.** The Harvest order says which harvests are used. The ones the tip being fed is sure to collect (its remaining volleys, plus the pickup before the check) are taken from the top of the order and collected in the sequence with the least driving. The listed order is kept unless another saves more than 0.5 s; a drive with no standard route costs 5 s extra. Switch: "reorder to save driving" on the Harvest order (`goals.reorder`). | on | Done in `goals.js`. |
| SW1 | Where | **Shoot where you collect** (optional per harvest, "shoot here"; not yet tried on the field). Corner P/L (57 in from its goal) shoots at the loading side from where it collects, with no drive to a shot spot; a check after such a pickup is made there too. Possible since the turret aims (the no-turret option needed the robot away from the wall). Not at Left flower or Alliance P/L: the angle to the goal is too steep. | off | Done in `goals.js`. |
| TP2 | How | **Shoot while collecting at the Top flower** (optional, "shoot while collecting"; loading side only; not yet tried on the field): the volley runs beside the collect and a prune and lasts at least as long as both (1.5 s from Top flower Shot, 2.5 s from Loading shot 1), then the robot backs out with no shot at Top flower Shot. | off | Done in `moves.js` (`shoot: 'atFlower'`). |
| SP1 | Time | **The flywheel needs 2.0 s from START** (8 autos of 2026-12-07: 1.8-2.1 s), so no shot feeds before then and driving in that time is free. | 2.0 s | `field.js` `SPINUP_S`: Stinger's estimate, The Hive, `check.py`. |
| SP1 | How | **No speed caps.** Every goto uses the default 65 in/s maximum; the robot's speed is set by its acceleration and braking. Today's harvest caps (Garden corner 40, Left flower staging 40 / contact 30, Top flower 40, P/L contact 20) are not used by the new planner. | 65 in/s | Later: phase 1 still builds today's harvest moves, which keep their caps. |
| EN1 | How | **Every goto ends when stopped.** The planner sets `untilStopped` on every goto (in a path, the last leg), so moves in the open end quickly despite a small error; the timeout only acts when blocked or circling. | within 4 in, under 2 in/s for 150 ms; timeout = estimate + 1.5 s | Later: phase 1 keeps today's moves (`untilStopped` only into a wall or flower). |
| TP1 | How | **Top flower pollen can go to either side.** For the loading side the cycle shoots at Top flower Shot itself. For the garden side it only collects (no shot; timed as the Left flower: 1 s collect with jiggle, then a 250 ms prune), and the balls are carried to a garden shot spot by the standard crossing. Put Top flower low in the Harvest order unless the other places don't suit: a garden shot from it is a long drive. | collect 1 s, prune 250 ms | Done 2026-12-14; not yet run on the robot. |
| PK1 | How | **Every run ends with the park** from the Park goal (none = no park). | | Done in `goals.js`. |
| TB1 | How | **"If time allows" harvests are dropped from the end of a run that would go over 30 s**; the park always stays. | 30 s | Later (phase 4): phase 1 only marks them and warns. |
