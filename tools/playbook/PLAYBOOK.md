# Auto playbook

How BIOBUZZ autos are described at a high level, and the rules they follow. An auto is written as a **recipe**
(`recipes/<name>.md`) made of the **moves** below. Claude turns a recipe into the plan file `tools/plans/<name>.json`
that the planner edits and the robot runs.

**The recipe is the source.** Change the strategy in the recipe and regenerate. Tweak only numbers in the planner
(timeouts, speeds, via points), and copy them back into the recipe's "Tuned values" so the next regenerate keeps them.
Recipes are kept, so a new auto for a similar situation starts as a copy of one.

**Tools**
- **`python tools/playbook/build.py`** builds the plans from the moves. There is one function per recipe, written in
  the same moves (`RECIPES` at the bottom).
  - Every goto timeout is computed, not hand-set: rules T1 / T2.
  - `--out DIR` writes the plans somewhere else; plan names as arguments build only those.
- **`python tools/playbook/check.py`** checks every plan against the rules below, walking every branch. It reports a
  break together with the branches it happens on, plus each run's expected time.
  - `--times` lists every run; `--brief` shows one line per break.
  - It never changes a plan.

**Recipes**
- `recipes/<name>.md` holds the recipes for the rule-clean plans (2026-12-06).
- `recipes/original/` describes the hand-made plans they replace, with those plans' rule breaks.

## Field terms (RED side, Pedro inches)

The ends are named **garden end** and **loading end**, never audience / scoring. On RED the garden end is the audience
wall; on BLUE the two swap relative to the audience. Garden and loading are the same for both alliances, so plan names
and moves use them.

- **Field layout**
  - **Garden end:** y ≈ 0. This end has the garden (red tape, x 0–23) and the garden-end goal (59.4, 55.5;
    `RED_GOAL_AUDIENCE` in the code, named for RED).
  - **Loading end:** y ≈ 144. This end has the loading zone (x 0–11, y 96–120) and the loading-end goal (59.4,
    88.5; `RED_GOAL_FAR`).
  - **Alliance wall:** x = 0.
  - **Hive legs:** a strip along x ≈ 47.3, y 52.5–91.5. The crossbar is at y = 72.
  - The turret always aims at the nearer goal. A shot from a pose with y < 72 goes into the garden-end goal.
- **Hive tips**
  - **First tip:** shots into the **garden** side (the side with the three nectars) tip the hive.
  - **Second tip:** shots into the **loading** side.
- **Hive up** (`checkHive`, `waitHiveUp`): the side of the hive at the end the robot is on is up (not tipped).
  - At the garden end, "up" means the first tip has not happened (or failed).
  - At the loading end, "up" means the first tip has happened, so the loading side is ready.
- **Flowers:** the housing sits on the wall at (3, 48) for Left flower and (48, 141) for Top flower.
  - The flower tool sticks out about 5.2 in ahead of the frame (new tool, 2026-12-24, 20 mm shorter; the old one was 6 in).
  - The tool tip is about 15 in ahead of the pose: 1.5 in from the spin center to the frame middle, 7.5 in to the
    front, and 6 in of tool.
  - So the contact poses are 14.2 in off the wall: Left flower (14.7, 48) at heading 180, and Top flower (48, 129.8) at
    heading 90.
- **Loading zone halves:** the **left** half is y 108–120 (Park left) and the **right** half is y 96–108 (Park right).
  Park Mid (15, 110) straddles both.

### Named points (`tools/planner/points.js`)
**Solid** points end against a wall or flower, so their gotos have `untilStopped` (rule T1). **Open** points are clear.

| Point | id | x, y | Role | Ends |
|---|---|---|---|---|
| Garden start 1 | p1 | 31, 10 | garden start (h −90, back to the wall) | solid |
| Garden start 2 | p14 | 55, 10 | alternate garden start (unused) | solid |
| Loading start 1 | p10 | 58, 134.1 | loading start (h 90) | solid |
| Corner | p23 | 11, 136.5 | corner start (h 180) | solid |
| Alliance Wall | p22 | 10, 89 | alliance-wall start / park (h 180) | solid |
| Garden close | p17 | 12.5, 14 | garden-end preload shot | open |
| better shot | p25 | 22, 16.5 | garden-end preload shot (NoReturn) | open |
| Tilt check | p3 | 24, 24 | garden-end shot **and** tip-check spot | open |
| Garden corner | p4 | 6.5, 9.5 | garden pollen pickup (h −90, into the corner) | solid |
| Left flower | p6 | 14.7, 48 | Left flower contact (h 180) | solid |
| Garden lane | p18 | 32, 56 | south end of the x 32 lane | open |
| Flower lane | p7 | 32, 110 | north end of the x 32 lane; loading-end shot | open |
| Top flower Shot | p19 | 48, 120 | loading-end shot; back-out spot for Top flower | open |
| Top flower | p8 | 48, 129.8 | Top flower contact (h 90) | solid |
| Loading shot 1 | p11 | 58, 120 | loading-end shot after the loading start | open |
| Loading shot 2 | p20 | 24, 120 | (unused) | open |
| Park left | p9 | 15, 120 | park, left half | open |
| Park Mid | p21 | 15, 110 | park, straddles the halves | open |
| Park right | p13 | 13, 96.5 | park, right half | open |
| Under garden / Under loading | p15 / p16 | 60, 36 / 60, 108 | (unused) | open |
| New Point 1 | p24 | 34, 38.5 | (unused) | open |

## Notation

The block outlines below are written as the review tools print them:
`goto [Point](x,y,h°) via x,y;x,y maxN tMS`. Here `maxN` is the speed cap in in/s and `tMS` is `timeoutMs`.

**Speed caps (since 2026-12-07):** the playbook moves have NO speed cap by default (the robot brakes the end of a move
itself, `GoToCommand`'s pulsed braking), so ignore the `maxN` values below except on the runs into a wall or flower,
which keep them: Garden corner 40, the Left flower path (staging 40, contact 30) and Top flower 40. Timeouts are still
computed as if no move went faster than 40 in/s. `moves.js` is the source.

- `collect t/j`: timeout / jiggle ms
- `prune P ms`
- `wait ms`
- `flower up|down`
- `shoot [min]`: `minShootTimeMs`
- `parallel {…}`, `sequence {…}`, `path {…}`, `checkHive remember=… {up: … | tipped: …}`

Every goto links its named point (`pointId`). Via points are plain numbers.

## Moves

Each move gives its settings (the default comes first) and the blocks it expands to. A setting that only one plan uses
is noted with that plan's name.

### `start(garden | loading | corner | allianceWall)`
The start pose:
- garden: Garden start 1, h −90
- loading: Loading start 1, h 90
- corner: Corner, h 180
- allianceWall: Alliance Wall, h 180

The flower is UP from init.

### `shootAt(at, flowerUp)`: drive to a shooting spot and shoot
- `goto [at]`, then `shoot`. It never waits for up (that is **wait for up, shoot at**). The goto's via points, heading and timeout come from the route (from where the robot is)
  and the recipe's Tuned values. The preload shot is just the first `shootAt` (a separate `preload` move was merged
  into it 2026-12-07: it built the same blocks; the planner reads an old `preload` move as `shootAt`).
- `gardenClose` (from the start): `goto [Garden close](12.5,14,h270) via 23.5,14;19,13.5 max40`, then `shoot`.
- `gardenShot`: `goto [Garden shot]`, then `shoot` (no standard route yet). `betterShot` is gone with its point.
- `gardenShot2` (2026-12-09): `goto [Garden shot 2](48,24.5)`, then `shoot` (no standard route yet).
- `loadingShot1`: `goto [Loading shot 1]`, then `shoot`, like every other spot. (Until 2026-12-09 it also put the
  flower down and waited for up; that is now `waitForUp(loadingShot1, 6000, flowerDown = atSpot)`, below, and the
  planner reads an old `shootAt loadingShot1` that has a `waitMs` as that.)
- `flowerLane`: `goto [Flower lane]`, then `shoot` (the loading-end shot).
- In the planner, one **shoot at…** list adds it: every spot can be picked from anywhere. With no standard route from where the robot is, the goto is straight and the
  planner warns.
- `tiltCheck`, `topFlowerShot`: `flowerUp = yes` adds `flower up` before the shot (when the flower is down and isn't
  needed next).
- `topFlowerShot` with `flowerDown = onTheWay` (2026-12-07): `parallel(goto, flower down)`, or with `flowerDelayMs`
  `parallel(goto, sequence(wait flowerDelayMs, flower down))`, then `shoot`; the flower is then down, so a
  `topFlowerCycle` can follow (e.g. a Mary plan arriving from Park right). The tool sticks out ~6 in while it is down,
  so use the delay to keep it up until the robot is clear (the `cross` move lowers it on the way, at least 1 s before the path ends).
- A shot at the garden end is a first-tip shot (H1).

### Raw blocks
A recipe may use any plan block directly (`flower up`, `wait 500`, `shoot`) where no move fits. Each raw block that
keeps coming back is a sign that a move is missing.

### `harvest(source, …)`: collect pollen
- **`gardenCorner`**:
  - from Garden close: `goto [Garden corner](6.5,9.5,h-90) max40 t1500`, then `collect 1500/0`
  - from Tilt check: `goto [Garden corner](6.5,9.5,h-90) via 8.5,15 max40 t1500`, then `collect 2000/0`
  - Setting `jiggle` (default 0): the garden needs no jiggle today, but may later.
- **`leftFlower(from)`**: `flower down`, then one `path` with two legs, then `collect 1000/0` and `prune 0.4 250`.
  - **Leg 1** goes to the named point **Left flower approach** at h180, max40, straight unless `routes.leftStage[from]`
    has vias.
  - **Leg 2** goes to Left flower (14.7, 48), h180, max30, via 23,48, so the last part is straight and square (F2).
  - Older plans curved straight into the flower; that is in `recipes/original/`.
- **`preload`** (Stinger: **harvest Alliance P/L**, 2026-12-10): one `path` with two legs (two separate gotos until
  2026-12-14), then `collect 1000/0`; no flower move.
  - **Leg 1** goes to the named point **Preload approach** (22, 73.5) at h180 on `routes.preloadApproach[from]`
    (from Top flower Shot: via 31,111 and 36.5,69.5). Skipped when the robot is already there.
  - **Leg 2** goes to **Preload harvest** (9.5, 70.5; the balls are on y = 70.5), h180, max20, until stopped.
  - Then `collect 1000/0` (timeout 1000 ms, no jiggle; added 2026-12-10 so the intake finishes taking the balls at
    the wall). The Hive gives the 4 balls on this collect, not on arrival.
- **`cornerPL`** (Stinger: **harvest Corner P/L**, 2026-12-10): the same two-leg path and `collect 1000/0` at the
  loading-end corner.
  - **Leg 1** goes to **Corner approach** (26.5, 123) at h90 on `routes.cornerPLApproach[from]`
    (from Top flower Shot: via 37.5,116.5 and 24.5,112.5). Skipped when the robot is already there.
  - **Leg 2** goes to **Corner harvest** (25.5, 134.5; the balls are on x = 25.5), h90, max20, until stopped.
- **`loadingPL`** (Stinger: **harvest Loading P/L**, 2026-12-28, Mr Phil; not yet run on the robot): the same two-leg
  path and `collect 1000/0` in the loading-zone corner.
  - **Leg 1** goes to **Loading approach** (p37, 14.5, 134.5) at h180 on `routes.loadingPLApproach[from]` (none saved
    yet: planned or straight, warned). Skipped when the robot is already there.
  - **Leg 2** goes to **PLL** (p36, 9, 138), h180, until stopped; a goal plan caps it at 30 in/s (rule SP1, as
    Preload harvest). The Hive and the Path Sheet assume the balls are a row on y = 138 from the alliance wall out.
  - Goal plans: "shoot here" shoots the loading side hive from PLL (rule SW1), and a hive check after the pickup
    is made at PLL.
- **`topFlower`**: always part of `topFlowerCycle` (below).

Built-in flower rules (F1–F4):
- The flower is down before the approach starts.
- The approach ends square to the wall.
- The collect has no jiggle (since 2026-12-24: the new tool's pollen popper knocks the pollen loose).
- The robot backs out and stops (a prune, or the back-out goto) before driving anywhere else.

### `tipCheck(at, remember) { up: … | tipped: … }` (Stinger: **hive check**, branches **if up** / **if down**)
- `at = tiltCheck`:
  - from Garden corner: `goto [Tilt check](24,24,h100) via 19,13.5 max40 t2000`
  - from Garden start: `goto [Tilt check](24,24,h-90) max55 t3000`
  - from Left flower: `goto [Tilt check](24,24,h-90) t3000`
  - Then `checkHive`.
- `at = leftStage` (the Left flower approach point): the goto uses `routes.leftStage[from]` (shared with the harvest's
  first leg; with none it is straight, facing 180°). A `harvest leftFlower` from there is only the run in.
- `at = here`: `checkHive` wherever the robot is, e.g. at Left flower after a harvest, or at Flower lane / Park right
  for the Mary plans.
- `remember = "<flag>"` sets the flag when the hive is **tipped**, so a later `ifFlag` can act on it. Today
  "Flower Full" means "the Left flower was skipped".
- **Heading doesn't matter for the check.** The camera is on the turret, which always points at the goal. So choose
  the heading at a check spot for the next move and the turret range (R1). Tilt check faces −90° when the next move
  is Garden corner, so no turn is needed.
- **`tipCheck afterShot { up: … | tipped: … }`** is a tip check right after a first-tip shot: `wait 750`, then
  `checkHive` here. The 750 ms covers the last ball still in flight (about 0.7 s). This is an estimate; shorten it
  if the logs show the tilt settles sooner.
  Since 2026-12-09 Stinger no longer offers **hive check after the shot**: use **hive check here** (waitMs 0 by default)
  and set its waitMs (e.g. 750) after a shot. Old plans with `afterShot` still load and build as before.
- **`afterGardenShot(check, retry)`** is what follows a first-tip (garden-side) shot. **Both settings are the
  recipe's choice** (rule H1 is optional):
  - `check`: yes (the default) adds a `tipCheck afterShot`; no adds nothing.
  - `retry`: where the "still up" branch gets replacement pollen: `gardenCorner` (default), `leftFlower`, or
    `none`.
  - **Each location is retried once at most:** a run never collects at the same place twice (rule H2). So choose
    a source the run hasn't used yet; NoRet, for example, already took the Left flower, so it retries from the
    garden.
- **`retry(source)`** is the retry itself: harvest from `source`, `shootAt tiltCheck`, then `tipCheck afterShot {}`.
  That last check's result is only logged; there is no second retry from the same place.
  - `gardenCorner`: `harvest gardenCorner from tiltCheck`, then the shot at h100 via 19.5,14.
  - `leftFlower`: `harvest leftFlower from tiltCheck`, then the shot at h−90 via 18.5,40.5.

### `goto(to)` (Stinger: **go to…**, 2026-12-10)
- One `goto` from wherever the robot is to any named point (`to` is the point's permanent id, e.g. `p29`). Every point
  in `tools/planner/points.js` is offered, so a new point is a target at once, and a source once the robot is there.
- It uses the standard route `routes[to][from]` when there is one (points with a name in `moves.js` LOC by that name,
  others by id); otherwise it drives straight at heading 90 and warns: tune it, then **Save as standard route**.
- Only the drive: no shot, no flower change. The robot runs it as a plain `goto` block.

### `flower(position)` (Stinger: **flower**)
- Only `flower up | down`. A `topFlowerCycle` is offered once the flower is down (at Top flower Shot / Loading
  shot 1 with the flower up, Stinger shows it grayed out with the tip "lower Flower to enable"; since 2026-12-10).

### `waitForUp(at, timeoutMs, fallback)` (Stinger: **wait for up, shoot at**)
- `goto at` (left out when already there), then `waitHiveUp t<timeoutMs>`, then `shoot`. `at` is any shooting spot,
  offered everywhere. The timeout is off (0) by default; with one that runs out, there is no shot (the blocks are
  `waitHiveUp`, then `checkHive { up: shoot }`) and the plan goes on to the next move.
- **W1 is only a note** (2026-12-08): no timeout is allowed, and then the auto stops here if the hive never comes up.
  With a timeout, the fallback says what to do when it runs out. A typical fallback:
  shoot anyway, or go and do the first tip yourself.
- **if shot / if timed out** (2026-12-09): with a timeout the move has two branches. They go inside the `checkHive`
  after the wait: `checkHive { up: shoot, <if shot moves> | tipped: <if timed out moves> }`, so the robot code is
  unchanged. Stinger shows them only when waitMs is above 0; without a timeout, moves left in "if shot" run after the
  shot and "if timed out" never runs (warned). Old plans have both empty and build the same blocks.
- `flowerDown = atSpot` (2026-12-09): `goto at`, then `flower down`, then the wait and the shot (no flower up on the
  way). The usual use is the loading-end preload: `goto [Loading shot 1](58,120,h90)`, `flower down`,
  `waitHiveUp 6000` (the partner's tip), `checkHive { up: shoot }`, so a `topFlowerCycle` can follow. Stinger's
  **wait for up, shoot at…** list has it as "Loading shot 1, flower down (for a top flower cycle)"; every entry of that list starts with the timeout off (0), so set one if the plan should go on without the shot.

### `cross(direction, from)`: change ends on the x ≈ 32 lane (between the alliance wall and the hive legs)
- **`toLoading`** (from `leftFlower`, `gardenCorner` or `tiltCheck`): one goto to Top flower Shot on the standard route
  `routes.topFlowerShot[from]`, with the flower lowered on the way (down at least 1 s before the end) (2026-12-14; it was a path through
  the Flower lane point, left over from the old fast-then-slow driving):
  ```
  parallel { goto [Top flower Shot] (route from routes.js) ; sequence { wait (drive time - 1.2 s, 0 if shorter) ; flower down } }
  ```
- **`toGarden` from `topFlowerShot`**: `goto [Garden lane](32,56,h-180) via 33.5,118;32.5,101 max50 t3000`. It is
  normally followed by `harvest(leftFlower, from gardenLane)`.
- **`toLoadingShot` from `leftFlower`**: drive to Flower lane and shoot there:
  ```
  parallel { goto [Flower lane](32,110,h±180) max55 t3000 ; sequence { wait 500 ; flower up } }
  shoot
  ```
- Wait_Playoff uses its own sweep instead (Garden corner → Top flower Shot via 56,43;15.5,113 t1500). That timeout is
  too short (rule T2).

### `topFlowerCycle(from)`: Top flower pollen, starting at Top flower Shot or Loading shot 1 with the flower down
- `from = topFlowerShot` (shoot what's on board first, then go in; the first `shoot` is left out when the robot has
  just shot, i.e. the move before it ended with a shot on every branch, such as `shootAt topFlowerShot` with the
  flower down on the way; since 2026-12-07):
  ```
  shoot                                                 ← left out straight after a shot
  goto [Top flower](48,129.8,h90) max40                   ← straight and square, 9 in (F2)
  collect 1000/0
  goto [Top flower Shot](48,120,h90) max50              ← back out and stop (F4)
  shoot 1500                                            ← min 1.5 s so released pollen reaches the transfer
  flower up
  ```
  The old plans shot while creeping in (`parallel { shoot ; sequence { wait 500 ; goto Top flower } }`). That breaks
  S1, because the shoot's aim hold may pin the robot; it is the open idea in CLAUDE.md. Once that is fixed, the creep
  can come back, saving about 0.5 s.
- `from = loadingShot1` (already shot):
  ```
  goto [Top flower](48,129.8,h90) via 48,119.5 max40 t3000
  collect 2000/0
  goto [Top flower Shot](48,120,h90) t1500
  shoot 1500
  flower up
  ```

### `park(at, from)`
- In Stinger, one **park at…** list (2026-12-09) offers Park left and Park right only (also the move's `at`
  pulldown); with no standard route from where the robot is, the goto is driven straight and the planner warns. `mid`
  and `wall` still build, for old plans.
- `left`: Park left (15, 120)
- `mid`: Park Mid (15, 110). It straddles the loading-zone halves, so avoid it (rule K2).
- `right`: Park right (13, 96.5)
- `wall`: Alliance Wall (10, 89)
- `none`: no park
- If the flower is down, put it up during the drive: `parallel { goto … ; sequence { wait 500–1000 ; flower up } }`.
- The via points depend on where the robot comes from; they are recorded in each recipe's Tuned values.

### `mary(checkAt)`: preload-only, decided by the hive
1. Start, then `goto checkAt`, then `checkHive`.
   - **up** (the partner did the first tip): shoot at the loading end, then park.
   - **tipped:** drive to Tilt check, shoot (first tip), then park.
2. After that Tilt check shot comes `afterGardenShot(check, retry)`. The current Mary plans check, and retry from
   the garden corner. `check = no` makes them preload-only again (`mary(..., check_it=False)` in `build.py`).

## Roles

| Code | Role | Shape |
|---|---|---|
| `1` | **First tipper** | Starts at the garden end, preloads into the garden side, then tip-checks. If the hive is still up, it shoots again with more pollen (Garden corner, Left flower). |
| `2` | **Second tipper** | Starts at the loading end and waits for the partner's first tip (`waitForUp`), then shoots the loading side. |
| `M` | **Mary** | Preload only. Tip-checks first and shoots wherever the hive needs it. |
| | **Both sides / solo** | A first or second tipper that also crosses to do the other end. |

## Rules

Q = qualifier, P = playoff. Rule ids match `check.py`.

| Id | Rule | Applies |
|---|---|---|
| F1 | **Flower down before the approach.** The `flower down` block (200 ms) finishes before the goto into a flower starts, or while the tool is still well clear of it. | both |
| F2 | **Square approach.** The goto into a flower ends at heading 180 (Left) / 90 (Top), and its last ~2 in (`SQUARE_STRETCH_IN`; "the last inch or so") is straight and within 5° of square. | both |
| F3 | **No jiggle at a flower** (2026-12-24, new Flower Tool; was: always jiggle). The collect at a flower has `jiggleMs` 0. check.py only notes a jiggle, it is not a break. | both |
| F4 | **Back out and stop** after a flower collect, so the pollen rolls into the collector: a `prune`, or a short (≤ 15 in), straight goto away from the flower, before driving anywhere else. Exception (2026-12-26): the Top flower double shoot, which shoots at the flower straight after the collect. | both |
| K1 | **One park point.** Every branch of a plan that parks ends at the same point. **Q:** every branch parks (the park counts toward the Swarm ranking point). **P:** a park is optional, and a tip comes first. | Q (all branches park), both (same point) |
| K2 | **Loading-zone halves.** A plan that parks on one half of the loading zone assumes a robot may be on the other half at some point: no goto's footprint crosses the other half. Avoid Park Mid, which straddles both. | both |
| T1 | **Until stopped into something solid.** A goto that ends against a wall or a flower (frame, or the tool when down, within 1 in) has `untilStopped`: it ends once the robot has stopped there (`GoToCommand`), so its point can be a little past the wall and its timeout is only a backstop, as generous as T2. (Until 2026-12-07: a tight timeout, ≤ expected + 0.5 s, because it ended by stalling.) | both |
| T2 | **Generous timeout.** Every goto (or a `path`, judged as a whole) has timeout ≥ expected + 0.3 s. It should only stop early after a collision. Generated timeouts are expected + 1.5 s. | both |
| H1 | **Optional: tip check after a first-tip shot.** Checking after a garden-side shot, and where the retry pollen comes from, are the recipe's choices (`afterGardenShot`). `check.py` lists each unchecked garden-side shot as a **note**, never a break, so the choice stays visible. | note only |
| H2 | **Each pollen location once a run.** No run collects from the same location (Garden corner, Left flower, Top flower) twice, so each location is retried at most once. | both |
| H3 | **No preload harvest from a loading-end start.** A plan that starts at the loading end (L1 or the PL corner) never uses Alliance P/L, Corner P/L or Loading P/L: the partner starts at the garden end and must shoot its preload into the garden hive first, so there is nothing to collect. | both |
| W1 | **(Note only.)** A `waitHiveUp` with no timeout waits as long as it takes; check.py points it out. | both |
| B1 | **Shoot every ball collected.** **P:** ending with pollen on board is a bug. **Q:** allowed only when there is no time left to shoot (parking matters more). | P strict, Q soft |
| S2 | **Minimum shoot time only after Top flower.** A `shoot` with `minShootTimeMs` (1500) is used only straight after collecting at Top flower (`topFlowerCycle`): pollen released from the flower reaches the intake with gaps, and a gap would otherwise end the volley early. Everywhere else, a plain `shoot`. | both |
| S1 | **No shoot in a parallel with a goto** until the aim-hold issue (CLAUDE.md open idea) is fixed; use a `sequence`. | both |
| N1 | **Retired 2026-12-27** (Mr Phil): the naming code below is no longer used (plans are named `Garden-...`, `Loading-...`, `Park-...`, with -L / -R twins); `check.py` no longer checks names. | - |
| R1 | **No turret flip during a goto.** The goto must not turn the robot so far that the turret flips: past ±210° from its center while not shooting (`ShooterSubsystem`: 180° plus `TURRET_FLIP_MARGIN` 30°), or past the ±260° soft limit while a shoot runs alongside. Pedro turns the **short way** (`linear` heading). To turn the long way, split the goto into `path` legs with an in-between heading, or pick a heading at the previous stop that needs no big turn. | both |
| V1 | **A goto with via points has one start.** The robot builds a goto's path from wherever it is when the goto starts, through the same via points, so vias fitted to one start bend the path differently from another. A goto straight after a `tipCheck` (or `ifFlag`) whose branches leave the robot in different places therefore goes **inside each branch**, each with its own vias (the moves do this; `cross` has a `from` for each start). The planner warns when a goto with vias starts from more than one place and draws the other start's path dashed. | both |
| O1 | **Clear of the hive legs.** No goto's footprint touches the hive legs (the planner's obstacle check). | both |
| O2 | **Stay on the red half.** No goto's footprint, with its clearance, crosses the centre line (x 72) onto the blue half (2026-12-27, Mr Phil). A via point may lie past the centre line (some curves need it): only the robot's frame along the path counts. Stinger warns as you drag; `check.py` checks it too. | both |
| T3 | **Fits in 30 s.** Every run's expected time is under 30 s. `check.py` prints it per run, along with the worst case (every goto using its full timeout). | both |

`check.py` estimates expected times the way the planner does (speed up at 40 in/s², brake at 90, at most the speed cap
or 65 in/s, plus 0.1 s; fitted to logged runs). This is an average (a long turning move can take 1 s more), so treat T1 / T2 as prompts to look, not exact limits. The thresholds are constants at the top of
`check.py`.

## Naming code

`<Q|P>-<start><role>-<what>-<park>`, at most about 16 characters so the Path menu shows it whole.

- **`Q` / `P`:** qualifier / playoff (which rules are strict).
- **start:** `GDN` garden end, `LOD` loading end, `COR` corner (loading end), `WAL` alliance wall.
- **role:** `1` first tipper, `2` second tipper, `M` Mary.
- **what:** a short word for what it does: `Solo` (both ends, no partner needed), `Half` (one end only),
  `NoRet` (no return trip), `Wait5`, `Pre` (preload only).
- **park:** `PkL`, `PkM`, `PkR`, `PkW`, or `NoPk`.

Examples: `Q-GDN1-Solo-PkL`, `P-LOD2-Half-NoPk`, `Q-CORM-Pre-PkL`.

## Partner timeline

Keep-out zones only help if they carry **times**, because both robots move. A recipe describes the partner as time
windows, for example:

```
partner: start garden; 0–8 s Garden corner area (x 0–24, y 0–30); 8–12 s crossing on the x≈20 lane; parks right
```

For now, check by hand: compare these windows with the planner's time estimate and its ▶ Play animation. Planned:
`t0`/`t1` on a planner keep-out zone, checked against when each goto is active.

## Workflow

Since 2026-12-07 a plan is made from moves in **Stinger's Playbook tab** (`tools/planner/moves.js`; see Roadmap).
The plan file keeps the `moves` list, and every block it makes records its move (`move`, `part`; the robot ignores
both).

1. In Stinger, New (or open a plan), then on the **Playbook** tab add moves. The Add buttons offer only the moves that
   make sense where the robot is at that point (its place, flower up or down, pollen already collected, flags), on
   every way the branches can go. A tip check or if-flag opens its branches; click a branch heading to add into it.
2. Errors (⛔, e.g. a place collected twice, H2; different park points, K1; a move after branches that end in different
   places, V1) and warnings (⚠, e.g. no standard route: driven straight) show on the move and in the Check card.
3. Tweak numbers on the **Blocks** tab or by dragging on the map. Each changed number is kept as that move's **tuned
   value** (shown under Selected move, with Reset) and survives rebuilding. Adding, removing or moving blocks by hand
   marks the plan "changed by hand"; the next move edit asks before rebuilding.
4. **Standard routes** (`tools/planner/routes.js`, `window.PLAN_ROUTES`: `routes[to][from]` for shoot at / tip check
   gotos, `park[at][from]` for park; heading, via points, speed cap). Where a move has none, its goto is driven
   straight (a warning). Tune that goto, then **Save as standard route** (on the goto under Selected block, or under
   Selected move): it writes `routes.js` (project folder, else a download to move over it; commit it), the move drops
   its tuned path, and from then on every plan that goes that way gets it. A tuned goto that already has a route offers **Update standard route** instead; plans
   that already used the old route keep their path as a tuned value when next opened, until Reset tuned values.
   Also routed: the Garden corner approach (`routes.gardenCorner`) and leg 1 of the Left flower approach, to its
   staging point (`routes.leftStage`); leg 2, the straight square run in to the flower (F2), stays fixed. Not routed
   (fixed in `moves.js`): cross (its flower-down wait is timed to the path, down at least 1 s before the end) and the top flower cycle.
5. Check the time and warnings, run `python tools/playbook/check.py tools/plans/<name>.json`, Save, commit, push with
   `python tools/plan_push.py push`.
6. A new kind of move goes into `moves.js` (the move's case in `build()`), then `node tools/planner/moves_test.js` must
   still rebuild the 8 plans block for block.

The recipes in `recipes/` and `build.py` made the first 8 plans. `build.py` now skips any plan that has moves (unless
`--force`), and the recipes are kept as the record of why each plan is as it is.

## Roadmap: a tool for writing autos (agreed 2026-12-06)

**Status 2026-12-07:** built in JavaScript straight away rather than Python first (the planner can't run Python, so
the moves would have been written twice): `tools/planner/moves.js` and the Playbook tab. Done: the moves stored in the
plan (`moves`, each with an `id` and its `tune`), every block tagged with its move, the place-aware Add buttons, plain
English errors, number edits kept as tuned values, hand edits flagged, the Blocks tab grouped by move (a colored side
bar and the move's name above its first block), the selected move drawn wide on the map. The 8 plans carry their
moves (`moves_test.js --write`). Not yet: the automatic plan name, `new NAME --like OTHER` (use Save under a new name),
partner time windows, porting the `check.py` rules into the planner.

Today a recipe is written in words and Claude turns it into a `build.py` function. The goal is a planner where the
team builds an auto from moves directly. It is reached in two steps, and the first is built so the second follows.

### Step 1: the recipe's move list is the source, read by `build.py`
- The **Moves** text (as in each recipe now) becomes real input: `build.py` reads it, with no Python per recipe.
- **No `from …`:** `build.py` knows where the robot is (and whether the flower is up or down) after each move and
  picks the move's version (vias, staging) from that.
- **Plain-English errors** naming the move and the fix, e.g. "`harvest topFlower`: the robot is at the garden end,
  cross first", "`park left` here but `park right` on another branch (K1)". `check.py` still runs on the result.
- `build.py new NAME --like OTHER` starts a recipe from an existing one.
- **The moves are stored in the plan file**, as a `moves` list next to the generated `blocks` (the robot ignores it,
  like `locked`; `plan_push.py` passes it through). The recipe text is a readable view of that list, not a second copy.
- **Tuned values belong to a move**: a number changed in the planner (a timeout, a via point, a speed) is kept with
  the move it came from and reused on every rebuild. This replaces "copy changed numbers into the recipe by hand".
- **Hand edits:** a structural edit to the blocks (add, remove, reorder) marks the plan "edited by hand" and a rebuild
  warns that it would undo it; a number edit on a block that came from a move becomes that move's tuned value.
- **Each generated block records the move it came from** (e.g. `"move": 3`, the index into `moves`; the robot ignores
  it). Number edits go to the right move this way, and the Blocks tab can show the moves (step 2).

### Step 2: a Moves tab in Stinger (the planner)
- The planner gets tabs. **Moves** (the main screen): the map and a Moves pane. **Blocks**: today's block list, for
  checking, backup, playback and fine-tuning.
- The Moves pane offers only the moves that make sense from where the robot is (e.g. at the garden end with the flower
  up: `harvest gardenCorner`, `harvest leftFlower`, `tipCheck`, `cross toLoading`, `park`). A `tipCheck` opens Up /
  Tipped branches, filled the same way.
- **On the Blocks tab the moves stay visible:** the blocks of one move are marked as a group, by a solid side bar or
  a faint background color (alternating colors from move to move, inside branches too), with the move's name on its
  first block. Selecting a move on the Moves tab highlights its blocks, and its paths on the map. Blocks added by hand
  have no move and no color, so they stand out.
- Each move shows on the map at once as its blocks, with the rule checks and the 30 s time live. The plan name is
  built from the choices (match, start, role, park), following the naming code.
- The moves and rules are ported from Python to JavaScript (the planner runs from a file and can't run Python),
  following the move language settled in step 1. Once the planner builds plans itself, `build.py` is retired or kept
  only as a command-line checker, so there is one copy of the moves to keep in step.
