# SHOT_TABLE RPM: straight line, field-tested 2026-12-10

**Status: tested on the field the evening of 2026-12-10 on GEARSINC-1's build. Mr Phil: "The straight
line numbers work great."** This is the RPM now in `ShooterSubsystem.SHOT_TABLE`.

## The line
- RPM = 13.27 x distance (in) + 3719 (exact fit: 13.2749 x d + 3719.35, rounded per row)
- Fit: least squares through the half-boost table rows from 24 in to 96 in (25 rows; the 4 rows below 24 in ignored)
- Below 24 in: RPM held flat at the 24 in value, 4038 (the line would fall to 3879 at 12 in, below any calibrated shot)
- Hood angle and flight time columns: unchanged from the original cubic-fit table
- `SHOT_RPM_SCALE` = 1.0, so these are the RPMs the flywheel is asked for
- Full table: `shot_table_tested_2026-12-10.csv` (dist_in, rpm, hood_deg, tof_s)

## What it replaced
| Range | Original (cubic fit) | Half-boost trial | **Tested line** |
|---|---|---|---|
| 24 in | 4028 | 4042 | **4038** |
| 30 in | 4066 | 4128 | **4118** |
| 33 in | 4096 | 4171 | **4157** |
| 36 in | 4131 | 4202 | **4197** |
| 96 in | 4981 | 4981 | **4994** |

## How we got here (2026-12-10)
1. Shots at about 33 in looked wrong. The newest hub calibration shot (19:40, 33.2 in) was 4248 RPM,
   hood 10.2; the table had 4096 RPM, hood 10.1. Hood matched, RPM was low.
2. A retest showed 33 in needed at least +100 RPM.
3. A +150 bias centred on 33 in was too aggressive; a +75 (half) bias was tried
   (`shot_table_half_boost.csv`).
4. A straight line was fitted through the half-boost table from 24 in up (RMS 20 RPM, max 35 RPM
   from it). Against the original table it is +61 at 33 in, +66 at 36-39 in, -35 at 72 in, +13 at 96 in.
5. That line went into the code and was field-tested: works well.

See `README.md` for every file in this folder and the plots.
