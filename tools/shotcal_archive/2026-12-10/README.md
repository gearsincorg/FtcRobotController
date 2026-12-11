# Shooter calibration archive, 2026-12-10

Snapshot of the shooter calibration data and SHOT_TABLE versions from the evening of 2026-12-10,
and the straight-line RPM that was then field-tested and adopted.

**Tested result: see `TESTED.md`.** The straight line (RPM = 13.27 x in + 3719, held at 4038 below 24 in)
was field-tested 2026-12-10 and works well; it is the RPM in SHOT_TABLE now.

## Raw calibration data (from the Control Hub, /sdcard/FIRST/shooter_cal.csv)
- `shooter_cal_hub_2026-12-10.csv`: full hub file pulled 2026-12-10 (20 best shots). This is the most
  reliable record. It adds the 2026-12-10 19:40 shot at 33.2 in (4248 RPM, hood 10.2).
- `shooter_cal_pull_2026-12-09.csv`: the earlier pull (tools/shooter_cal.csv, 17 rows, 12-09 to 18:24).
- `shotcal_reconstructed_2026-12-09.csv`: hand-reconstructed 12-09 set that the cubic fit used.
  Note: its 73.4 in row says hood 24.0, but the hub file says 22.0.

## SHOT_TABLE versions (dist_in, rpm, hood_deg, tof_s, comment)
- `shot_table_original.csv`: cubic-fit table in the code before 2026-12-10's changes.
- `shot_table_half_boost.csv`: original + RPM bias centred on 33 in (+75 at 33 in, tapering to 0
  by 54 in and to ~0 below 18 in). Tried after a retest showed 33 in needed about +100 RPM.
- `shot_table_tested_2026-12-10.csv`: the field-tested table now in the code (same rows as `shot_table_straight_line.csv`).
- `shot_table_straight_line.csv`: what went into the code next (TESTED OK). RPM = 13.27 * in + 3719, a least-squares
  line through the half-boost table from 24 in to 96 in (the 4 rows below 24 in were ignored),
  held at the 24 in value (4038) below 24 in. Hood and flight time are unchanged from the original.

## Plots
- `cal_compare_2026-12-10.png`: hub data vs original table vs reconstructed data (RPM and hood).
- `rpm_bias33_old_vs_new.png`: full +150 bias at 33 in (judged too aggressive).
- `rpm_bias33_half_old_vs_new.png`: half (+75) bias.
- `rpm_half_bias_linefit.png`: half-boost table vs best-fit line through all 29 rows.
- `rpm_half_bias_linefit_24up.png`: same, fit from 24 in up (the line that was adopted).
- `rpm_line_vs_original.png`: adopted line vs original table.

`fit_line.py` recomputes the line from `shot_table_half_boost.csv`.
