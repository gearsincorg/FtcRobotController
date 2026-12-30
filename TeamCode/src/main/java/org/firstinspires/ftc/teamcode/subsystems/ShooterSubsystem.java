package org.firstinspires.ftc.teamcode.subsystems;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.FunctionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.StartEndCommand;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.teamcode.util.ServoSettings;

import java.util.Locale;
import java.util.function.BooleanSupplier;

/**
 * Steerable shooter: turret (motor + encoder), hood (servo) and a single flywheel motor.
 *
 * Aiming uses Pedro odometry and a known hive-Cell location.  While TRACKING, every scheduler
 * loop (periodic) computes a firing solution:
 *   - Shoot on the move: the robot's field velocity is carried by the game piece, so we aim at a
 *     "virtual target" = target - robotVelocity * flightTime (iterated a few times).
 *   - Distance to the virtual target selects flywheel speed, hood angle and flight time from
 *     an interpolated lookup table (SHOT_TABLE).
 *   - The turret angle (from its zero, + is CCW) points at the virtual target, with a
 *     feedforward that counter-rotates the turret while the chassis turns.
 *
 * Re-zero mid-match: a magnet sensor (TURRET_HOME_NAME) sees a magnet on the turret over a band of
 * angles; rezeroTurret() / rezeroTurretCommand() finds the band's edge and moves the zero so the edge
 * reads its calibrated angle (TURRET_HOME_EDGE_*_DEG, from Turret Home Cal).
 *
 * Homing: homeTurret() zeroes the encoder where the turret is
 * now, and the turret MUST be centered by hand first (its zero, the middle of its travel, where the
 * shooter points TURRET_ZERO_RAD from robot forward: straight backwards).  Auto homes at every
 * init; other opmodes home only if nothing has since the app started (turretHomed), so teleop keeps
 * the count auto left (the hub keeps encoder counts between opmodes).  Every aim (turret or
 * chassis) allows for the TURRET_ZERO_RAD offset.
 *
 * Turret range (TURRET_ENABLED): the cabling limits travel to TURRET_MIN/MAX_RAD (+-190 deg while testing).
 * The turret angle is continuous (it doesn't wrap at +-180), so it follows the goal smoothly:
 *   - Not shooting: kept within +-180 deg (plus TURRET_FLIP_MARGIN_RAD, so it doesn't flip back
 *     and forth when the goal is right in front).  Past that it flips: a full 360 to the same aim
 *     from the other side.
 *   - Shooting (shoot held): never flips (it would miss shots); it follows the goal up to the
 *     soft limits, and past them it stays at the limit and getAimError() asks the chassis to turn
 *     the rest (teleop point-at-goal, auto aimAtGoalCommand).
 *
 * Intake and transfer (feeding balls) are handled by IntakeSubsystem.
 *
 * Units (2026-12-30): people set and read the flywheel as WHEEL SPEED in m/s, the speed of the wheel's surface
 * (pi x diameter x RPM / 60; not the ball's speed), and the hood in degrees from HORIZONTAL (90 = straight up,
 * smaller = flatter).  The speed loop, its gains and tolerances work in flywheel RPM inside.
 */
public class ShooterSubsystem extends SubsystemBase {

    // #########################################################################
    // ##  FEATURE SWITCHES - true / false settings to change in a hurry
    // ##  Search the project for "FEATURE SWITCHES" to find them all.
    // ##  Re-deploy after changing one.  "Match" = the setting for a match.
    // #########################################################################

    // ---- FLYWHEEL_VERSION ------------------ Match: the shooter on the robot
    //  V1    : the original shooter.
    //  V2    : the new shooter (72 mm flywheel, 1:1 drive; 2026-12-30).
    //  Picks every byVersion(V1 value, V2 value) setting (search for byVersion:
    //  flywheel, hood, transfer), the shot table (SHOT_TABLE_V1 / _V2), the saved
    //  hood points and Shooter Calibration's data file.
    public enum FlywheelVersion { V1, V2 }
    public static final FlywheelVersion FLYWHEEL_VERSION = FlywheelVersion.V2;

    // ---- TURRET_MOTOR_OFF -------------------------------------- Match: false
    //  true  : the turret motor never gets any power, not even to hold its
    //          position, and the chassis aims (TURRET_ENABLED is false).  Fix the
    //          turret at its zero (straight backwards) by hand.
    //  false : the turret motor works.
    //  Now: off with V2 (first tests, 2026-12-30), on with V1.
    public static final boolean TURRET_MOTOR_OFF  = byVersion(false, true);

    // ---- TURRET_ENABLED ----------------------------------------- Match: true
    //  Always false while TURRET_MOTOR_OFF.  Set it to false to stop the turret
    //  aiming but keep its motor holding it at 0.
    //  true  : the turret aims the shooter and the driver controls the heading,
    //          except while shooting with the turret at a soft limit (then the
    //          chassis turns the rest).  isReady() checks the turret is on
    //          target and can reach it.
    //  false : the turret is held at 0 (backwards) and the chassis turns to aim
    //          instead; isReady() checks the heading (if setRequireChassisAim).
    public static final boolean TURRET_ENABLED    = !TURRET_MOTOR_OFF;

    // ---- TURRET_SIMULATED -------------------------------------- Match: false
    //  true  : the turret motor and hood servo are still commanded, but the
    //          angle is read back as commanded (no encoder).  TEST ONLY.
    //  false : the real turret encoder is used.
    public static final boolean TURRET_SIMULATED  = false;

    // ---- SHOOTER_SIMULATED ------------------------------------- Match: false
    //  true  : the flywheel is still commanded, but its speed is read back as
    //          commanded, so isAtSpeed() follows the command.  TEST ONLY.
    //  false : the real flywheel encoder is used.
    public static final boolean SHOOTER_SIMULATED = false;

    // ---- BOOST_ENABLED ------------------------------------------ Match: true
    //  true  : after a ball leaves, the flywheel runs at full power until it is
    //          back at speed.
    //  false : the normal speed loop only (slower recovery after each ball).
    public static final boolean BOOST_ENABLED     = true;

    // #########################################################################
    // ##  END OF FEATURE SWITCHES
    // #########################################################################

    /** The V1 or the V2 value of a setting, whichever FLYWHEEL_VERSION says. */
    public static double  byVersion(double v1, double v2)   { return isV2() ? v2 : v1; }
    public static int     byVersion(int v1, int v2)         { return isV2() ? v2 : v1; }
    public static boolean byVersion(boolean v1, boolean v2) { return isV2() ? v2 : v1; }
    public static boolean isV2() { return FLYWHEEL_VERSION == FlywheelVersion.V2; }

    // == Shot table ==========================================================
    // Multiplies every wheel speed read from the shot table in use (the table itself is unchanged).
    public static final double SHOT_SPEED_SCALE = 1.0;

    // == Field targets ========================================================
    // Goal locations in Pedro coordinates (inches, origin at a field corner, 0-144).
    // RED side is x = 60, BLUE side x = 84.  Blue is red with y flipped about 72.
    // Each alliance has two goals; we aim at the nearer one.
    public static final Pose RED_GOAL_AUDIENCE  = new Pose(59.375, 55.5);
    public static final Pose RED_GOAL_FAR       = new Pose(59.375, 88.5);

    // Only switch to the other alliance goal when it is this much closer (inches), so the
    // target doesn't flicker when the robot is about equidistant.
    private static final double GOAL_SWITCH_HYSTERESIS = 6.0;

    // Turret pivot location relative to robot center (inches, x = forward, y = left).
    private static final double TURRET_OFFSET_X = 0.0;
    private static final double TURRET_OFFSET_Y = 0.0;

    // Direction the shooter points, relative to robot forward (+ is CCW), with the turret at 0.
    // 180 deg: the shooter faces straight backwards, so the chassis aims its back at the goal.
    public static final double TURRET_ZERO_RAD = Math.toRadians(180);

    // == Turret ==============================================================
    private static final double AIM_TOLERANCE_RAD     = Math.toRadians(5);   // chassis aim (turret disabled)

    // Encoder ticks per radian of turret rotation.  Bare goBILDA motor (28 ticks per motor rev,
    // encoder on the motor) through two reductions: 20T -> 40T, then 24T -> 176T, so
    // (40/20) x (176/24) = 14.667 motor revs per turret rev: 410.7 ticks per turret rev, 65.4 per
    // radian (about 1.1 ticks per degree).
    private static final double TURRET_MOTOR_TICKS_PER_REV = 28;
    private static final double TURRET_GEAR_RATIO     = (40.0 / 20.0) * (176.0 / 24.0);   // motor revs per turret rev
    private static final double TURRET_TICKS_PER_RAD  = TURRET_MOTOR_TICKS_PER_REV * TURRET_GEAR_RATIO / (2 * Math.PI);
    private static final double TURRET_MIN_RAD        = Math.toRadians(-260);
    private static final double TURRET_MAX_RAD        = Math.toRadians( 260);

    // == Turret home sensor ====================================================
    // A magnet sensor on the frame (config name TURRET_HOME_NAME, Expansion Hub digital 1) and a
    // magnet on the turret, so the zero can be found again mid-match without centering by hand
    // (rezeroTurret()).  The magnet is not at the turret's zero and the sensor sees it over a wide
    // band, so what is used is the EDGE of that band: the turret angle where the sensor turns on,
    // which differs with the direction of approach (the band's two ends, plus any hysteresis).
    // Both are measured by "Turret Home Cal" (Util/TurretHomeCalOpMode) with the turret centered by
    // hand, then pasted below.  Every edge is taken approaching at HOME_MEASURE_RAD_S, in calibration
    // and in use alike, so the sensor's delay is the same both times and cancels.
    public static final String  TURRET_HOME_NAME       = "turretHome";
    // getState() while the magnet is in range (magnetic limit switches pull the line low).
    public static final boolean TURRET_HOME_SEEN_STATE = false;
    // Turret angle (deg from the true zero, + CCW) where the sensor turns on while the turret moves
    // + (EDGE_UP) or - (EDGE_DOWN).  NaN = not calibrated: rezeroTurret() refuses.  Not final, so
    // Turret Home Cal can use what it just measured without a redeploy.
    public static double TURRET_HOME_EDGE_UP_DEG   = -19.72;
    public static double TURRET_HOME_EDGE_DOWN_DEG = 5.7;
    // The search can't trust the zero (after a reset it may be anywhere in the travel), so it
    // ignores the soft limits and uses the cable as the stop: it turns clockwise (-) first with no
    // angle limit, at most HOME_MAX_POWER, and a turret that hasn't moved HOME_STALL_RAD in
    // HOME_STALL_S is at the end of the cable; then it searches counter-clockwise (+) the same way.
    private static final double HOME_SEEK_RAD_S     = Math.toRadians(60);  // looking for the band
    private static final double HOME_MEASURE_RAD_S  = Math.toRadians(20);  // the slow run onto the edge
    private static final double HOME_BACKOFF_RAD    = Math.toRadians(8);   // past the edge before the slow run
    private static final double HOME_EXIT_MAX_RAD   = Math.toRadians(200); // a band wider than this = sensor fault
    private static final double HOME_MAX_POWER      = 0.35;  // turret power limit while homing (low: it may meet the cable)
    private static final double HOME_STALL_RAD      = Math.toRadians(2);   // moved less than this ...
    private static final double HOME_STALL_S        = 0.4;                 // ... for this long = stalled
    private static final double HOME_TIMEOUT_S      = 40;
    // Where the clockwise cable stop is (deg from the true zero, roughly).  A re-zero that stalls there
    // without seeing the magnet takes this as a rough zero and moves back at HOME_FAST_RAD_S (full
    // power: away from the stop) to HOME_FAST_MARGIN_DEG clockwise of the UP edge, then seeks + onto
    // the magnet.  The margin covers how roughly the stop is known.
    public static double HOME_CW_STOP_DEG           = -280;
    private static final double HOME_FAST_RAD_S     = Math.toRadians(180);
    private static final double HOME_FAST_MARGIN_DEG = 45;
    public  static final int    HOME_CAL_PAIRS      = 3;   // calibration measures each edge this many times
    // Turret loop gains (the defaults; the loop uses the instance fields below, which TurretTuneOpMode
    // can change live through turretParams()).  First tuned with Turret Tune, 2026-11-24, 12.4 V
    // (Kp 1.2, Ki 1.0, Kd 0.11, Ks 0.14) on 10 and 20 deg steps.  2026-11-27, 12.6 V: on 45-90 deg
    // steps those ran at full power, then stalled a few degrees short on static friction until the
    // integral freed the turret (jump, pause, jump); retuned to Kp 1.3, Ki 2.0, Ks 0.05 (Kd kept;
    // 0.08 overshot 7%).  A motion profile was tried and removed.  KV from the Kv test: 0.2033,
    // then 0.205 with it applied, so the tracking lag is cancelled (Plant ID's 1/K guess was 0.057).
    // 2026-11-30, 12.7-12.9 V, tuned with Turret Link at the real ~25 ms loop (tools/turret_runs/journal.md):
    // D_FILTER 0.3 -> 0.7 (D came too late, so the turret braked early and bounced back ~11 deg), then
    // Kd 0.11 -> 0.065 (overdamped once D was on time; 0.05 rang), Ks 0.10 -> 0.12 (0.14 hunted), Ki 1.5 -> 2.5,
    // Kv 0.205 -> 0.15 (0.205 led the target).  KV_TRANS 1.0 from straight passes (0.7 left 2.0 deg per rad/s,
    // 0.85 0.4, 1.0 -0.2).  These depend on the loop time.  Before: Kp 1.2, Ki 1.5, Kd 0.11, Ks 0.10, Kv 0.205.
    public static final double TURRET_KP          = 1.2;    // power per radian of error
    public static final double TURRET_KI          = 2.5;    // power per radian of error, per second
    public static final double TURRET_KD          = 0.065;  // power per rad/s of turret speed (on the measurement)
    public static final double TURRET_KS          = 0.12;   // power to break static friction, added in the direction of the error
    public static final double TURRET_KV          = 0.15;   // power per rad/s of chassis turn
    private static final double TURRET_I_ZONE_RAD   = Math.toRadians(10);  // integral only builds within this error
    private static final double TURRET_I_MAX_POWER  = 0.2;                 // and is clamped to this power
    private static final double TURRET_D_FILTER     = 0.7;                 // 0..1: weight of the newest speed sample
    // No Ks push inside this error.  It must be more than half an encoder tick (0.44 deg): the angle is
    // only read in ticks, so when the target falls between two ticks, a narrower deadband has no tick
    // inside it and Ks (about breakaway) pushes the turret back and forth for ever (seen 2026-11-24 with
    // 0.3 deg on 10 and 20 deg steps).  0.6 tick (0.53 deg): the nearest tick is always inside.
    public static final double TURRET_KS_DEADBAND_RAD = 0.6 / TURRET_TICKS_PER_RAD;
    private static final double TURRET_MAX_POWER      = 0.8;
    // Terms added 2026-11-30 for Turret Link; 0 = off.
    //   KV_TRANS   0..1: share of Kv applied to the aim's turning caused by driving past the goal
    //              (chassis rotation always gets all of Kv).
    //   LATENCY_S  aim this far ahead in time (the pose is from the end of the last loop, and the motor lags).
    //   KS_RAMP    Ks grows from 0 at the deadband to full over this much error (0 = full at once).
    public static final double TURRET_KV_TRANS    = 1.0;
    // Lead-change feed-forward (2026-12-03): the aim point is goal - velocity x flight time (~0.7 s), so
    // when the robot speeds up or stops it moves tens of degrees in a fraction of a second, which
    // KV_TRANS (it takes the aim point as fixed) knows nothing about.  The turret then trailed by up to
    // 30 deg and took ~0.5 s to catch up after a stop (FULL teleop logs 2026-11-30).
    //   KV_LEAD    0..1+: share of Kv applied to the turning caused by that movement of the aim point
    //              (measured by differencing it every loop; 0 = off).
    //   LEAD_FILTER 0..1: weight of the newest sample of that rate (velocity is noisy; lower = smoother
    //              but later).
    public static final double TURRET_KV_LEAD     = 1.0;  // 0 = no lead feed-forward
    private static final double TURRET_LEAD_FILTER = 0.5;
    private static final double TURRET_LEAD_RATE_MAX = 8.0;   // rad/s, sanity clamp
    // Battery compensation (2026-11-30): the turret loop's power is in units of "power at this battery
    // voltage", and the gains were tuned at 12.7-12.9 V.  The motor's speed per power is proportional
    // to the battery voltage, so the power sent to the motor is the loop's power x NOMINAL / volts
    // (limited to TURRET_VOLTS_SCALE_MAX).  Teleop logs showed the tracking lag growing from about 1
    // deg per rad/s at 11.7 V+ to 4-5 at 10-11 V.  0 = off.
    public static final double TURRET_NOMINAL_VOLTS = 12.8;
    private static final double TURRET_VOLTS_SCALE_MAX = 1.5;
    public static final double TURRET_LATENCY_S   = 0;
    // Ks ramps in over this much error past the deadband (0 = full Ks at once).  0.02 rad since
    // 2026-12-03: FULL logs showed the turret hunting as a move ended (error flipping sign every
    // loop, +-1..3 deg, Ks +-0.12 kicking it ~3 encoder ticks past a 1-2 tick error).  0.03 cut the
    // chatter ~40% but left the turret ~0.35 deg further off when still, so 0.02.
    public static final double TURRET_KS_RAMP_RAD = 0.02;
    private static final double TURRET_TOLERANCE_RAD  = Math.toRadians(5);
    // Not shooting: the turret is kept within +-180 deg; it flips only once the aim is this far past
    // 180, so it doesn't flip back and forth with the goal straight ahead.  Keep 180 + this inside
    // TURRET_MIN/MAX_RAD.
    private static final double TURRET_FLIP_MARGIN_RAD = Math.toRadians(30);

    // == Flywheel ============================================================
    // The encoder is on the motor; a belt drives the flywheel.  What people see and set (the shot table,
    // Shooter Calibration, telemetry) is wheel speed in m/s: speedToRpm() / rpmToSpeed() convert it.  The
    // control loop below (targets, tolerances, gains) is in FLYWHEEL RPM; only the conversions below know
    // about the motor.
    //   MOTOR_TICKS_PER_REV : encoder ticks per motor rev (28 for a bare goBILDA 5203 / REV motor)
    //   FLYWHEEL_GEAR_RATIO : flywheel revs per motor rev (> 1 for a speed increaser, e.g.
    //                         motor pulley 36T / flywheel pulley 24T = 1.5).  4/3 (1:1.333) since
    //                         2026-11-17.  Before that it was really 48:29 (1.655), though the
    //                         code said 1.0 and then 1.5; the calibration data is corrected for it.
    // Check with util/FlywheelTestOpMode: at full power the motor RPM it shows should be close to
    // the motor's free speed.
    public static final double MOTOR_TICKS_PER_REV  = 28;
    public static final double MOTOR_FREE_RPM       = 5500;
    public static final double FLYWHEEL_GEAR_RATIO  = byVersion(4.0 / 3.0, 1.0);

    /** Flywheel RPM -> motor encoder ticks/s (what setVelocity takes). */
    public static double rpmToTicksPerSec(double flywheelRpm) {
        return flywheelToMotorRpm(flywheelRpm) * MOTOR_TICKS_PER_REV / 60.0;
    }
    /** Motor encoder ticks/s (what getVelocity returns) -> flywheel RPM. */
    public static double ticksPerSecToRpm(double tps) {
        return motorToFlywheelRpm(tps * 60.0 / MOTOR_TICKS_PER_REV);
    }
    /** Diameter of the wheel that touches the ball (mm). */
    public static final double FLYWHEEL_DIAMETER_MM = byVersion(50.0, 72.0);

    /** Wheel speed (m/s, at the wheel's surface) -> flywheel RPM. */
    public static double speedToRpm(double mps) { return mps * 60000.0 / (Math.PI * FLYWHEEL_DIAMETER_MM); }
    /** Flywheel RPM -> wheel speed (m/s, at the wheel's surface). */
    public static double rpmToSpeed(double flywheelRpm) { return flywheelRpm * Math.PI * FLYWHEEL_DIAMETER_MM / 60000.0; }

    public static double flywheelToMotorRpm(double flywheelRpm) { return flywheelRpm / FLYWHEEL_GEAR_RATIO; }
    public static double motorToFlywheelRpm(double motorRpm)    { return motorRpm * FLYWHEEL_GEAR_RATIO; }

    /** Flywheel speed with the motor at its free speed (no load); nothing can be asked above this. */
    public static final double FLYWHEEL_MAX_RPM = MOTOR_FREE_RPM * FLYWHEEL_GEAR_RATIO;
    public static final double FLYWHEEL_MAX_SPEED = rpmToSpeed(FLYWHEEL_MAX_RPM);   // m/s
    private static final double RPM_TOLERANCE          = byVersion(200, 200);   // isAtSpeed(): within this of the target (was 400; 400 tried 2026-12-27 17:24: no SPINUP in a volley, but the last balls were shot 240-385 RPM low and accuracy dropped, and balls still hung)
    private static final double FLYWHEEL_IDLE_POWER    = 0.0;

    // Speed control: our own loop, run once per robot loop in periodic(), with the motor in
    // RUN_WITHOUT_ENCODER (the hub's velocity PIDF is not used).  We replaced the hub's loop
    // (2026-11-17) because it has no battery compensation, its P was far too weak to matter
    // (P 3 = 2.5% power for an 880 RPM error), and every boost changed the motor mode, which reset
    // its integrator, so the flywheel sagged ~880 RPM for seconds after each volley.
    //
    //   power = (KS + KV * commandRPM) / volts                     feedforward: the volts that speed
    //                                                             needs, as a fraction of the battery
    //         + KP * (commandRPM - actualRPM)                    proportional, in power per RPM
    //         + integral                                         KI * error * dt, clamped to
    //                                                             +-I_MAX_POWER; only builds within
    //                                                             I_ZONE_RPM of the command and
    //                                                             is frozen while ramping/boosting
    // clipped to 0..1 (never reverse power on the belt).  While boosting: BOOST_POWER.
    //
    // KS / KV: fit to a 1000-6000 RPM sweep on a fresh battery (2026-11-17 15:57 calibration log;
    // within 0.3 V of a straight line over the whole range; KV 0.00149 then, at ratio 1.5).  With the
    // 4/3 pulleys the load dropped: KV 0.00116 from the 2026-11-17 21:48 teleop log (7.1 V at ~4000
    // RPM with KS 2.45; only ~300 RPM of targets, so KS is unchecked: re-sweep).  The log
    // has power and volts, and `python tools/shotlog.py` prints a KS / KV fit from the steady
    // stretches: paste it in here.  The feedforward should do nearly all the work; P and I only
    // trim.  Battery volts are read every VOLTS_PERIOD_S (it costs a hub call; not in the bulk read).
    // 2026-12-02: KS 3.14 / KV 0.00136 from the 16:15 teleop log (fresh battery, transfer empty so
    // no boost; static stops at 3973, 4256 and 5165 RPM needed 8.6, 8.8 and 10.2 V, a straight
    // line within 0.15 V).  The old 2.45 / 0.00116 was ~1.5 V short, which left the integral
    // pinned near its clamp (+0.11..0.14) and, with a full intake, the speed ~30 RPM under target,
    // so the noise kept tripping boost (hunting).  Logs from earlier that day (before the battery
    // swap and emptying the transfer) needed 7.1-7.6 V at 4400 RPM and, at 14:51, 9.1 V, so check
    // this against the next logs.
    // V2 (2026-12-30) is an ESTIMATE until it has been run: the same KS, and V1's KV per MOTOR RPM (x 4/3, since V2
    // is 1:1).  Get the real pair from the KS / KV fit `python tools/shotlog.py` prints.
    private static final double NOMINAL_VOLTS          = 12.0;
    private static final double FLYWHEEL_KS            = byVersion(3.14, 3.14);        // volts (the line's offset, not a true stiction value)
    private static final double FLYWHEEL_KV            = byVersion(0.00136, 0.00181);  // volts per flywheel RPM
    private static final double FLYWHEEL_KP            = byVersion(0.0005, 0.0005);    // power per RPM of error (10% per 200 RPM)
    private static final double FLYWHEEL_KI            = byVersion(0.0003, 0.0003);    // power per RPM*s of error
    private static final double FLYWHEEL_I_MAX_POWER   = 0.15;    // integral limit (power)
    private static final double FLYWHEEL_I_ZONE_RPM    = 300;     // integral builds only this near the command
    private static final double MIN_VOLTS              = 8.0;     // floor for the compensation (bad reading)
    private static final double VOLTS_PERIOD_S         = 0.25;
    private static final double POWER_MIN_STEP         = 0.005;   // skip smaller power changes (saves a hub write)

    // Boost: while allowed (setBoostSupplier: shoot held or the intake full), if the speed falls
    // more than BOOST_ENTER_RPM below the target (a ball just left, or the target rose), the
    // flywheel runs at BOOST_POWER until it is at or above the target (BOOST_EXIT_RPM 0), then the
    // loop above takes over again with nothing reset.  The speed reading moves in ~64 RPM steps, so
    // BOOST_ENTER_RPM must be more than one step (at 50, one step down started it and it chattered
    // on and off every 0.2-0.3 s while full).  Switched by BOOST_ENABLED (FEATURE SWITCHES,
    // top of this class).
    // Two entry thresholds (2026-12-02): while shoot is held (setShootingSupplier) boost starts at
    // BOOST_ENTER_RPM, so a shot never waits longer than it has to.  Not shooting (only the intake
    // full allows it) it starts at BOOST_ENTER_IDLE_RPM: at idle the speed reading's noise (down to
    // -116 RPM in the 2026-12-02 logs, even with the feedforward right) kept tripping the lower one
    // 1-2 times a second; a real dip or target jump is far bigger.
    private static final double BOOST_ENTER_RPM        = 100;   // start boost this far below target while shooting
    private static final double BOOST_ENTER_IDLE_RPM   = 150;   // same, when not shooting (full, waiting)
    private static final double BOOST_EXIT_RPM         = 0;     // stop once at or above the target
    private static final double BOOST_POWER            = 1.0;

    // Spin-up ramp: the flywheel is heavy, and asking for full speed from a standstill slips the
    // belt.  So when it starts from (nearly) stopped, below RAMP_START_RPM, the speed asked of the
    // loop (commandRPM) rises at RAMP_RPM_PER_S, but never more than RAMP_MAX_LEAD_RPM above the
    // measured speed (it used to run 1200 RPM ahead, which wound up the hub's integrator and
    // overshot 650 RPM), until it reaches the target; boost and the integral are off while
    // ramping.  Once running, speed changes are not ramped.  Tune RAMP_RPM_PER_S up until the belt
    // just starts to slip, then back off.
    private static final double RAMP_START_RPM         = 300;
    private static final double RAMP_RPM_PER_S         = byVersion(4000, 4000);
    private static final double RAMP_MAX_LEAD_RPM      = 1000;

    // == Hood ================================================================
    // Hood angle is in degrees from HORIZONTAL: 90 = straight up, smaller = flatter (since 2026-12-30; it was
    // degrees from vertical, so new = 90 - old; the servo positions are the same).  Two measured points define the
    // (linear) angle -> servo position conversion; the hood is limited to the range between them.
    // hoodAngleToServo() is the only place that knows about servo positions.
    // HOOD_SERVO_A / _B are only the defaults: values saved on the hub with the Servo Tune opmode
    // (ServoSettings) replace them, loaded in init(); V1 and V2 points are saved separately.
    public  static final double HOOD_ANGLE_A_DEG = byVersion(90.0, 90.0);
    public  static final double HOOD_SERVO_A     = byVersion(0.64, 0.64);   // V2: V1's until measured
    public  static final double HOOD_ANGLE_B_DEG = byVersion(65.0, 65.0);
    public  static final double HOOD_SERVO_B     = byVersion(0.96, 0.96);   // V2: V1's until measured
    public  static final double HOOD_MIN_DEG     = Math.min(HOOD_ANGLE_A_DEG, HOOD_ANGLE_B_DEG);
    public  static final double HOOD_MAX_DEG     = Math.max(HOOD_ANGLE_A_DEG, HOOD_ANGLE_B_DEG);

    private double hoodServoA = HOOD_SERVO_A;   // in use: saved on the hub, else the defaults
    private double hoodServoB = HOOD_SERVO_B;

    /** Servo position for a hood angle (degrees from horizontal), clipped to the calibrated range. */
    private double hoodAngleToServo(double deg) {
        deg = Range.clip(deg, HOOD_MIN_DEG, HOOD_MAX_DEG);
        double t = (deg - HOOD_ANGLE_A_DEG) / (HOOD_ANGLE_B_DEG - HOOD_ANGLE_A_DEG);
        return hoodServoA + t * (hoodServoB - hoodServoA);
    }


    // Both tables: rows sorted by distance: { distance (in), WHEEL SPEED (m/s), hood angle (deg from HORIZONTAL),
    // flight time (s) }.  Wheel speed is the speed of the flywheel's surface (see speedToRpm), so the same number
    // means the same surface speed on either shooter, and a speed found on one can be typed into both tables.
    // Measure with util/ShooterCalibrationOpMode, then run tools/shotcal.py, which rewrites everything between the
    // BEGIN/END markers below.
    // Units changed 2026-12-30 (were RPM and degrees from vertical); V1's shots are the same to within 0.2 RPM.
    // V1 flight time (4th column) set by hand 2026-12-09: quadratic through three hand-timed flights,
    // 24 in 0.65 s, 45 in 0.58 s, 83 in 0.73 s: t = 0.0001234 d^2 - 0.011848 d + 0.86327 (lowest ~0.579 s
    // near 48 in); rows outside 24-83 in are marked tof extrapolated.
    // V1 speed (2nd column) set by hand 2026-12-10 and FIELD-TESTED OK the same evening: a straight line,
    // speed = 0.03474 * dist + 9.736 m/s (it was RPM = 13.27 * dist + 3719 on the 50 mm wheel), for every row from
    // 24 in out, held flat at the 24 in value (10.571 m/s = 4038 RPM) below 24 in.
    // Record, data and plots (in RPM): BiobuzzLogs/shotcal_archive/2026-12-10/TESTED.md.
    // Running tools/shotcal.py again overwrites this tested speed line, so check that record first.
    // BEGIN GENERATED SHOT_TABLE
    private static final double[][] SHOT_TABLE_V1 = {
        {   12.0, 10.571,  90.0, 0.739 },   // extrapolated, hood 94.0 clamped, tof extrapolated, speed = line 0.03474/in + 9.736 held at 24 in value (by hand 2026-12-10)
        {   15.0, 10.571,  90.0, 0.713 },   // extrapolated, hood 91.6 clamped, tof extrapolated, speed = line 0.03474/in + 9.736 held at 24 in value (by hand 2026-12-10)
        {   18.0, 10.571,  89.4, 0.690 },   // extrapolated, tof extrapolated, speed = line 0.03474/in + 9.736 held at 24 in value (by hand 2026-12-10)
        {   21.0, 10.571,  87.2, 0.669 },   // extrapolated, tof extrapolated, speed = line 0.03474/in + 9.736 held at 24 in value (by hand 2026-12-10)
        {   24.0, 10.571,  85.2, 0.650 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   27.0, 10.676,  83.3, 0.633 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   30.0, 10.781,  81.5, 0.619 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   33.0, 10.883,  79.9, 0.607 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   36.0, 10.988,  78.3, 0.597 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   39.0, 11.092,  76.8, 0.589 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   42.0, 11.197,  75.5, 0.583 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   45.0, 11.302,  74.2, 0.580 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   48.0, 11.407,  73.0, 0.579 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   51.0, 11.509,  71.9, 0.580 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   54.0, 11.613,  70.9, 0.583 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   57.0, 11.718,  70.0, 0.589 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   60.0, 11.823,  69.1, 0.597 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   63.0, 11.928,  68.4, 0.607 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   66.0, 12.030,  67.7, 0.619 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   69.0, 12.134,  67.1, 0.633 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   72.0, 12.239,  66.5, 0.650 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   75.0, 12.344,  66.1, 0.669 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   78.0, 12.449,  65.6, 0.690 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   81.0, 12.553,  65.3, 0.713 },   // speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   84.0, 12.655,  65.0, 0.739 },   // hood 65.0 clamped, tof extrapolated, speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   87.0, 12.760,  65.0, 0.767 },   // extrapolated, hood 64.7 clamped, tof extrapolated, speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   90.0, 12.865,  65.0, 0.797 },   // extrapolated, hood 64.5 clamped, tof extrapolated, speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   93.0, 12.970,  65.0, 0.829 },   // extrapolated, hood 64.4 clamped, tof extrapolated, speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
        {   96.0, 13.074,  65.0, 0.863 },   // extrapolated, hood 64.3 clamped, tof extrapolated, speed = line 0.03474/in + 9.736 (by hand 2026-12-10)
    };
    // END GENERATED SHOT_TABLE

    // V2's table: PREDICTED 2026-12-30, not yet shot.  It comes from the flight equation fitted to the filmed V1 and
    // V2 volleys (BiobuzzLogs/shot_video/2026-12-30-flight-model), for V2 with the added grip at the ball exit: ball
    // speed 0.408 x wheel speed, launch angle 7 deg flatter than the hood.  All the video is from 70 in.
    // It needs a WORKING HOOD.  With the hood fixed at 65 deg the speeds are only right from about 84 in out; closer
    // than that use 14.4 m/s at 60 in, 14.6 at 70 in (15.0 scored 4 of 4) and 14.9 at 78 in.
    // `python tools/shotcal.py --flywheel v2` replaces it.
    // BEGIN GENERATED V2 SHOT_TABLE
    private static final double[][] SHOT_TABLE_V2 = {
        {   12.0, 12.047,  90.0, 0.622 },   // predicted, held at the 24 in speed and flight time
        {   15.0, 12.047,  90.0, 0.622 },   // predicted, held at the 24 in speed and flight time
        {   18.0, 12.047,  90.0, 0.622 },   // predicted, held at the 24 in speed and flight time
        {   21.0, 12.047,  88.6, 0.622 },   // predicted, held at the 24 in speed and flight time
        {   24.0, 12.047,  87.2, 0.622 },   // predicted
        {   27.0, 12.157,  85.8, 0.623 },   // predicted
        {   30.0, 12.267,  84.4, 0.623 },   // predicted
        {   33.0, 12.390,  83.0, 0.622 },   // predicted
        {   36.0, 12.512,  81.6, 0.620 },   // predicted
        {   39.0, 12.635,  80.2, 0.619 },   // predicted
        {   42.0, 12.782,  78.9, 0.619 },   // predicted
        {   45.0, 12.917,  77.6, 0.619 },   // predicted
        {   48.0, 13.064,  76.3, 0.619 },   // predicted
        {   51.0, 13.223,  75.1, 0.620 },   // predicted
        {   54.0, 13.382,  73.9, 0.620 },   // predicted
        {   57.0, 13.554,  72.7, 0.620 },   // predicted
        {   60.0, 13.725,  71.6, 0.622 },   // predicted
        {   63.0, 13.909,  70.6, 0.624 },   // predicted
        {   66.0, 14.093,  69.6, 0.627 },   // predicted
        {   69.0, 14.277,  68.7, 0.630 },   // predicted
        {   72.0, 14.461,  67.9, 0.636 },   // predicted
        {   75.0, 14.645,  67.2, 0.642 },   // predicted
        {   78.0, 14.828,  66.5, 0.648 },   // predicted
        {   81.0, 15.025,  65.9, 0.655 },   // predicted
        {   84.0, 15.196,  65.5, 0.666 },   // predicted
        {   87.0, 15.380,  65.1, 0.676 },   // predicted
        {   90.0, 15.551,  65.0, 0.692 },   // predicted
        {   93.0, 15.735,  65.0, 0.708 },   // predicted
        {   96.0, 15.907,  65.0, 0.725 },   // predicted
    };
    // END GENERATED V2 SHOT_TABLE

    /** The table in use. */
    private static final double[][] SHOT_TABLE = isV2() ? SHOT_TABLE_V2 : SHOT_TABLE_V1;

    // Number of iterations used to converge the shoot-on-the-move solution.
    private static final int LEAD_ITERATIONS = 3;

    public enum Mode { IDLE, MANUAL, TRACKING }

    private final OpMode   opMode;
    private final Follower drive;
    private DcMotorEx turret;
    private DcMotorEx flywheel;
    private Servo     hood;

    private Mode    mode    = Mode.IDLE;
    private boolean requireChassisAim = false;   // see setRequireChassisAim()
    private BooleanSupplier shooting = () -> false;   // see setShootingSupplier()
    private BooleanSupplier boostAllowed = () -> false;   // see setBoostSupplier()
    private boolean boosting         = false;    // flywheel at BOOST_POWER to recover speed
    private VoltageSensor battery;
    private double  volts            = NOMINAL_VOLTS;   // battery, read every VOLTS_PERIOD_S
    private final ElapsedTime voltsTimer = new ElapsedTime();
    private final ElapsedTime loopTimer  = new ElapsedTime();
    private double  ffPower          = 0;        // this loop's feedforward part of the power
    private double  integralPower    = 0;        // integral part, kept between loops
    private double  flywheelPower    = 0;        // power sent this loop
    private double  lastSentPower    = Double.NaN;
    private boolean ramping          = false;    // spinning up from a stop at RAMP_RPM_PER_S
    private double  commandRPM       = 0;        // speed asked of the closed loop (targetRPM unless ramping)
    private final ElapsedTime rampTimer = new ElapsedTime();
    private boolean redAlliance = true;
    private boolean farGoal     = true;     // which of the alliance's two goals is targeted
    private double  dFar        = 0;        // robot distance to each alliance goal (inches)
    private double  dAudience   = 0;

    // Setpoints
    private double targetRPM        = 0;
    private double targetHoodDeg    = HOOD_MAX_DEG;
    private double targetTurretRad  = 0;
    private double actualRPM        = 0;
    private double actualTurretRad  = 0;
    private double turretWantRad    = 0;    // turret angle wanted (continuous, before the soft limits)
    private double turretOverflowRad = 0;   // want - target: what the chassis must turn (at a limit while shooting)
    private boolean turretFlipping  = false; // a flip is under way (telemetry)

    // Turret loop state and live gains (see TURRET_KP).  openLoop: NaN = closed loop; else a raw power
    // for characterization (soft limits still cut it).  kvAlways: apply Kv outside TRACKING (tuning).
    private final TurretParams tp = new TurretParams();
    private double  turretOpenLoopPower = Double.NaN;
    private boolean turretKvAlways      = false;
    private double  turretIntegral      = 0;
    private double  turretDTerm         = 0;
    private double  lastTurretRad       = 0;
    private double  turretPower         = 0;    // the turret loop's power (as tuned, at nominal volts); logged
    private double  turretMotorPower    = 0;    // what was sent to the motor: turretPower x battery compensation
    private double  turretPTerm = 0, turretITerm = 0, turretKsTerm = 0, turretFfTerm = 0;   // this loop's parts (log)
    private double  turretTransRate     = 0;    // rad/s the turret must turn because the robot drives past the goal
    private double  turretRotRate       = 0;    // rad/s because the chassis rotates (-omega)
    private double  turretLeadRate      = 0;    // rad/s because the lead moves the aim point (filtered)
    private double  lastAimX, lastAimY; private long lastAimNs = 0;   // for differencing the aim point (0 = none)
    private double  turretHoldRate      = 0;    // rad/s of a tuning trajectory (holdTurretAt(rad, rate))
    private double  turretLeadRad       = 0;    // TURRET_LATENCY_S lead included in targetTurretRad
    // How old the pose behind this loop's aim is (log only): see setPoseTiming().
    private long    poseReadNs = 0;
    private double  poseAgeMs = 0, poseUpdateMs = 0;
    private boolean flywheelInhibited   = false; // tuning: TRACKING without the flywheel
    private boolean manualShot = false;          // TRACKING with these instead of the table (trackManualShot())
    private double  manualShotRPM = 0, manualShotHoodDeg = HOOD_MAX_DEG;
    private final ElapsedTime turretTimer = new ElapsedTime();

    // Static: the hub keeps the encoder count between opmodes, so one homing lasts until the app
    // restarts (power cycle or new deploy).  See homeTurret().
    private static boolean turretHomed = false;
    // Subtracted from the encoder angle (radians): rezeroTurret() moves the zero by changing this
    // instead of resetting the encoder.  Static for the same reason as turretHomed.
    private static double  turretOffsetRad = 0;

    // Home sensor and the homing state machine (see TURRET_HOME_NAME and updateHoming()).
    public enum HomeJob { NONE, REZERO, CALIBRATE }
    private enum HomeStep { SEEK, FAST, EXIT, BACKOFF, APPROACH }
    private DigitalChannel homeSensor;           // null if not in the config
    private boolean homeSeen       = false;      // this loop's reading
    private HomeJob  homeJob       = HomeJob.NONE;
    private HomeStep homeStep      = HomeStep.SEEK;
    private int     homeDir        = 1;          // +1 / -1: the way the turret is moving this step
    private double  homeStepStartRad = 0;        // angle where this step started
    private boolean homeSeekReversed = false;
    private double  homeFastEndRad   = 0;        // FAST: where the quick move back from the cable stop ends
    private double  homeStartOffsetRad = 0;      // turretOffsetRad when the job started    // SEEK: already turned round once (after a stall)
    private double  homeStallRefRad  = 0;        // stall check: angle when homeStallTimer last restarted
    private double  homeBackoffEndRad = 0;
    private double  homeLastRad    = 0;          // last loop's angle (to interpolate the edge)
    private boolean homeLastSeen   = false;
    private final ElapsedTime homeTimer       = new ElapsedTime();
    private final ElapsedTime homeLoopTimer   = new ElapsedTime();
    private final ElapsedTime homeStallTimer  = new ElapsedTime();
    private final ElapsedTime homeStatusTimer = new ElapsedTime();
    private String  homeStatus     = "";
    private final java.util.List<Double> calUp   = new java.util.ArrayList<>();   // calibration samples (deg)
    private final java.util.List<Double> calDown = new java.util.ArrayList<>();

    // Latest solution (also computed when not tracking, for telemetry and tuning)
    private double distance         = 0;
    private Shot   shot             = new Shot(0, 0, 0, HOOD_MAX_DEG);
    private double turretX          = 0;    // turret pivot, field coordinates
    private double turretY          = 0;

    // == standard Methods ===================================
    public ShooterSubsystem(OpMode myOpMode, Follower drive) {
        opMode   = myOpMode;
        this.drive = drive;
    }

    public void init() {
        targetHoodDeg = HOOD_MIN_DEG;
        ServoSettings servoSettings = new ServoSettings();
        servoSettings.load();
        hoodServoA = servoSettings.get(ServoSettings.Item.HOOD_A);
        hoodServoB = servoSettings.get(ServoSettings.Item.HOOD_B);

        // All three are always commanded; the *_SIMULATED flags only change what is read back.
        turret   = opMode.hardwareMap.get(DcMotorEx.class, "turret");
        flywheel = opMode.hardwareMap.get(DcMotorEx.class, "shooter");
        hood     = opMode.hardwareMap.get(Servo.class, "hood");

        turret.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        turret.setDirection(DcMotorSimple.Direction.REVERSE);   // before any encoder read: it sets the count's sign
        homeSensor = opMode.hardwareMap.tryGet(DigitalChannel.class, TURRET_HOME_NAME);
        if (homeSensor != null) homeSensor.setMode(DigitalChannel.Mode.INPUT);
        if (turretHomed) {
            // Keep the count from the last opmode (e.g. auto -> teleop); just read where it is.
            turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            actualTurretRad = readTurretRad();
        } else {
            homeTurret();   // first opmode since the app started: the turret must be centered now
        }

        flywheel.setDirection(DcMotorSimple.Direction.REVERSE);
        flywheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        // Our own speed loop (see FLYWHEEL_KV): plain power; the encoder is still read for speed.
        flywheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        battery = opMode.hardwareMap.voltageSensor.iterator().hasNext()
                ? opMode.hardwareMap.voltageSensor.iterator().next() : null;
        readVolts();

        // Move the hood to its flattest angle now, rather than waiting for the first periodic() after start.
        hood.setPosition(hoodAngleToServo(targetHoodDeg));

        idle();
    }

    @Override
    public void periodic() {
        long profStart = System.nanoTime();
        try {
            periodicInner();
        } finally {
            org.firstinspires.ftc.teamcode.util.LoopProfiler.add(
                    org.firstinspires.ftc.teamcode.util.LoopProfiler.Phase.SHOOTER, profStart);
        }
    }

    private void periodicInner() {

        // One read of each per loop.  Simulated: read back what was last commanded instead.
        long readStart = System.nanoTime();   // the first hardware read of the loop is the hub bulk read
        actualRPM       = SHOOTER_SIMULATED ? commandRPM : ticksPerSecToRpm(flywheel.getVelocity());
        actualTurretRad = readTurretRad();
        homeSeen        = readHomeSensor();
        if (voltsTimer.seconds() >= VOLTS_PERIOD_S) readVolts();
        org.firstinspires.ftc.teamcode.util.LoopProfiler.add(
                org.firstinspires.ftc.teamcode.util.LoopProfiler.Phase.SH_READ, readStart);

        computeSolution();

        if (mode == Mode.TRACKING) {
            targetRPM       = flywheelInhibited ? 0 : manualShot ? manualShotRPM : shot.rpm;
            targetHoodDeg   = manualShot ? manualShotHoodDeg : shot.hoodDeg;
            if (isHoming()) {
                // updateHoming() below drives the turret
            } else if (TURRET_ENABLED) {
                updateTurretTarget();
            } else {
                targetTurretRad = turretWantRad = turretOverflowRad = 0;
                clearTurretRates();
            }
        } else {
            clearTurretRates();
            turretWantRad = targetTurretRad;
            turretOverflowRad = 0;
        }
        if (isHoming()) updateHoming();
        if (turretFlipping && Math.abs(targetTurretRad - actualTurretRad) < TURRET_TOLERANCE_RAD) {
            turretFlipping = false;
        }

        updateRamp();
        updateBoost();
        applyOutputs();
        showTelemetry();
    }

    void showTelemetry() {
        if (SHOOTER_SIMULATED || TURRET_SIMULATED) {
            opMode.telemetry.addLine("SIMULATED: " + (SHOOTER_SIMULATED ? "flywheel speed " : "")
                    + (TURRET_SIMULATED ? "turret angle " : "") + "(read back as commanded)");
        }
        // Shooter  TRACKING RED FAR  45.2 in  READY
        opMode.telemetry.addData("Shooter", "%s %s %s  %4.1f in  %s",
                mode, redAlliance ? "RED" : "BLUE", farGoal ? "FAR" : "AUD", distance,
                mode == Mode.IDLE ? "" : isReady() ? "READY" : !isAtSpeed() ? "spinning up" : "aiming");
        // BLOCKED: only while a shot is wanted (fire held) and the shooter won't take a ball yet:
        // every failing check with its numbers (see blockedReason()).
        if (shooting.getAsBoolean() && !isReady()) {
            opMode.telemetry.addData("BLOCKED", blockedReason());
        }
        // Flywheel V1  10.57 T/A 10.52 m/s  hood 76.0  (wheel speed, target / actual; hood from horizontal)
        opMode.telemetry.addData("Flywheel " + FLYWHEEL_VERSION, "%5.2f T/A %5.2f m/s  pwr %.2f  hood %4.1f  %s",
                getTargetSpeed(), getActualSpeed(), flywheelPower, targetHoodDeg,
                ramping ? String.format(Locale.US, "RAMP %.1f", rpmToSpeed(commandRPM)) : boosting ? "BOOST" : "");
        // Turret target / actual (deg from its zero).  Turret enabled: want = the angle it would like
        // (before the soft limits), then FLIP (a 360 under way), LIMIT (shooting past a limit: the
        // chassis turns the rest) or turret aims.  Disabled: aim = how far the chassis must turn.
        if (TURRET_ENABLED) {
            opMode.telemetry.addData("Turret", "%4.1f T/A %4.1f  want %4.1f  %s",
                    Math.toDegrees(targetTurretRad), Math.toDegrees(getactualTurretRad()),
                    Math.toDegrees(turretWantRad),
                    turretFlipping ? "FLIP"
                            : !turretTargetReachable() ? String.format(Locale.US, "LIMIT chassis %+.0f",
                                                                       Math.toDegrees(turretOverflowRad))
                            : "turret aims");
        } else {
            opMode.telemetry.addData("Turret", "%4.1f T/A %4.1f  aim %4.1f  CHASSIS aims%s",
                    Math.toDegrees(targetTurretRad), Math.toDegrees(getactualTurretRad()),
                    Math.toDegrees(getAimError()), TURRET_MOTOR_OFF ? "  MOTOR OFF" : "");
        }
        // Homing: while it runs and for 5 s after (the result).
        if (isHoming() || (!homeStatus.isEmpty() && homeStatusTimer.seconds() < 5)) {
            opMode.telemetry.addData("Home", homeStatus);
        }
        // Distance to each alliance goal, and the Pedro field direction to the aim point.
        opMode.telemetry.addData("Goals", "aud %4.1f  far %4.1f  field hdg %4.0f",
                dAudience, dFar, Math.toDegrees(getAimHeading()));
    }

    // == new elements =========================================

    public void setAlliance(boolean red) {
        redAlliance = red;
    }

    /** Aim at the alliance hive-Cell and spin up, every loop. */
    public void track() {
        mode = Mode.TRACKING;
        manualShot = false;
    }

    /**
     * TRACKING with the wheel speed (m/s) and hood given here instead of the shot table's: the aim still follows the
     * goal (Shooter Calibration).  Call it again to change them; track() goes back to the table.
     */
    public void trackManualShot(double speedMps, double hoodDeg) {
        mode = Mode.TRACKING;
        manualShot        = true;
        manualShotRPM     = speedToRpm(speedMps);
        manualShotHoodDeg = hoodDeg;
    }

    /** Stop the flywheel and hold the turret where it is pointing. */
    public void idle() {
        mode = Mode.IDLE;
        targetRPM = 0;
        if (turret != null) {
            targetTurretRad = getactualTurretRad();
        }
        turretHoldRate = 0;
    }

    /** Fixed shot (wheel speed m/s, hood deg from horizontal), for tuning and as a fallback if odometry is lost. */
    public void setManual(double speedMps, double hoodDeg, double turretRad) {
        mode            = Mode.MANUAL;
        targetRPM       = speedToRpm(speedMps);
        targetHoodDeg   = hoodDeg;
        if (turretRad != targetTurretRad) turretIntegral = 0;
        targetTurretRad = turretRad;
        turretHoldRate  = 0;
    }

    // == Turret tuning API (TurretTuneOpMode, TurretLinkOpMode) ==================

    /** Everything the turret loop can be tuned with; starts at the TURRET_* constants. */
    public static class TurretParams {
        public double kp = TURRET_KP, ki = TURRET_KI, kd = TURRET_KD, ks = TURRET_KS, kv = TURRET_KV;
        public double kvTrans   = TURRET_KV_TRANS;
        public double kvLead    = TURRET_KV_LEAD;
        public double leadFilter = TURRET_LEAD_FILTER;
        public double latencyS  = TURRET_LATENCY_S;
        public double ksRampRad = TURRET_KS_RAMP_RAD;
        public double iZoneRad  = TURRET_I_ZONE_RAD;
        public double iMaxPower = TURRET_I_MAX_POWER;
        public double dFilter   = TURRET_D_FILTER;
        public double maxPower  = TURRET_MAX_POWER;
        public double nominalVolts = TURRET_NOMINAL_VOLTS;   // 0 = no battery compensation
    }

    /** The live turret loop parameters (this instance's; the TURRET_* constants stay the defaults). */
    public TurretParams turretParams() { return tp; }

    /** Tuning: aim the turret while TRACKING with the flywheel off (isReady() stays false, so nothing is fed). */
    public void setFlywheelInhibited(boolean on) { flywheelInhibited = on; }

    /** Raw turret power for characterization; Double.NaN returns to the closed loop.  Soft limits still apply. */
    public void setTurretOpenLoop(double power) {
        turretOpenLoopPower = power;
    }

    /** Closed-loop hold of the turret at an angle (radians from its zero), flywheel off.  For tuning steps. */
    public void holdTurretAt(double rad) {
        mode      = Mode.MANUAL;
        targetRPM = 0;
        if (rad != targetTurretRad) turretIntegral = 0;
        targetTurretRad = rad;
        turretHoldRate  = 0;
    }

    /** Same, for a moving target: rate (rad/s) gets the Kv feedforward, and the integral is kept. */
    public void holdTurretAt(double rad, double rateRadS) {
        mode            = Mode.MANUAL;
        targetRPM       = 0;
        targetTurretRad = rad;
        turretHoldRate  = rateRadS;
    }

    /** Apply the chassis-rotation feedforward (Kv) in every mode, not only TRACKING (tuning Kv). */
    public void setTurretKvAlways(boolean on) {
        turretKvAlways = on;
    }

    public double getTurretTargetRad() { return targetTurretRad; }
    public double getTurretPower()     { return turretPower; }   // the loop's power, before battery compensation
    public double getTurretMotorPower() { return turretMotorPower; }
    public double getTurretWantRad()   { return turretWantRad; }
    public double getTurretPTerm()     { return turretPTerm; }
    public double getTurretITerm()     { return turretITerm; }
    public double getTurretDTerm()     { return turretDTerm; }
    public double getTurretKsTerm()    { return turretKsTerm; }
    public double getTurretFfTerm()    { return turretFfTerm; }
    public double getTurretTransRate() { return turretTransRate; }
    public double getTurretLeadRate()  { return turretLeadRate; }
    public double getTurretRotRate()   { return turretRotRate; }

    /** Called after each Follower.update(): when it started (just before the pose read) and how long it took. */
    public void setPoseTiming(long startNs, double updateMs) { poseReadNs = startNs; poseUpdateMs = updateMs; }
    /** Milliseconds from just before the pose read to the turret power sent from it, this loop (0 = no pose yet). */
    public double getPoseAgeMs()       { return poseAgeMs; }
    /** Milliseconds the last Follower.update() took (pose read, then the drive motor writes). */
    public double getPoseUpdateMs()    { return poseUpdateMs; }
    public boolean isTurretFlipping()  { return turretFlipping; }
    public static double turretMinRad() { return TURRET_MIN_RAD; }
    public static double turretMaxRad() { return TURRET_MAX_RAD; }

    /**
     * With TURRET_ENABLED false (the chassis aims), require the chassis to point at the goal
     * (within AIM_TOLERANCE_RAD) before isReady() while tracking.  Teleop turns this on (it turns
     * the chassis to aim); auto leaves it off, since its paths don't turn to face the goal, so auto
     * shoots wherever the path points the robot.  Ignored while TURRET_ENABLED (the turret aims).
     */
    public void setRequireChassisAim(boolean require) {
        requireChassisAim = require;
    }

    /** True while a shot is wanted (normally IntakeSubsystem::isShooting); shows the BLOCKED line. */
    public void setShootingSupplier(BooleanSupplier shooting) {
        this.shooting = shooting;
    }

    /**
     * True while the full-power speed recovery (boost) may run: in BiobuzzRobot, shoot held or the
     * intake full, so the flywheel is already at speed when the driver fires.
     */
    public void setBoostSupplier(BooleanSupplier boostAllowed) {
        this.boostAllowed = boostAllowed;
    }

    /** Flywheel is at full open-loop power to recover its speed. */
    public boolean isBoosting() {
        return boosting;
    }

    /** Chassis points at the aim point, within AIM_TOLERANCE_RAD. */
    public boolean isAimed() {
        return Math.abs(getAimError()) < AIM_TOLERANCE_RAD;
    }

    /** True when the turret is on target: within TURRET_TOLERANCE_RAD and able to reach the aim point. */
    private boolean isTurretOnTarget() {
        return Math.abs(targetTurretRad - getactualTurretRad()) < TURRET_TOLERANCE_RAD && turretTargetReachable();
    }

    /** The chassis heading has to be checked: the chassis aims (no turret) and teleop asked for it. */
    private boolean chassisAimRequired() {
        return !TURRET_ENABLED && requireChassisAim && mode == Mode.TRACKING;
    }

    /**
     * True when the flywheel is at speed and the shooter points at the goal: the turret on target
     * (TURRET_ENABLED), or the chassis aimed (turret disabled, if setRequireChassisAim).
     */
    public boolean isReady() {
        boolean onTarget = TURRET_ENABLED ? isTurretOnTarget()
                                          : !chassisAimRequired() || isAimed();
        return mode != Mode.IDLE
                && !isHoming()
                && targetRPM > 0
                && isAtSpeed()
                && onTarget;
    }

    /**
     * Why isReady() is false, with the numbers: every check that is failing now, e.g.
     * "speed 9.56/10.80 m/s (-1.24, tol 0.52)  chassis aim 12.3 deg (tol 10)".  Null when ready.
     * Mirrors isReady() check by check; keep the two in step.
     */
    public String blockedReason() {
        if (isReady()) return null;
        StringBuilder sb = new StringBuilder();
        if (mode == Mode.IDLE) sb.append("shooter IDLE  ");
        if (isHoming()) sb.append("turret HOMING  ");
        if (targetRPM <= 0) sb.append("no target speed  ");
        if (!isAtSpeed()) {
            sb.append(String.format(Locale.US, "speed %.2f/%.2f m/s (%+.2f, tol %.2f)%s  ",
                    getActualSpeed(), getTargetSpeed(), getActualSpeed() - getTargetSpeed(), rpmToSpeed(RPM_TOLERANCE), ramping ? " RAMP" : ""));
        }
        if (TURRET_ENABLED) {
            double turretErr = Math.toDegrees(targetTurretRad - getactualTurretRad());
            if (Math.abs(turretErr) >= Math.toDegrees(TURRET_TOLERANCE_RAD)) {
                sb.append(String.format(Locale.US, "turret %+.1f deg (tol %.0f)  ",
                        turretErr, Math.toDegrees(TURRET_TOLERANCE_RAD)));
            }
            if (!turretTargetReachable()) {
                sb.append(String.format(Locale.US, "turret at limit: wants %.0f deg (limit %.0f..%.0f), chassis to turn %+.0f  ",
                        Math.toDegrees(turretWantRad), Math.toDegrees(TURRET_MIN_RAD), Math.toDegrees(TURRET_MAX_RAD),
                        Math.toDegrees(turretOverflowRad)));
            }
        }
        if (chassisAimRequired() && !isAimed()) {
            sb.append(String.format(Locale.US, "chassis aim %+.1f deg (tol %.0f)  ",
                    Math.toDegrees(getAimError()), Math.toDegrees(AIM_TOLERANCE_RAD)));
        }
        return sb.length() == 0 ? "unknown" : sb.toString().trim();
    }

    /** Flywheel within RPM_TOLERANCE of its target. */
    public boolean isAtSpeed() {
        return Math.abs(getActualRPM() - targetRPM) < RPM_TOLERANCE;
    }

    /** Pedro field direction (radians) from the turret to the lead-corrected aim point. */
    public double getAimHeading() {
        return Math.atan2(shot.aimY - turretY, shot.aimX - turretX);
    }

    /**
     * How far to turn the robot (radians, + is CCW) so the shooter can point at the aim point.
     * Turret disabled: to point the shooter (turret at 0) at it.  Turret enabled: 0 while the turret
     * can reach it; while shooting with the turret at a soft limit, the rest of the way (see the
     * class comment).  Teleop point-at-goal, auto aimAtGoalCommand and Shooter Calibration all turn
     * the chassis by this, so they work either way.
     */
    public double getAimError() {
        if (TURRET_ENABLED) return turretOverflowRad;
        return Angle.normalizeSigned(getAimHeading() - drive.pose().heading() - TURRET_ZERO_RAD);
    }

    /** Distance (inches) from the turret to the (virtual) target. */
    public double getDistance() {
        return distance;
    }

    /**
     * The shot table's wheel speed (m/s, with SHOT_SPEED_SCALE) and hood angle for this loop's distance,
     * exactly what track() would set; worked out every loop in any mode (Shooter Calibration uses
     * it as a starting point).  Beyond the table's ends it is the end row (see tableMin/MaxDist).
     */
    public double getTableSpeed()   { return rpmToSpeed(shot.rpm); }
    public double getTableHoodDeg() { return shot.hoodDeg; }
    public static double tableMinDist() { return SHOT_TABLE[0][0]; }
    public static double tableMaxDist() { return SHOT_TABLE[SHOT_TABLE.length - 1][0]; }

    public Mode getMode() {
        return mode;
    }

    /** Flywheel speed as read this loop (the commanded speed while SHOOTER_SIMULATED). */
    public double getActualRPM() {
        return actualRPM;
    }

    /** Wheel speed (m/s) read this loop, and its target. */
    public double getActualSpeed() { return rpmToSpeed(getActualRPM()); }
    public double getTargetSpeed() { return rpmToSpeed(targetRPM); }

    /** The goal being aimed at: the alliance goal nearer the robot (always on the robot's side). */
    public Pose getGoal() {
        return target();
    }

    /** Turret angle as read at the start of this loop's periodic() (one encoder read per loop). */
    public double getactualTurretRad() {
        return actualTurretRad;     // the commanded angle while TURRET_SIMULATED
    }

    public double getTargetRPM()       { return targetRPM; }
    /** Speed asked of the motor this loop: the target, or the spin-up ramp's value while ramping. */
    public double getCommandRPM()      { return commandRPM; }
    /** Flywheel motor power sent this loop, its feedforward part, and its integral part. */
    public double getFlywheelPower()   { return flywheelPower; }
    public double getFeedforwardPower() { return ffPower; }
    public double getIntegralPower()   { return integralPower; }
    /** Battery volts, read every VOLTS_PERIOD_S (used for the flywheel's voltage compensation). */
    public double getBatteryVolts()    { return volts; }
    /** Degrees from horizontal. */
    public double getTargetHoodDeg()   { return targetHoodDeg; }
    public double getTargetTurretRad() { return targetTurretRad; }

    // == Aiming math ===========================================

    /** The alliance goal we're aiming at: the nearer one, with hysteresis. */
    private Pose target() {
        Pose far      =  RED_GOAL_FAR;
        Pose audience =  RED_GOAL_AUDIENCE;

        Pose robot = drive.pose();
        dFar      = robot.distance(far);
        dAudience = robot.distance(audience);
        if (farGoal && dAudience < dFar - GOAL_SWITCH_HYSTERESIS) {
            farGoal = false;
        } else if (!farGoal && dFar < dAudience - GOAL_SWITCH_HYSTERESIS) {
            farGoal = true;
        }
        return farGoal ? far : audience;
    }

    /** Computes the shoot-on-the-move firing solution from odometry. */
    private void computeSolution() {
        Pose     pose    = drive.pose();
        Velocity vel     = drive.velocity();   // field frame, inches/s
        double   heading = pose.heading();

        // Turret pivot in field coordinates.
        double tx = pose.x() + TURRET_OFFSET_X * Math.cos(heading) - TURRET_OFFSET_Y * Math.sin(heading);
        double ty = pose.y() + TURRET_OFFSET_X * Math.sin(heading) + TURRET_OFFSET_Y * Math.cos(heading);

        Pose   cell = target();
        double aimX = cell.x();
        double aimY = cell.y();
        double tof  = 0;
        double dist = 0;
        double[] row = null;

        for (int i = 0; i < LEAD_ITERATIONS; i++) {
            aimX = cell.x() - vel.vx * tof;
            aimY = cell.y() - vel.vy * tof;
            dist = Math.hypot(aimX - tx, aimY - ty);
            row  = interpolate(dist);
            tof  = row[3];
        }

        distance = dist;
        shot = new Shot(aimX, aimY, speedToRpm(row[1] * SHOT_SPEED_SCALE), row[2]);
        turretX = tx;
        turretY = ty;
    }

    // == Turret ================================================================

    /**
     * Home the turret: zero its encoder where it is now.  No home sensor, so the turret MUST be
     * centered by hand first (pointing straight backwards).  Auto calls this at every init; init()
     * calls it if nothing has since the app started.
     */
    public void homeTurret() {
        turret.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        turret.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        homeJob           = HomeJob.NONE;
        turretHomed       = true;
        turretOffsetRad   = 0;
        actualTurretRad   = 0;
        targetTurretRad   = 0;
        turretWantRad     = 0;
        turretOverflowRad = 0;
        turretFlipping    = false;
        clearTurretRates();
    }

    private void clearTurretRates() {
        turretTransRate = turretRotRate = turretLeadRad = turretLeadRate = 0;
        lastAimNs = 0;
    }

    // == Turret homing from the magnet sensor ====================================
    //
    // A job is a series of steps, each moving the turret one way at a steady speed:
    //   SEEK      look for the band at HOME_SEEK_RAD_S, clockwise (-) first until the magnet or a
    //             stall (the end of the cable), then counter-clockwise; soft limits are ignored
    //   EXIT      move until the sensor turns off (out of the band)
    //   BACKOFF   HOME_BACKOFF_RAD further the same way
    //   APPROACH  back the other way at HOME_MEASURE_RAD_S until it turns on: that is the edge
    // Found while seeking: EXIT back the way it came, BACKOFF, APPROACH the way it was seeking.
    // Starting in the band: EXIT going - (going + instead if it stalls first), BACKOFF, APPROACH back.
    // REZERO stops at the first edge and moves the zero so that edge reads its calibrated angle.
    // CALIBRATE carries on through the band (EXIT the same way), BACKOFF, APPROACH the other way,
    // until it has HOME_CAL_PAIRS of each edge.

    private boolean readHomeSensor() {
        return homeSensor != null && homeSensor.getState() == TURRET_HOME_SEEN_STATE;
    }

    public boolean hasHomeSensor()      { return homeSensor != null; }
    /** The home sensor as read in this loop's periodic() (true = magnet in range). */
    public boolean isHomeSeen()         { return homeSeen; }
    /** Reads the home sensor now (outside the scheduler, e.g. init_loop: clear the bulk cache first). */
    public boolean readHomeSensorNow()  { return readHomeSensor(); }
    public boolean isHoming()           { return homeJob != HomeJob.NONE; }
    public HomeJob getHomeJob()         { return homeJob; }
    /** What homing is doing, or how the last job ended. */
    public String  getHomeStatus()      { return homeStatus; }
    /** Degrees the zero has been moved by rezeroTurret() since the last homeTurret(). */
    public static double getTurretOffsetDeg() { return Math.toDegrees(turretOffsetRad); }
    public static boolean isHomeCalibrated() {
        return !Double.isNaN(TURRET_HOME_EDGE_UP_DEG) && !Double.isNaN(TURRET_HOME_EDGE_DOWN_DEG);
    }
    /** Calibration samples so far (deg): edge found moving + and moving -. */
    public java.util.List<Double> getCalUpDeg()   { return calUp; }
    public java.util.List<Double> getCalDownDeg() { return calDown; }

    /**
     * Find the turret's zero again from the home sensor (mid-match, no hand centering): the turret
     * moves by itself to the nearer edge of the sensor's band and the zero is shifted so that edge
     * reads its calibrated angle.  Shooting waits (isReady() is false) until it is done.  Returns
     * false, with the reason in getHomeStatus(), if it can't start.
     */
    public boolean rezeroTurret() {
        if (TURRET_MOTOR_OFF)     return homeRefused("turret motor off (TURRET_MOTOR_OFF)");
        if (homeSensor == null)   return homeRefused("no '" + TURRET_HOME_NAME + "' sensor in the config");
        if (!isHomeCalibrated())  return homeRefused("not calibrated: run Turret Home Cal");
        if (TURRET_SIMULATED)     return homeRefused("turret simulated");
        startHoming(HomeJob.REZERO);
        return true;
    }

    /**
     * Measure the home sensor's edges (Turret Home Cal).  The turret must have just been centered
     * by hand and homed (homeTurret()).  The results go into TURRET_HOME_EDGE_UP/DOWN_DEG for this
     * run, to be pasted into the constants.
     */
    public boolean calibrateTurretHome() {
        if (TURRET_MOTOR_OFF)     return homeRefused("turret motor off (TURRET_MOTOR_OFF)");
        if (homeSensor == null)   return homeRefused("no '" + TURRET_HOME_NAME + "' sensor in the config");
        if (TURRET_SIMULATED)     return homeRefused("turret simulated");
        calUp.clear();
        calDown.clear();
        startHoming(HomeJob.CALIBRATE);
        return true;
    }

    /** Stop a homing job where the turret is (the zero is left as it was). */
    public void cancelHoming() {
        if (isHoming()) endHoming("cancelled");
    }

    private boolean homeRefused(String why) {
        setHomeStatus("can't home: " + why);
        return false;
    }

    private void setHomeStatus(String status) {
        homeStatus = status;
        homeStatusTimer.reset();
    }

    private void startHoming(HomeJob job) {
        homeJob = job;
        homeStartOffsetRad = turretOffsetRad;
        homeTimer.reset();
        turretOverflowRad = 0;
        turretFlipping    = false;
        homeLastRad  = actualTurretRad;
        homeLastSeen = homeSeen;
        homeSeekReversed = false;
        if (homeSeen) {
            beginHomeStep(HomeStep.EXIT, -1);
        } else {
            beginHomeStep(HomeStep.SEEK, -1);     // clockwise first, until the magnet or the cable
        }
    }

    private void beginHomeStep(HomeStep step, int dir) {
        homeStep         = step;
        homeDir          = dir;
        homeStepStartRad = actualTurretRad;
        homeBackoffEndRad = actualTurretRad + dir * HOME_BACKOFF_RAD;
        targetTurretRad  = actualTurretRad;   // the moving target starts from where the turret is
        turretIntegral   = 0;
        homeStallRefRad  = actualTurretRad;
        homeStallTimer.reset();
    }

    /** One loop of the homing job (periodic(), after the sensor and the turret angle are read). */
    private void updateHoming() {
        double angle = actualTurretRad;
        boolean seen = homeSeen;
        double dt = Math.min(homeLoopTimer.seconds(), 0.1);
        homeLoopTimer.reset();

        if (homeTimer.seconds() > HOME_TIMEOUT_S) { failHoming("timed out"); return; }
        // Stalled: no real progress for HOME_STALL_S (the end of the cable, or jammed).
        if (Math.abs(angle - homeStallRefRad) >= HOME_STALL_RAD) {
            homeStallRefRad = angle;
            homeStallTimer.reset();
        }
        boolean stalled = homeStallTimer.seconds() > HOME_STALL_S;

        double speed = HOME_SEEK_RAD_S;
        switch (homeStep) {
            case SEEK:
                if (seen) {
                    beginHomeStep(HomeStep.EXIT, -homeDir);   // found it: back out the way it came
                } else if (stalled) {
                    if (homeSeekReversed) { failHoming("sensor not found (stalled both ways)"); return; }
                    homeSeekReversed = true;
                    if (homeJob == HomeJob.REZERO && homeDir < 0) {
                        // At the clockwise cable stop: that is roughly HOME_CW_STOP_DEG, so take it as a
                        // rough zero and go quickly back to just clockwise of the magnet.
                        shiftTurretZero(angle - Math.toRadians(HOME_CW_STOP_DEG));
                        angle = actualTurretRad;
                        homeFastEndRad = Math.toRadians(TURRET_HOME_EDGE_UP_DEG - HOME_FAST_MARGIN_DEG);
                        beginHomeStep(HomeStep.FAST, 1);
                    } else {
                        // The end of the cable without seeing the magnet: search the other way.
                        beginHomeStep(HomeStep.SEEK, -homeDir);
                    }
                }
                break;
            case FAST:
                speed = HOME_FAST_RAD_S;
                if (seen) {
                    beginHomeStep(HomeStep.EXIT, -homeDir);   // the stop was further off than thought
                    speed = HOME_SEEK_RAD_S;
                } else if (stalled) {
                    failHoming("stalled moving back from the cable stop"); return;
                } else if ((angle - homeFastEndRad) * homeDir >= 0) {
                    beginHomeStep(HomeStep.SEEK, homeDir);    // the rest of the way slowly
                    speed = HOME_SEEK_RAD_S;
                }
                break;
            case EXIT:
                if (!seen) {
                    beginHomeStep(HomeStep.BACKOFF, homeDir);
                } else if (stalled && !homeSeekReversed && homeDir < 0) {
                    // Hit the cable going clockwise without leaving the band: leave it the other way.
                    homeSeekReversed = true;
                    beginHomeStep(HomeStep.EXIT, 1);
                } else if (stalled) {
                    failHoming("stalled in the sensor band"); return;
                } else if (Math.abs(angle - homeStepStartRad) > HOME_EXIT_MAX_RAD) {
                    failHoming("sensor never turns off"); return;
                }
                break;
            case BACKOFF:
                if (stalled) {
                    failHoming("stalled backing off"); return;
                } else if ((angle - homeBackoffEndRad) * homeDir >= 0) {
                    beginHomeStep(HomeStep.APPROACH, -homeDir);
                    speed = HOME_MEASURE_RAD_S;
                }
                break;
            case APPROACH:
                speed = HOME_MEASURE_RAD_S;
                if (seen) {
                    // The edge was crossed between last loop's reading and this one: take the middle.
                    homeEdgeFound((homeLastRad + angle) / 2, homeDir);
                    if (!isHoming()) return;
                } else if (stalled) {
                    failHoming("stalled coming back to the edge"); return;
                } else if (Math.abs(angle - homeStepStartRad) > HOME_BACKOFF_RAD + Math.toRadians(20)) {
                    failHoming("edge not found coming back"); return;
                }
                break;
        }

        // Move the target at the step's speed (Kv feedforward on the rate), never far ahead of the turret.
        double lead = Math.toRadians(10);
        targetTurretRad = Range.clip(targetTurretRad + homeDir * speed * dt, angle - lead, angle + lead);
        turretHoldRate  = homeDir * speed;
        homeLastRad  = angle;
        homeLastSeen = seen;
        setHomeStatus(String.format(Locale.US, "%s %s %s  at %.1f deg  sensor %s",
                homeJob, homeStep, homeDir > 0 ? "+" : "-", Math.toDegrees(angle), seen ? "ON" : "off"));
    }

    private void homeEdgeFound(double edgeRad, int dir) {
        if (homeJob == HomeJob.REZERO) {
            double calRad = Math.toRadians(dir > 0 ? TURRET_HOME_EDGE_UP_DEG : TURRET_HOME_EDGE_DOWN_DEG);
            double delta  = edgeRad - calRad;    // how far the old zero was off; every angle drops by it
            shiftTurretZero(delta);
            delta = turretOffsetRad - homeStartOffsetRad;   // the whole change, including any rough zero
            endHoming(String.format(Locale.US, "re-zeroed: moved %+.1f deg (edge going %s)",
                    Math.toDegrees(delta), dir > 0 ? "+" : "-"));
            com.qualcomm.robotcore.util.RobotLog.ii("Turret", "home: %s", homeStatus);
            return;
        }
        // CALIBRATE
        (dir > 0 ? calUp : calDown).add(Math.toDegrees(edgeRad));
        if (calUp.size() >= HOME_CAL_PAIRS && calDown.size() >= HOME_CAL_PAIRS) {
            TURRET_HOME_EDGE_UP_DEG   = mean(calUp);
            TURRET_HOME_EDGE_DOWN_DEG = mean(calDown);
            endHoming(String.format(Locale.US, "calibrated: UP %.2f (spread %.2f)  DOWN %.2f (spread %.2f)",
                    TURRET_HOME_EDGE_UP_DEG, spread(calUp), TURRET_HOME_EDGE_DOWN_DEG, spread(calDown)));
            com.qualcomm.robotcore.util.RobotLog.ii("Turret", "home: %s  up %s  down %s", homeStatus, calUp, calDown);
            return;
        }
        beginHomeStep(HomeStep.EXIT, dir);   // carry on through the band, then measure the other edge
    }

    /** Move the zero by delta (radians): every turret angle drops by it. */
    private void shiftTurretZero(double delta) {
        turretOffsetRad += delta;
        actualTurretRad -= delta;
        lastTurretRad   -= delta;            // so the D term sees no jump
        targetTurretRad -= delta;
        homeLastRad     -= delta;
        homeStallRefRad -= delta;
        homeStepStartRad -= delta;
        homeBackoffEndRad -= delta;
    }

    private void failHoming(String why) {
        boolean rough = turretOffsetRad != homeStartOffsetRad;
        endHoming("FAILED: " + why + (rough ? " (kept the rough zero from the cable stop)" : " (zero unchanged)"));
        com.qualcomm.robotcore.util.RobotLog.ww("Turret", "home: %s", homeStatus);
    }

    private void endHoming(String status) {
        homeJob         = HomeJob.NONE;
        turretHoldRate  = 0;
        targetTurretRad = actualTurretRad;   // hold where it is; tracking (if on) takes over next loop
        turretWantRad   = targetTurretRad;
        turretIntegral  = 0;
        setHomeStatus(status);
    }

    private static double mean(java.util.List<Double> v) {
        double sum = 0;
        for (double x : v) sum += x;
        return sum / v.size();
    }

    private static double spread(java.util.List<Double> v) {
        double lo = Double.MAX_VALUE, hi = -Double.MAX_VALUE;
        for (double x : v) { lo = Math.min(lo, x); hi = Math.max(hi, x); }
        return hi - lo;
    }

    /** Turret angle from the encoder (radians from its zero, + CCW); the target while TURRET_SIMULATED. */
    private double readTurretRad() {
        return TURRET_SIMULATED ? targetTurretRad
                                : turret.getCurrentPosition() / TURRET_TICKS_PER_RAD - turretOffsetRad;
    }

    /**
     * Tracking with TURRET_ENABLED: pick the turret target for this loop (see the class comment).
     * The aim direction repeats every 360 deg; take the copy nearest the last target so the turret
     * follows the goal continuously.  Not shooting: if that copy is more than 180 +
     * TURRET_FLIP_MARGIN_RAD from zero, use the one within +-180 instead (a flip).  Shooting: never
     * flip; clamp at the soft limits and leave the rest (turretOverflowRad) to the chassis.
     */
    private void updateTurretTarget() {
        double desired = Angle.normalizeSigned(getAimHeading() - drive.pose().heading() - TURRET_ZERO_RAD);
        double turn    = 2 * Math.PI;
        double last    = targetTurretRad - turretLeadRad;     // the last target, without its lead
        double nearest = desired + turn * Math.round((last - desired) / turn);

        double want = nearest;
        if (!shooting.getAsBoolean() && Math.abs(nearest) > Math.PI + TURRET_FLIP_MARGIN_RAD) {
            want = desired;             // flip: the same aim from the other side, within +-180
            turretFlipping = true;
        }
        targetTurretRad   = Range.clip(want, TURRET_MIN_RAD, TURRET_MAX_RAD);
        turretWantRad     = want;
        turretOverflowRad = want - targetTurretRad;

        // How fast that target is moving: the bearing to the aim point changes as the robot drives
        // past it, and the chassis turns under the turret.  (The aim point is taken as fixed.)
        Velocity vel = drive.velocity();
        double dx = shot.aimX - turretX, dy = shot.aimY - turretY;
        boolean following = !turretFlipping && turretTargetReachable();
        turretTransRate = following ? (dy * vel.vx - dx * vel.vy) / Math.max(dx * dx + dy * dy, 36) : 0;
        turretRotRate   = -vel.omega;

        // How fast the lead moves the aim point itself (shot.aim = goal - velocity x flight time):
        // difference it between loops.  Its effect on the bearing is the same formula as above with
        // the aim point's own velocity in place of the robot's (sign flipped, since the robot's
        // velocity moves the turret the opposite way).
        long nowNs = System.nanoTime();
        double leadRate = 0;
        if (lastAimNs != 0 && following) {
            double ldt = (nowNs - lastAimNs) / 1e9;
            if (ldt > 1e-3 && ldt < 0.2) {
                double ax = (shot.aimX - lastAimX) / ldt, ay = (shot.aimY - lastAimY) / ldt;
                leadRate = (dx * ay - dy * ax) / Math.max(dx * dx + dy * dy, 36);
                leadRate = Range.clip(leadRate, -TURRET_LEAD_RATE_MAX, TURRET_LEAD_RATE_MAX);
            }
        }
        turretLeadRate += tp.leadFilter * (leadRate - turretLeadRate);
        lastAimX = shot.aimX; lastAimY = shot.aimY; lastAimNs = nowNs;

        double lead = following ? (turretTransRate + turretRotRate) * tp.latencyS : 0;
        double led  = Range.clip(targetTurretRad + lead, TURRET_MIN_RAD, TURRET_MAX_RAD);
        turretLeadRad   = led - targetTurretRad;
        targetTurretRad = led;
    }

    /** False while the turret wants to go past a soft limit (shooting), so the chassis must turn. */
    private boolean turretTargetReachable() {
        return Math.abs(turretOverflowRad) < 1e-6;
    }

    /** Linear interpolation of SHOT_TABLE by distance, clamped to the end rows. */
    static double[] interpolate(double dist) {
        if (dist <= SHOT_TABLE[0][0]) return SHOT_TABLE[0];
        int last = SHOT_TABLE.length - 1;
        if (dist >= SHOT_TABLE[last][0]) return SHOT_TABLE[last];

        for (int i = 1; i <= last; i++) {
            double[] hi = SHOT_TABLE[i];
            if (dist <= hi[0]) {
                double[] lo = SHOT_TABLE[i - 1];
                double t = (dist - lo[0]) / (hi[0] - lo[0]);
                double[] out = new double[lo.length];
                for (int c = 0; c < lo.length; c++) {
                    out[c] = lo[c] + t * (hi[c] - lo[c]);
                }
                return out;
            }
        }
        return SHOT_TABLE[last];
    }

    /**
     * Spin-up ramp.  A start from (nearly) stopped begins a ramp from the measured speed; while it
     * runs, the speed asked for rises at RAMP_RPM_PER_S (never above the target).  It ends when it
     * reaches the target, or when the flywheel is told to stop.
     */
    private void updateRamp() {
        double dt = Math.min(rampTimer.seconds(), 0.1);
        rampTimer.reset();

        if (targetRPM <= 0) {
            ramping = false;
        } else if (!ramping && actualRPM < RAMP_START_RPM && targetRPM > RAMP_START_RPM) {
            ramping = true;
            commandRPM = Math.max(actualRPM, 0);
        }

        if (ramping) {
            // Rise at RAMP_RPM_PER_S, but never run far ahead of the flywheel itself.
            commandRPM = Math.min(targetRPM, Math.min(commandRPM + RAMP_RPM_PER_S * dt,
                                                      actualRPM + RAMP_MAX_LEAD_RPM));
            if (commandRPM >= targetRPM) ramping = false;
        } else {
            commandRPM = Math.max(targetRPM, 0);
        }
    }

    /** True while the flywheel is ramping up from a stop. */
    public boolean isRamping() {
        return ramping;
    }

    /**
     * Boost (full open-loop power) while allowed (setBoostSupplier) whenever the flywheel is more than
     * BOOST_ENTER_RPM (shooting) or BOOST_ENTER_IDLE_RPM (not shooting) below its target; stop once it is within BOOST_EXIT_RPM (or when no longer allowed).
     */
    private void updateBoost() {
        double slow = targetRPM - actualRPM;                // positive: too slow
        if (!BOOST_ENABLED || targetRPM <= 0 || ramping || !boostAllowed.getAsBoolean()) {
            boosting = false;
        } else if (!boosting) {
            boosting = slow > (shooting.getAsBoolean() ? BOOST_ENTER_RPM : BOOST_ENTER_IDLE_RPM);
        } else {
            boosting = slow > BOOST_EXIT_RPM;
        }
    }

    /** Battery compensation for the turret power: nominal / battery volts (1 = off or no reading). */
    private double turretVoltsScale() {
        if (tp.nominalVolts <= 0 || volts < MIN_VOLTS) return 1;
        return Range.clip(tp.nominalVolts / volts, 1 / TURRET_VOLTS_SCALE_MAX, TURRET_VOLTS_SCALE_MAX);
    }

    private void readVolts() {
        voltsTimer.reset();
        if (battery != null) {
            double v = battery.getVoltage();
            if (v > 0) volts = v;
        }
    }

    /**
     * This loop's flywheel power (see FLYWHEEL_KV): voltage-compensated feedforward on commandRPM,
     * plus P and a clamped integral on the error; BOOST_POWER while boosting.
     */
    private double flywheelPower() {
        double dt = Math.min(loopTimer.seconds(), 0.1);
        loopTimer.reset();
        if (targetRPM <= 0) {
            integralPower = 0;
            ffPower = 0;
            return FLYWHEEL_IDLE_POWER;
        }
        double error = commandRPM - actualRPM;
        ffPower = (FLYWHEEL_KS + FLYWHEEL_KV * commandRPM) / Math.max(volts, MIN_VOLTS);   // volts needed / volts available
        if (boosting) return BOOST_POWER;
        if (!ramping && Math.abs(error) < FLYWHEEL_I_ZONE_RPM) {
            integralPower = Range.clip(integralPower + FLYWHEEL_KI * error * dt,
                                       -FLYWHEEL_I_MAX_POWER, FLYWHEEL_I_MAX_POWER);
        }
        return Range.clip(ffPower + FLYWHEEL_KP * error + integralPower, 0, 1);
    }

    private void applyOutputs() {
        // Control Turret
        // P on angle (+ I within a zone, + D on the measurement, + Ks to break friction) plus a
        // feedforward that cancels chassis rotation.  Open loop (tuning only) sends a raw power.
        double angle = getactualTurretRad();
        double dt    = Math.min(turretTimer.seconds(), 0.1);
        turretTimer.reset();
        double power;
        turretPTerm = turretITerm = turretKsTerm = turretFfTerm = 0;
        if (!Double.isNaN(turretOpenLoopPower)) {
            power = turretOpenLoopPower;
            turretIntegral = 0;
            turretDTerm    = 0;
        } else {
            double error = targetTurretRad - angle;
            turretPTerm = error * tp.kp;
            if (tp.ki != 0) {
                // Builds only between the Ks deadband and the I zone, and is held (not reset) inside
                // the deadband: resting on the tick nearest the target leaves up to half a tick of
                // error for good, and integrating that would creep the turret off the tick and back.
                if (Math.abs(error) >= tp.iZoneRad) {
                    turretIntegral = 0;
                } else if (Math.abs(error) > TURRET_KS_DEADBAND_RAD) {
                    turretIntegral = Range.clip(turretIntegral + tp.ki * error * dt,
                                                -tp.iMaxPower, tp.iMaxPower);
                }
                turretITerm = turretIntegral;
            }
            if (tp.kd == 0) {
                turretDTerm = 0;
            } else if (dt > 1e-4) {
                double speed = (angle - lastTurretRad) / dt;
                turretDTerm += tp.dFilter * (-tp.kd * speed - turretDTerm);
            }
            // Kv on how fast the target moves: tracking the goal, a tuning trajectory, or (Kv test)
            // the chassis turning.
            double rate = isHoming() ? turretHoldRate
                    : mode == Mode.TRACKING && TURRET_ENABLED
                    ? tp.kvTrans * turretTransRate + tp.kvLead * turretLeadRate - drive.velocity().omega
                    : turretHoldRate - (turretKvAlways ? drive.velocity().omega : 0);
            turretFfTerm = tp.kv * rate;
            double past = Math.abs(error) - TURRET_KS_DEADBAND_RAD;
            if (tp.ks != 0 && past > 0) {
                double share = tp.ksRampRad > 0 ? Math.min(1, past / tp.ksRampRad) : 1;
                turretKsTerm = Math.copySign(tp.ks * share, error);
            }
            power = turretPTerm + turretITerm + turretDTerm + turretFfTerm + turretKsTerm;
        }
        lastTurretRad = angle;
        // Never drive past the soft limits, except while homing (the zero can't be trusted then; homing
        // runs at low power with the cable as its stop).
        if (isHoming()) {
            // Low power while it may meet the cable; FAST moves away from the stop, so not then.
            if (homeStep != HomeStep.FAST) power = Range.clip(power, -HOME_MAX_POWER, HOME_MAX_POWER);
        } else if ((angle >= TURRET_MAX_RAD && power > 0) || (angle <= TURRET_MIN_RAD && power < 0)) {
            power = 0;
        }
        if (TURRET_MOTOR_OFF) {     // in every mode, tuning included
            power = 0;
            turretIntegral = 0;
        }
        turretPower = Range.clip(power, -tp.maxPower, tp.maxPower);   // the loop's power, at tp.nominalVolts
        turretMotorPower = Range.clip(turretPower * turretVoltsScale(), -1, 1);
        long outStart = System.nanoTime();
        turret.setPower(turretMotorPower);
        poseAgeMs = poseReadNs == 0 ? 0 : (System.nanoTime() - poseReadNs) / 1e6;

        // Control Flywheel: our own loop holds commandRPM (targetRPM, or the spin-up ramp).  Each
        // setPower is a hub write, so skip changes too small to matter.
        flywheelPower = flywheelPower();
        if (Double.isNaN(lastSentPower) || Math.abs(flywheelPower - lastSentPower) >= POWER_MIN_STEP
                || (flywheelPower == 0) != (lastSentPower == 0)) {
            flywheel.setPower(flywheelPower);
            lastSentPower = flywheelPower;
        }

        // Control Hood Angle: skip changes too small for the servo to see (saves a hub write).
        double hoodPos = hoodAngleToServo(targetHoodDeg);
        if (Math.abs(hoodPos - lastHoodPos) >= HOOD_MIN_STEP) {
            hood.setPosition(hoodPos);
            lastHoodPos = hoodPos;
        }
        org.firstinspires.ftc.teamcode.util.LoopProfiler.add(
                org.firstinspires.ftc.teamcode.util.LoopProfiler.Phase.SH_OUT, outStart);
    }

    // Last values sent to the hub, so unchanged ones aren't sent again.
    private static final double HOOD_MIN_STEP = 0.001;   // servo position; ~0.08 deg of hood
    private double lastHoodPos       = -1;   // never a real position, so the first one is sent

    private static class Shot {
        final double aimX, aimY, rpm, hoodDeg;
        Shot(double aimX, double aimY, double rpm, double hoodDeg) {
            this.aimX = aimX;
            this.aimY = aimY;
            this.rpm  = rpm;
            this.hoodDeg = hoodDeg;
        }
    }

    // == Command methods  ==========================================

    /** Track while scheduled (e.g. while a button is held); go idle when it ends. */
    public Command trackCommand() {
        return new StartEndCommand(this::track, this::idle, this);
    }

    /** Start tracking and leave it running (for auto sequences). */
    public Command startTrackingCommand() {
        return new InstantCommand(this::track, this);
    }

    public Command stopTrackingCommand() {
        return new InstantCommand(this::idle, this);
    }

    public Command idleCommand() {
        return new InstantCommand(this::idle, this);
    }

    public Command manualCommand(double speedMps, double hoodDeg, double turretRad) {
        return new InstantCommand(() -> setManual(speedMps, hoodDeg, turretRad), this);
    }

    /**
     * Re-zero the turret from the home sensor (rezeroTurret()); ends when it is done or failed
     * (see getHomeStatus()).  Interrupted: stops where it is, zero unchanged.
     */
    public Command rezeroTurretCommand() {
        return new FunctionalCommand(this::rezeroTurret, () -> { },
                interrupted -> { if (interrupted) cancelHoming(); }, () -> !isHoming());
    }

    /** Finishes when ready to shoot, or after timeoutMs. Use before the transfer's feed command. */
    public Command waitUntilReadyCommand(long timeoutMs) {
        return new WaitUntilCommand(this::isReady).withTimeout(timeoutMs);
    }
}
