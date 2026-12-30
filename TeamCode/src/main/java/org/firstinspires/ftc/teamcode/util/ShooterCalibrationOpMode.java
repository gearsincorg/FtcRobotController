package org.firstinspires.ftc.teamcode.util;

import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.Paths;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.utils.Angle;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.GFORCE_Teleop;
import org.firstinspires.ftc.teamcode.BiobuzzRobot;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.text.SimpleDateFormat;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Shooter calibration: collects the data for ShooterSubsystem.SHOT_TABLE.
 *
 * Shoot from anywhere: drive there by hand, or pick a preset point (a distance and an angle off the
 * front of the goal on the robot's side) and drive to it with Square.  Load ONE ball and shoot it (R1) at
 * the wheel speed and hood you set.  The shot is saved where it was taken (pose and distance to the goal),
 * whether or not that is a preset point.
 * Press L1 when it enters the goal to time its flight.  Repeat, adjusting speed and hood, until the
 * shots are consistent, then save.  What is saved is the LAST SHOT (its speed and hood as they were
 * when it left, the flywheel speed measured then, battery volts, flight time, field position), not
 * the current settings, so you can nudge things after the shot without spoiling the data.
 *
 *   Share      saves it as a best shot (feeds SHOT_TABLE)
 *   L3         saves it as a COMPENSATION shot: an intentionally different speed (normally lower)
 *              with the hood that works for it.  Not used for SHOT_TABLE; only for working out hood compensation.
 * Every save adds a row: nothing is replaced, and repeats at the same spot are all kept.
 *
 * Units (2026-12-30): the flywheel is set and shown as WHEEL SPEED in m/s (the wheel's surface, so the same number
 * means the same thing on V1 and V2; not the ball's speed), and the hood in degrees from HORIZONTAL (90 = straight
 * up; more = steeper, less = flatter).
 *
 * Rows are written to /sdcard/FIRST/shooter_cal.csv on the hub.  On the PC, `python tools/shotcal.py`
 * pulls that file and rewrites SHOT_TABLE in ShooterSubsystem.java.
 *
 * Each shooter has its own file and table (ShooterSubsystem.FLYWHEEL_VERSION): V1's file is shooter_cal.csv, V2's is
 * shooter_cal_v2.csv (same columns).  The Flywheel line shows which one this build is for.
 *
 * The pose carries on from where the last opmode left the robot, including being rolled by hand since
 * (as teleop does; the init "Start pose" line shows it).  With no saved pose (the app has just started)
 * it starts at CAL_START_POSE.  If the robot was lifted, put it at CAL_START_POSE and press Touchpad +
 * D-pad up.
 *
 * The turret aims at the goal from START, as in teleop, so the robot can face any way; only the speed and
 * hood are yours to set.  IT MOVES BY ITSELF as soon as START is pressed.  (With ShooterSubsystem's
 * TURRET_ENABLED false the turret stays at 0 and the chassis turns to aim instead, once R3 turns it on.)
 *
 *   Sticks              : drive (field centric, half speed); cancels a drive-to
 *   R3 (stick press)    : turret aims at the goal / held at 0, straight backwards (starts aiming)
 *   D-pad up / down     : select distance;  left / right : select angle off the goal's front
 *   Square              : drive to the selected point, keeping the robot's heading; aiming is on when it
 *                         arrives
 *   Circle              : flywheel on / off
 *   Triangle / Cross    : wheel speed +/- 0.1 m/s
 *   PS                  : speed and hood from SHOT_TABLE for the current distance (as teleop would
 *                         shoot, SHOT_SPEED_SCALE included): a starting point to adjust from
 *   R2 / L2             : hood +/- 1 degree (R2 steeper, L2 flatter)
 *   R1 (hold)           : shoot
 *   L1                  : the ball went in (flight time of the last shot)
 *   Share               : save the last shot as a best shot
 *   L3 (stick press)    : save the last shot as a compensation shot
 *   Options (twice)     : undo this session's last save
 * Hold Touchpad (Home Enable, as in teleop), then:
 *   D-pad up            : reset pose to CAL_START_POSE (works during init too)
 *   D-pad down          : re-zero the turret from its home sensor (IT MOVES BY ITSELF; after START only)
 *   D-pad left          : zero the turret where it is: center it by hand first (during init D-pad left
 *                         alone does it)
 *
 * The gamepad LED and the RGB indicators show the ball count as in teleop, in init too (BallCountLeds): red empty,
 * amber (gamepad) / blue (indicators) some balls, green full.
 */
@Utility(name = "Shooter Calibration", description = "Shooter tuning")
public class ShooterCalibrationOpMode extends CommandOpMode {

    // == Setup ===============================================================
    // The teleop home spot, so Touchpad + D-pad up means the same place in both.
    private static final Pose CAL_START_POSE = GFORCE_Teleop.HOME_POSE;

    // Calibration points: distance from the goal (inches) x angle off the goal's front (degrees,
    // + is CCW seen from above).  0 is straight in front of the goal.
    private static final double   MIN_DIST   = 12;
    private static final double   MAX_DIST   = 96;
    private static final double   DIST_STEP  = 3;
    private static final double[] DISTANCES  = steps(MIN_DIST, MAX_DIST, DIST_STEP);     // 12, 15, 18, ... 96
    private static final double   MAX_ANGLE  = 60;
    private static final double   ANGLE_STEP = 15;
    private static final double[] ANGLES     = steps(-MAX_ANGLE, MAX_ANGLE, ANGLE_STEP);  // -60, -45, ... 60

    // Pedro field direction (degrees) that each goal's front faces.  TODO measure on the field.
    private static final double AUDIENCE_GOAL_FACING_DEG = 270;
    private static final double FAR_GOAL_FACING_DEG      = 90;

    // Points closer than this to a wall (half a robot) are off the field.
    private static final double FIELD_MARGIN = 9;

    private static final String CSV_NAME = ShooterSubsystem.isV2() ? "shooter_cal_v2.csv" : "shooter_cal.csv";
    private static final String BACKUP_TAG = ".bak-";       // backups: shooter_cal.csv.bak-yyyyMMdd-HHmmss
    private static final int    MAX_BACKUPS = 5;
    // Columns: speed_mps and hood_horiz_deg are the settings of the shot, as shown on the screen; speed_meas_mps is
    // the measured wheel speed as the ball left.  rpm, hood_vert_deg and rpm_meas are the same three in the old units
    // (flywheel RPM, degrees from vertical): rows from before 2026-12-30 have only those, so their columns keep
    // their place and meaning.  kind is "best" or "comp"; the oldest rows (12 columns) have none and count as best.
    private static final String CSV_HEADER =
            "time,goal,set_dist,set_angle,x,y,heading_deg,dist,rpm,hood_vert_deg,tof_s,tof_n,kind,rpm_meas,volts,"
            + "speed_mps,hood_horiz_deg,speed_meas_mps";
    private static final int    COL_RPM = 8, COL_HOOD_VERT = 9, COL_KIND = 12, COL_SPEED = 15, COL_HOOD = 16;
    private static final String KIND_BEST = "best";
    private static final String KIND_COMP = "comp";

    // Aiming: Foresight's heading controller (robot.turnForError), limited to this turn power
    private static final double MAX_AIM_TURN = 0.7;
    private static final double DRIVE_SCALE  = 0.5;
    // With the sticks idle the robot holds its pose once it is slower than these (in/s, rad/s).
    private static final double HOLD_SPEED_IPS = 1.0;
    private static final double HOLD_TURN_RATE = 0.1;

    // Flight time: an L1 press more than this long after a launch doesn't count.
    private static final double MAX_FLIGHT_S = 2.0;
    // How long the measured flywheel speed is remembered, to look up its value at the moment of a launch.
    private static final double SPEED_HISTORY_S = 1.5;
    private static final double AT_SPEED_RPM = 100;     // flywheel RPM, like ShooterSubsystem's tolerances
    private static final double SPEED_STEP   = 0.1;     // m/s per Triangle / Cross press

    // == State ===============================================================
    private BiobuzzRobot robot;
    private int     distIndex  = (int) Math.round((36 - MIN_DIST) / DIST_STEP);   // start at 36 in
    private int     angleIndex = (int) Math.round(MAX_ANGLE / ANGLE_STEP);         // start at 0 deg
    private double  speed      = 7.9;       // wheel speed, m/s
    private double  hoodDeg    = 78;        // from horizontal
    private boolean flywheelOn = true;
    // The shooter aims at the goal (R3, or after Square): the turret, or with TURRET_ENABLED false the
    // chassis (then it starts off, so the robot doesn't turn by itself at START).
    private boolean aiming     = ShooterSubsystem.TURRET_ENABLED;

    private FollowPathCommand driveTo;
    private Pose    driveTarget;            // where driveTo is going
    private boolean holding   = false;      // Pedro is holding a pose (sticks idle)
    private boolean holdAimed = false;      // the aiming setting the hold was made with

    /** Everything about the last shot, taken as it left; this is what gets saved. */
    private static class Shot {
        double launchT;                 // clock time of the launch (s)
        double speedSet, hood;          // the settings it was shot with
        double speedMeas;               // measured wheel speed as it left (m/s)
        double volts;
        double x, y, headingDeg, dist;  // robot pose and distance to the goal
        double tof = Double.NaN;        // flight time, once L1 is pressed
        boolean savedBest, savedComp;   // so one shot isn't saved twice by a double press
    }

    private final ElapsedTime        clock     = new ElapsedTime();
    private final ArrayDeque<double[]> speedHistory = new ArrayDeque<>();   // { time (s), measured m/s }
    private VoltageSensor battery;
    private BallCountLeds ballLeds;             // ball count on the gamepad LED and RGB indicators, as in teleop
    private Shot    lastShot;                   // null until the first shot
    private int     lastBallCount = 0;
    private boolean poseRestored  = false;      // init put back the last opmode's pose
    private boolean lastInitHomeUp = false, lastInitDpadLeft = false;
    private boolean wasHoming = false;          // a turret re-zero was running last loop
    private String  homeNote = "";              // result of the last Touchpad pose / turret reset
    private final ElapsedTime homeNoteTimer = new ElapsedTime();
    private static final double HOME_NOTE_S = 5.0;
    private boolean lastRT, lastLT, lastPS;
    private String  tableNote = "";             // result of the last PS (table) press

    // Every row in the file (CSV fields), and the rows saved this session (for undo, newest last).
    private final List<String[]> saved = new ArrayList<>();
    private final List<String>   sessionSaves = new ArrayList<>();
    // Telemetry lists the best shots saved within this distance of the robot's distance to the goal.
    private static final double NEAR_DIST = 3;
    private String  lastSave     = "";
    private boolean deleteArmed  = false;          // Options pressed once; press again to undo
    private final ElapsedTime deleteTimer = new ElapsedTime();
    private static final double DELETE_CONFIRM_S = 2.0;

    @Override
    public void initialize() {
        robot = new BiobuzzRobot(this);
        robot.initialize(25);
        battery = hardwareMap.voltageSensor.iterator().next();
        ballLeds = new BallCountLeds(hardwareMap, gamepad1, robot.intake);
        // Odometry: carry on from the last opmode's pose, as teleop does (BiobuzzRobot.savedPose).
        poseRestored = robot.restoreSavedPose();
        if (!poseRestored) robot.setStartPose(CAL_START_POSE);
        robot.shooter.setAlliance(robot.config.red);
        applyShooter();
        loadSaved();

        GamepadEx pad = new GamepadEx(gamepad1);
        pad.getGamepadButton(GamepadKeys.Button.DPAD_UP)
            .whenPressed(new InstantCommand(() -> selectPoint(1, 0)));
        pad.getGamepadButton(GamepadKeys.Button.DPAD_DOWN)
            .whenPressed(new InstantCommand(() -> selectPoint(-1, 0)));
        pad.getGamepadButton(GamepadKeys.Button.DPAD_RIGHT)
            .whenPressed(new InstantCommand(() -> selectPoint(0, 1)));
        pad.getGamepadButton(GamepadKeys.Button.DPAD_LEFT)
            .whenPressed(new InstantCommand(() -> selectPoint(0, -1)));
        pad.getGamepadButton(GamepadKeys.Button.SQUARE)
            .whenPressed(new InstantCommand(this::driveToPoint));
        pad.getGamepadButton(GamepadKeys.Button.RIGHT_STICK_BUTTON)
            .whenPressed(new InstantCommand(() -> { aiming = !aiming; applyShooter(); }));
        pad.getGamepadButton(GamepadKeys.Button.CIRCLE)
            .whenPressed(new InstantCommand(() -> { flywheelOn = !flywheelOn; applyShooter(); }));
        pad.getGamepadButton(GamepadKeys.Button.TRIANGLE)
            .whenPressed(new InstantCommand(() -> adjust(SPEED_STEP, 0)));
        pad.getGamepadButton(GamepadKeys.Button.CROSS)
            .whenPressed(new InstantCommand(() -> adjust(-SPEED_STEP, 0)));
        pad.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
            .whileHeld(robot.intake.shootWhileHeldCommand());
        pad.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
            .whenPressed(new InstantCommand(this::ballIn));
        pad.getGamepadButton(GamepadKeys.Button.SHARE)
            .whenPressed(new InstantCommand(() -> saveShot(false)));
        pad.getGamepadButton(GamepadKeys.Button.LEFT_STICK_BUTTON)
            .whenPressed(new InstantCommand(() -> saveShot(true)));
        pad.getGamepadButton(GamepadKeys.Button.OPTIONS)
            .whenPressed(new InstantCommand(this::undoLastSave));

        // Home Enable: hold Touchpad, then D-pad up / down / left, as in teleop (selectPoint() ignores
        // the D-pad while Touchpad is held).
        new Trigger(() -> gamepad1.touchpad && gamepad1.dpad_up)
            .whenActive(new InstantCommand(this::resetPose));
        new Trigger(() -> gamepad1.touchpad && gamepad1.dpad_down)
            .whenActive(robot.shooter.rezeroTurretCommand());
        new Trigger(() -> gamepad1.touchpad && gamepad1.dpad_left)
            .whenActive(new InstantCommand(this::zeroTurretByHand));
    }

    /** Touchpad + D-pad up: the robot is at CAL_START_POSE. */
    private void resetPose() {
        if (driveTo != null) {
            driveTo.cancel();
            driveTo = null;
        }
        holding = false;        // the held pose is in the old coordinates: drive() holds the new one
        if (!ShooterSubsystem.TURRET_ENABLED) aiming = false;   // the chassis aims: don't swing round by itself
        robot.setStartPose(CAL_START_POSE);
        poseRestored = false;
        setHomeNote("pose reset to the calibration start");
    }

    /** Touchpad + D-pad left: zero the turret where it is (it must have been centered by hand). */
    private void zeroTurretByHand() {
        robot.shooter.homeTurret();
        setHomeNote("turret ZEROED here by hand");
    }

    private void setHomeNote(String note) {
        homeNote = note;
        homeNoteTimer.reset();
        gamepad1.rumbleBlips(1);
    }

    private void showHomeNote() {
        if (!homeNote.isEmpty() && homeNoteTimer.seconds() < HOME_NOTE_S) telemetry.addData("Home", homeNote);
    }

    /** Between INIT and START the scheduler isn't running, so the hand resets are watched here. */
    @Override
    public void initialize_loop() {
        // The scheduler doesn't run yet, so clear the bulk cache and read the ball sensors here, as teleop does.
        robot.clearBulkCache();
        robot.intake.refreshSensors();
        ballLeds.update();

        boolean homeUp = gamepad1.touchpad && gamepad1.dpad_up;
        if (homeUp && !lastInitHomeUp) resetPose();
        lastInitHomeUp = homeUp;

        boolean dpadLeft = gamepad1.dpad_left;
        if (dpadLeft && !lastInitDpadLeft) zeroTurretByHand();
        lastInitDpadLeft = dpadLeft;

        Pose pose = robot.drive.pose();
        telemetry.addData("Start pose", "%s: x %.1f  y %.1f  hdg %.0f%s",
                poseRestored ? "from last run" : "calibration start",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()),
                poseRestored ? "  (" + BiobuzzRobot.savedPoseStatus + ")" : "");
        telemetry.addLine("Touchpad + D-pad up: reset to the calibration start pose");
        telemetry.addLine("D-pad left: zero the turret here (center it by hand first)");
        showHomeNote();
        telemetry.update();
    }

    // Loop (cycle) time, as in teleop: the time between run() calls, and a smoothed average.
    private final ElapsedTime cycleTimer = new ElapsedTime();
    private double cycleMs = 0, cycleAvgMs = 0;

    private void timeCycle() {
        cycleMs = cycleTimer.milliseconds();
        cycleTimer.reset();
        cycleAvgMs = cycleAvgMs == 0 ? cycleMs : cycleAvgMs + 0.05 * (cycleMs - cycleAvgMs);
    }

    @Override
    public void run() {
        timeCycle();
        robot.updatePose();
        super.run();
        watchHoming();
        hoodTriggers();
        psButton();
        watchLaunches();
        drive();
        robot.update();
        showTelemetry();
        ballLeds.update();
    }

    // == Driving =============================================================

    private void drive() {
        double axial   = -gamepad1.left_stick_y  * DRIVE_SCALE;
        double lateral = -gamepad1.left_stick_x  * DRIVE_SCALE;
        double yaw     = -gamepad1.right_stick_x * DRIVE_SCALE;
        boolean sticks = axial != 0 || lateral != 0 || yaw != 0;

        if (driveTo != null) {
            if (driveTo.isScheduled()) {
                if (!sticks) return;        // Pedro is driving
                driveTo.cancel();           // the driver takes over
            } else {
                aiming = true;              // arrived: aim at the goal
                applyShooter();
                holdAt(driveTarget);        // and hold the exact point (no drifting past it)
            }
            driveTo = null;
        }

        if (sticks) {
            holding = false;                // the driver has control
        } else {
            if (holding && aiming != holdAimed) holding = false;   // aim toggled: hold again
            if (holding) return;            // Pedro is holding the pose
            if (settled()) {                // sticks released and stopped: hold where we are
                Pose p = robot.drive.pose();
                double heading = aiming ? p.heading() + robot.shooter.getAimError() : p.heading();
                holdAt(new Pose(p.x(), p.y(), heading));
                return;
            }
        }

        if (yaw == 0 && aiming) {
            yaw = robot.turnForError(robot.shooter.getAimError(), MAX_AIM_TURN);
        }
        DrivePowers powers = ManualDrive.fieldCentric(axial, lateral, yaw, robot.drive.pose().heading());
        robot.drive.manual(powers);
    }

    private void driveToPoint() {
        Pose target = selectedPose();
        if (!onField(target)) return;
        if (driveTo != null) driveTo.cancel();
        Pose start = robot.drive.pose();
        // The turret aims, so keep the heading we have; only without it must the robot turn to face the goal.
        if (ShooterSubsystem.TURRET_ENABLED) target = new Pose(target.x(), target.y(), start.heading());
        Path path = Paths.path(line(start, target).linear(start, target));
        driveTo = new FollowPathCommand(robot.drive, path);
        driveTarget = target;
        holding = false;
        schedule(driveTo);
    }

    /** Have Pedro hold this pose (position and heading) until the driver takes over. */
    private void holdAt(Pose pose) {
        robot.drive.hold(pose);
        holding    = true;
        holdAimed  = aiming;
    }

    /** True once the robot has (nearly) stopped moving and turning. */
    private boolean settled() {
        return Math.hypot(robot.drive.velocity().vx, robot.drive.velocity().vy) < HOLD_SPEED_IPS
            && Math.abs(robot.drive.velocity().omega) < HOLD_TURN_RATE;
    }

    /** Field pose of the selected point, with the shooter (turret at 0, so the robot's back) facing the goal. */
    private Pose selectedPose() {
        Pose goal = robot.shooter.getGoal();
        double dir = Math.toRadians(goalFacingDeg(goal) + ANGLES[angleIndex]);
        double d   = DISTANCES[distIndex];
        double x   = goal.x() + d * Math.cos(dir);
        double y   = goal.y() + d * Math.sin(dir);
        return new Pose(x, y, Angle.normalizeSigned(
                Math.atan2(goal.y() - y, goal.x() - x) - ShooterSubsystem.TURRET_ZERO_RAD));
    }

    /** from, from + step, ... to. */
    private static double[] steps(double from, double to, double step) {
        int n = (int) Math.round((to - from) / step) + 1;
        double[] d = new double[n];
        for (int i = 0; i < n; i++) d[i] = from + i * step;
        return d;
    }

    private static double goalFacingDeg(Pose goal) {
        return goal.y() < 72 ? AUDIENCE_GOAL_FACING_DEG : FAR_GOAL_FACING_DEG;
    }

    private static String goalName(Pose goal) {
        return goal.y() < 72 ? "AUDIENCE" : "FAR";
    }

    private static boolean onField(Pose p) {
        return p.x() >= FIELD_MARGIN && p.x() <= 144 - FIELD_MARGIN
            && p.y() >= FIELD_MARGIN && p.y() <= 144 - FIELD_MARGIN;
    }

    private void selectPoint(int dDist, int dAngle) {
        if (gamepad1.touchpad) return;      // the D-pad is the home buttons while Touchpad is held
        distIndex  = Range.clip(distIndex + dDist, 0, DISTANCES.length - 1);
        angleIndex = Range.clip(angleIndex + dAngle, 0, ANGLES.length - 1);
        deleteArmed = false;
    }

    // == Shooter =============================================================

    private void adjust(double dSpeed, double dHoodDeg) {
        // Rounded so that repeated 0.1 steps don't drift (7.999999...)
        speed   = Range.clip(Math.round((speed + dSpeed) * 100) / 100.0, 0, ShooterSubsystem.FLYWHEEL_MAX_SPEED);
        hoodDeg = Range.clip(hoodDeg + dHoodDeg, ShooterSubsystem.HOOD_MIN_DEG, ShooterSubsystem.HOOD_MAX_DEG);
        applyShooter();     // the last shot keeps the settings it was taken with
        tableNote = "";     // no longer the table's values
    }

    private void applyShooter() {
        double setSpeed = flywheelOn ? speed : 0;
        if (aiming && ShooterSubsystem.TURRET_ENABLED) {
            robot.shooter.trackManualShot(setSpeed, hoodDeg);     // the turret follows the goal
        } else {
            // The turret is held at 0; a re-zero that is running keeps its own target.
            robot.shooter.setManual(setSpeed, hoodDeg,
                    robot.shooter.isHoming() ? robot.shooter.getTurretTargetRad() : 0);
        }
    }

    /** When a turret re-zero ends (done or failed), send the turret back to 0 if it isn't aiming. */
    private void watchHoming() {
        boolean homing = robot.shooter.isHoming();
        if (wasHoming && !homing) applyShooter();
        wasHoming = homing;
    }

    private void hoodTriggers() {
        boolean rt = gamepad1.right_trigger > 0.5, lt = gamepad1.left_trigger > 0.5;
        if (rt && !lastRT) adjust(0, 1);
        if (lt && !lastLT) adjust(0, -1);
        lastRT = rt;
        lastLT = lt;
    }

    /** PS has no SolversLib button, so it is edge-detected here, like the triggers. */
    private void psButton() {
        boolean ps = gamepad1.ps;
        if (ps && !lastPS) setFromTable();
        lastPS = ps;
    }

    /**
     * PS: set speed and hood to what the shot table gives for the distance the shooter is working out
     * this loop (the same lookup teleop shoots with, SHOT_SPEED_SCALE included).  Refused, settings
     * unchanged, if there is no usable distance (pose not a number, or 0 before the first loop).
     * Outside the table's range the end row is used, and the note says so.
     */
    private void setFromTable() {
        Pose   pose = robot.drive.pose();
        double dist = robot.shooter.getDistance();
        double tSpeed = robot.shooter.getTableSpeed(), tHood = robot.shooter.getTableHoodDeg();
        if (!Double.isFinite(pose.x()) || !Double.isFinite(pose.y()) || !Double.isFinite(dist) || dist <= 0
                || !Double.isFinite(tSpeed) || !Double.isFinite(tHood)) {
            tableNote = "table: NO DISTANCE, unchanged";
            gamepad1.rumbleBlips(3);
            return;
        }
        speed   = Range.clip(Math.round(tSpeed * 100) / 100.0, 0, ShooterSubsystem.FLYWHEEL_MAX_SPEED);
        hoodDeg = Range.clip(Math.round(tHood * 10) / 10.0, ShooterSubsystem.HOOD_MIN_DEG, ShooterSubsystem.HOOD_MAX_DEG);
        applyShooter();
        String end = dist < ShooterSubsystem.tableMinDist() ? " (below table, end row)"
                   : dist > ShooterSubsystem.tableMaxDist() ? " (beyond table, end row)" : "";
        tableNote = String.format(Locale.US, "table @ %.1f in%s", dist, end);
        deleteArmed = false;
        gamepad1.rumbleBlips(1);
    }

    // == Flight time =========================================================

    /**
     * A ball left when the count drops while shooting (the count lags by the sensor debounce).
     * Record everything about the shot as it was then; it replaces the previous last shot.
     */
    private void watchLaunches() {
        int count = robot.intake.ballCount();
        double now = clock.seconds();

        speedHistory.addLast(new double[] { now, robot.shooter.getActualSpeed() });
        while (speedHistory.size() > 1 && now - speedHistory.peekFirst()[0] > SPEED_HISTORY_S) {
            speedHistory.removeFirst();
        }

        if (count < lastBallCount && (robot.intake.getMode() == IntakeSubsystem.Mode.SHOOTING
                || robot.intake.getMode() == IntakeSubsystem.Mode.CLEARING)) {   // the last ball empties the column
            Pose pose = robot.drive.pose();
            Shot s = new Shot();
            s.launchT    = now - IntakeSubsystem.COUNT_DEBOUNCE_MS / 1000.0;
            s.speedSet   = speed;
            s.hood       = hoodDeg;
            s.speedMeas  = speedAt(s.launchT);
            s.volts      = battery.getVoltage();
            s.x          = pose.x();
            s.y          = pose.y();
            s.headingDeg = Math.toDegrees(pose.heading());
            s.dist       = robot.shooter.getDistance();
            lastShot = s;
        }
        lastBallCount = count;
    }

    /** Measured wheel speed (m/s) at clock time t (nearest remembered sample). */
    private double speedAt(double t) {
        double best = robot.shooter.getActualSpeed(), bestDt = Double.MAX_VALUE;
        for (double[] h : speedHistory) {
            double dt = Math.abs(h[0] - t);
            if (dt < bestDt) { bestDt = dt; best = h[1]; }
        }
        return best;
    }

    /** L1: the last shot went in; its flight time is now - launch. */
    private void ballIn() {
        if (lastShot == null || !Double.isNaN(lastShot.tof)) return;
        double t = clock.seconds() - lastShot.launchT;
        if (t <= MAX_FLIGHT_S) lastShot.tof = t;
    }

    // == Saving ==============================================================
    // Every save appends one row, from wherever the robot is: nothing is replaced or filtered.
    // Options (twice) undoes this session's last save.  Before every change the old file is copied to
    // shooter_cal.csv.bak-<time> (the newest 5 are kept), so mistakes can be undone.

    private File csvFile() {
        return new File(AppUtil.FIRST_FOLDER, CSV_NAME);
    }

    private static boolean isComp(String[] f) {
        return f.length > COL_KIND && KIND_COMP.equals(f[COL_KIND].trim());
    }

    private List<String> readLines() throws Exception {
        List<String> lines = new ArrayList<>();
        File file = csvFile();
        if (!file.exists()) return lines;
        try (BufferedReader in = new BufferedReader(new FileReader(file))) {
            String line;
            while ((line = in.readLine()) != null) {
                if (!line.trim().isEmpty()) lines.add(line);
            }
        }
        return lines;
    }

    /** Back up the file, then write the header, the old rows (minus removeRow, its last copy) and addRow (if any). */
    private void rewrite(String addRow, String removeRow) throws Exception {
        List<String> lines = readLines();
        File file = csvFile();
        if (file.exists()) {
            String stamp = new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(new Date());
            try (FileWriter bak = new FileWriter(new File(AppUtil.FIRST_FOLDER, CSV_NAME + BACKUP_TAG + stamp))) {
                for (String line : lines) bak.write(line + "\n");
            }
            pruneBackups();
        }
        if (removeRow != null) {
            int i = lines.lastIndexOf(removeRow);
            if (i < 0) throw new IllegalStateException("row not in the file any more");
            lines.remove(i);
        }
        try (FileWriter out = new FileWriter(file, false)) {
            out.write(CSV_HEADER + "\n");
            for (String line : lines) {
                if (!line.startsWith("time,")) out.write(line + "\n");   // the header is written above
            }
            if (addRow != null) out.write(addRow + "\n");
        }
    }

    /** Keep only the newest MAX_BACKUPS timestamped backups (the names sort oldest first). */
    private void pruneBackups() {
        File[] old = AppUtil.FIRST_FOLDER.listFiles((dir, name) -> name.startsWith(CSV_NAME + BACKUP_TAG));
        if (old == null || old.length <= MAX_BACKUPS) return;
        Arrays.sort(old);
        for (int i = 0; i < old.length - MAX_BACKUPS; i++) old[i].delete();
    }

    private void loadSaved() {
        saved.clear();
        try {
            for (String line : readLines()) {
                String[] f = line.split(",", -1);
                if (f.length >= 12 && !line.startsWith("time,")) saved.add(f);
            }
        } catch (Exception e) {
            lastSave = "READ FAILED: " + e;
        }
    }

    /** Save the last shot, where it was taken: as a best shot (feeds SHOT_TABLE), or as a compensation shot. */
    private void saveShot(boolean comp) {
        deleteArmed = false;
        if (lastShot == null) {
            lastSave = "no shot yet: shoot one ball first";
            return;
        }
        Shot s = lastShot;
        if (comp ? s.savedComp : s.savedBest) {
            lastSave = "this shot is already saved as " + (comp ? "comp" : "best") + ": shoot another";
            return;
        }
        String goal = goalName(robot.shooter.getGoal());
        String tof = Double.isNaN(s.tof) ? "" : String.format(Locale.US, "%.3f", s.tof);
        // set_dist and set_angle are left blank: the shot is calibrated where it was taken (x, y, dist).
        String row = String.format(Locale.US, "%s,%s,,,%.1f,%.1f,%.1f,%.1f,%.0f,%.1f,%s,%d,%s,%.0f,%.2f,%.3f,%.1f,%.3f",
                new SimpleDateFormat("yyyy-MM-dd HH:mm:ss", Locale.US).format(new Date()),
                goal, s.x, s.y, s.headingDeg, s.dist, ShooterSubsystem.speedToRpm(s.speedSet), 90 - s.hood, tof,
                Double.isNaN(s.tof) ? 0 : 1, comp ? KIND_COMP : KIND_BEST, ShooterSubsystem.speedToRpm(s.speedMeas), s.volts,
                s.speedSet, s.hood, s.speedMeas);
        try {
            rewrite(row, null);
            saved.add(row.split(",", -1));
            sessionSaves.add(row);
            if (comp) s.savedComp = true; else s.savedBest = true;
            lastSave = String.format(Locale.US, "saved %s  %.1f in  %.2f m/s hood %.1f%s",
                    comp ? "COMP" : "best", s.dist, s.speedSet, s.hood,
                    tof.isEmpty() ? "  (no flight time)" : "");
            gamepad1.rumble(200);
        } catch (Exception e) {
            lastSave = "SAVE FAILED: " + e;
        }
    }

    /** First press arms, a second press within DELETE_CONFIRM_S removes this session's last save. */
    private void undoLastSave() {
        if (sessionSaves.isEmpty()) {
            lastSave = "nothing saved this session to undo";
            deleteArmed = false;
            return;
        }
        if (!deleteArmed || deleteTimer.seconds() > DELETE_CONFIRM_S) {
            deleteArmed = true;
            deleteTimer.reset();
            return;
        }
        String row = sessionSaves.get(sessionSaves.size() - 1);
        try {
            rewrite(null, row);
            sessionSaves.remove(sessionSaves.size() - 1);
            for (int i = saved.size() - 1; i >= 0; i--) {
                if (String.join(",", saved.get(i)).equals(row)) { saved.remove(i); break; }
            }
            String[] f = row.split(",", -1);
            lastSave = String.format(Locale.US, "undone: %s  %s in  %s",
                    isComp(f) ? "COMP" : "best", f[7], settings(f));
            gamepad1.rumbleBlips(2);
        } catch (Exception e) {
            lastSave = "UNDO FAILED: " + e;
        }
        deleteArmed = false;
    }

    /** A saved row's "speed/hood" (m/s, deg from horizontal); rows from before 2026-12-30 are converted. */
    private static String settings(String[] f) {
        double mps, hood;
        if (f.length > COL_HOOD && !f[COL_SPEED].trim().isEmpty() && !f[COL_HOOD].trim().isEmpty()) {
            mps  = Double.parseDouble(f[COL_SPEED]);
            hood = Double.parseDouble(f[COL_HOOD]);
        } else {
            mps  = ShooterSubsystem.rpmToSpeed(Double.parseDouble(f[COL_RPM]));     // each shooter has its own file
            hood = 90 - Double.parseDouble(f[COL_HOOD_VERT]);
        }
        return String.format(Locale.US, "%.2f/%.1f", mps, hood);
    }

    /** Saved best shots within NEAR_DIST of a distance: "n (speed/hood, ...)". */
    private String savedNear(double dist) {
        StringBuilder sb = new StringBuilder();
        int n = 0;
        for (String[] f : saved) {
            if (isComp(f)) continue;
            try {
                if (Math.abs(Double.parseDouble(f[7]) - dist) > NEAR_DIST) continue;
                String s = settings(f);
                if (n++ < 4) sb.append(sb.length() > 0 ? ", " : "").append(s);
            } catch (NumberFormatException e) {
                continue;
            }
        }
        return n == 0 ? "none" : n + "  (" + sb + (n > 4 ? ", ..." : "") + ")";
    }

    // == Telemetry ===========================================================

    // Above these lines the subsystems have already shown theirs, as in teleop: Balls, Shooter (and
    // BLOCKED), Flywheel (target / actual, power, hood), Turret (aim error), Goals.  So only what
    // teleop shows itself (Cycle, Pose, Log) and the calibration's own state is added here.
    private void showTelemetry() {
        Pose pose   = robot.drive.pose();
        Pose target = selectedPose();
        boolean driving = driveTo != null && driveTo.isScheduled();

        telemetry.addData("Cycle", "%4.1f ms  (avg %4.1f)", cycleMs, cycleAvgMs);
        telemetry.addData("Pose", "x %5.1f  y %5.1f  hdg %5.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Log", robot.shooterLogStatus());
        showHomeNote();

        // The set speed is shown even while off (Triangle/Cross still change it; the Flywheel line
        // above then says 0), so a flywheel switched off with Circle doesn't look stuck at zero.
        double measured = robot.shooter.getActualSpeed();
        telemetry.addData("Cal", "set %5.2f m/s  %s  %s  %s", speed,
                !flywheelOn ? "OFF (Circle to start)"
                        : ShooterSubsystem.speedToRpm(Math.abs(measured - speed)) < AT_SPEED_RPM ? "AT SPEED" : "spinning up",
                !ShooterSubsystem.TURRET_ENABLED ? (aiming ? "chassis aims" : "aim off")
                        : aiming ? "turret aims" : "turret at 0 (R3 to aim)", tableNote);
        telemetry.addData("Point", "%.0f in @ %+.0f deg -> (%.1f, %.1f) %s",
                DISTANCES[distIndex], ANGLES[angleIndex], target.x(), target.y(),
                !onField(target) ? "OFF FIELD" : driving ? "DRIVING" : "");
        if (lastShot == null) {
            telemetry.addData("Last shot", "none yet: load ONE ball and shoot (R1)");
        } else {
            Shot s = lastShot;
            telemetry.addData("Last shot", "%.2f m/s (meas %.2f)  hood %.1f  %.1f V  tof %s%s",
                    s.speedSet, s.speedMeas, s.hood, s.volts,
                    Double.isNaN(s.tof) ? "none (L1 when it goes in)" : String.format(Locale.US, "%.3f s", s.tof),
                    (s.speedSet != (flywheelOn ? speed : 0) || s.hood != hoodDeg) ? "  [changed since]" : "");
            telemetry.addData("  at", "x %.1f  y %.1f  hdg %.1f  dist %.1f", s.x, s.y, s.headingDeg, s.dist);
        }
        if (deleteArmed && deleteTimer.seconds() <= DELETE_CONFIRM_S) {
            telemetry.addLine(">>> UNDO the last save?  Press Options again <<<");
        }
        int comps = 0;
        for (String[] f : saved) if (isComp(f)) comps++;
        telemetry.addData("Saved", "%d best, %d comp  %s", saved.size() - comps, comps, lastSave);
        telemetry.addData("Near (" + (int) NEAR_DIST + " in)", "%s", savedNear(robot.shooter.getDistance()));
        telemetry.update();
    }
}
