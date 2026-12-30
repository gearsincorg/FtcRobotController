package org.firstinspires.ftc.teamcode;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Vector2D;
import com.pedropathing.utils.Angle;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.util.Range;
import com.qualcomm.robotcore.util.RobotLog;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.FunctionalCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.util.AutoConfig;
import org.firstinspires.ftc.teamcode.util.ShooterLog;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ColorSpace;
import org.opencv.core.Scalar;

public class BiobuzzRobot {

    // #########################################################################
    // ##  FEATURE SWITCHES - true / false settings to change in a hurry
    // ##  Search the project for "FEATURE SWITCHES" to find them all.
    // ##  Re-deploy after changing one.  "Match" = the setting for a match.
    // #########################################################################

    // ---- SHOOTER_LOG ------------------------------------------- Match: OFF
    //  FULL_LOG : one row per loop to /sdcard/FIRST/shooter_log/ with the
    //             flywheel, state, gate and boost columns plus the turret,
    //             odometry and timing columns (plot with python
    //             tools/shotlog.py).  Costs about 2.6 ms of a 25 ms loop
    //             (measured 2026-11-30).
    //  TINY_LOG : the same file with only the flywheel, state, gate and boost
    //             columns (cheaper; not measured).
    //  OFF      : no log.  Use this for competition.
    public static final ShooterLog.Mode SHOOTER_LOG = ShooterLog.Mode.FULL_LOG;

    // ---- DRIVE_UPDATE_FIRST ------------------------------------- Match: true
    //  true  : the pose is read at the START of each loop, so the turret aims
    //          from a fresh pose.  Teleop sets the stick command first; path
    //          commands start one loop later.
    //  false : the pose is read at the END of the loop, as before (about a loop
    //          old when the turret aims).
    public static final boolean DRIVE_UPDATE_FIRST = true;

    // #########################################################################
    // ##  END OF FEATURE SWITCHES
    // #########################################################################
    public IntakeSubsystem intake;
    public VisionSubsystem vision;
    public ShooterSubsystem shooter;
    public Follower drive;
    public AutoConfig config;

    // Per-loop shooter log (util/ShooterLog): one CSV row per loop for the whole run, on the hub in
    // /sdcard/FIRST/shooter_log/.  Pull and plot with `python tools/shotlog.py`.
    // Switched by SHOOTER_LOG (FEATURE SWITCHES, top of this class).
    public ShooterLog shooterLog;

    // Hub health (a once-a-second background reader) and the end-of-run loop summary file: both
    // work whatever SHOOTER_LOG is, so a run with the log OFF still leaves its loop times.
    public final org.firstinspires.ftc.teamcode.util.HubHealth hubHealth = new org.firstinspires.ftc.teamcode.util.HubHealth();
    public org.firstinspires.ftc.teamcode.util.LoopSummary loopSummary;

    // Match-safe auto event log (util/AutoEventLog): one line per goto / hive check, written once at the end
    // of the run whatever SHOOTER_LOG is.  Only auto makes one (GFORCE_Auto); null elsewhere.
    public org.firstinspires.ftc.teamcode.util.AutoEventLog eventLog;
    private boolean spinupLogged = false;   // the event log's spinup line (first time at speed after START)

    // Practice shot scoring on gamepad 2 (util/ShotScorer: L1 miss, R1 hit, Share undo; one press per ball), in every
    // opmode that calls update().  Writes /sdcard/FIRST/shot_scores/ only when the scorer presses something.
    public org.firstinspires.ftc.teamcode.util.ShotScorer scorer;

    private OpMode  opMode;

    public static final ColorRange POLLEN_YELLOW = new ColorRange(
        ColorSpace.YCrCb,
        new Scalar( 128, 135, 29),
        new Scalar(255, 166, 120)
    );

    public BiobuzzRobot(OpMode opmode) {
        this.opMode = opmode;
    }

    public void initialize() {
        initialize(0);
    }

    /** maxPathSpeed caps path following (inches/sec); 0 = no cap. */
    public void initialize(double maxPathSpeed) {
        // Bulk reads: each hub's encoders, velocities and digital inputs come back in ONE
        // transaction per loop instead of one per read (each read costs ~2 ms).  MANUAL: the
        // scheduler clears the cache at the end of every CommandScheduler.run(), so the next loop
        // reads fresh values.  Anything that reads hardware outside the scheduler (e.g. during
        // init_loop) must call clearBulkCache() first, or it sees the same values forever.
        CommandScheduler.getInstance().setBulkReading(opMode.hardwareMap, LynxModule.BulkCachingMode.MANUAL);

        vision = new VisionSubsystem(opMode);
        vision.init();

        // Where the robot really is, before the next lines reset the OctoQuad
        refreshSavedPose(opMode.hardwareMap);

        // Setup robot
        drive = maxPathSpeed > 0
                ? Constants.create(opMode.hardwareMap, maxPathSpeed)
                : Constants.create(opMode.hardwareMap);

        // Shooter aims from odometry, so it needs the drive's Follower.
        shooter = new ShooterSubsystem(opMode, drive);
        shooter.init();

        // Intake waits for the shooter to be ready before feeding each ball.
        intake = new IntakeSubsystem(opMode, shooter::isReady);
        intake.init();

        // Shoot held shows why a shot is blocked.  Boost (full-power speed recovery) runs while shoot
        // is held (after each ball) or the intake is full (ready before the driver fires).
        shooter.setShootingSupplier(intake::isShooting);
        intake.setFlywheelDipSupplier(() ->
                shooter.getTargetRPM() - shooter.getActualRPM() > IntakeSubsystem.START_PUSH_DIP_RPM);
        shooter.setBoostSupplier(() -> intake.isShooting() || intake.isFull());

        // Start on the alliance chosen in the auto setup menu (Share / Options still override).
        scorer = new org.firstinspires.ftc.teamcode.util.ShotScorer(opMode);

        config = new AutoConfig(opMode);
        config.initialize();

        // Camera exposure and gain come from the saved auto setup in every opmode (auto's menu
        // changes them live during init).
        vision.setManualExposure(config.cameraExposure, config.cameraGain);

        if (SHOOTER_LOG != ShooterLog.Mode.OFF) {
            shooterLog = new ShooterLog(opMode, SHOOTER_LOG, hubHealth);
            shooterLog.start(opMode.getClass().getSimpleName());
        }
    }

    // Loop order (switch DRIVE_UPDATE_FIRST, FEATURE SWITCHES at the top of this class): where in
    // the loop Pedro reads the pose and sends the drive command (Follower.update()).
    //   false: at the END of the loop (update()), so the turret aims from a pose about a loop old.
    //   true:  at the START (updatePose(), before the subsystems), so the turret aims from a fresh pose;
    //          a drive command set during the loop goes out at the start of the next one, so teleop
    //          sets it first (before updatePose()) to keep the stick-to-motor delay as it was, and
    //          path commands start one loop later.  Opmodes call updatePose() first in run() and
    //          update() last; only one of the two does the Follower.update().  The log's pose_age_ms
    //          shows the difference.

    /** Start of the loop: reads the pose and sends the drive command if DRIVE_UPDATE_FIRST. */
    public void updatePose() {
        if (DRIVE_UPDATE_FIRST) driveUpdate();
    }

    private void driveUpdate() {
        long start = System.nanoTime();     // Pedro reads the pose first thing in update()
        drive.update();
        shooter.setPoseTiming(start, (System.nanoTime() - start) / 1e6);
        org.firstinspires.ftc.teamcode.util.LoopProfiler.add(
                org.firstinspires.ftc.teamcode.util.LoopProfiler.Phase.DRIVE, start);
    }

    /***
     * End of the loop: update any required robot functions (the drive too, unless DRIVE_UPDATE_FIRST).
     */
    public void update() {
        if (!DRIVE_UPDATE_FIRST) driveUpdate();
        if (startPoseSet) savedPose = drive.pose();   // for the next opmode (see savedPose)
        hubHealth.poke(vision);
        if (scorer != null) scorer.update(intake, shooter, drive);
        if (eventLog != null && !spinupLogged && eventLog.started() && shooter.getTargetRPM() > 0 && shooter.isAtSpeed()) {
            spinupLogged = true;
            eventLog.spinup(shooter.getActualSpeed());
        }
        if (shooterLog != null) shooterLog.row(shooter, intake, drive, vision);   // after the subsystems ran this loop
        if (loopSummary == null) loopSummary = new org.firstinspires.ftc.teamcode.util.LoopSummary(opMode, hubHealth);
        loopSummary.record();
        org.firstinspires.ftc.teamcode.util.LoopProfiler.reset();   // the next loop's phase totals start from zero
    }

    /** End of the run (teleop and auto call it from end()): writes the loop summary file. */
    public void finish() {
        if (loopSummary != null) loopSummary.write();
        if (eventLog != null) eventLog.write();
    }

    /** One telemetry line about the shooter log: its file and row count, or why it isn't logging. */
    public String shooterLogStatus() {
        return shooterLog == null ? "off" : shooterLog.getStatus();
    }

    // == Odometry start ========================================================

    /**
     * The odometry does NOT carry over between opmodes: Pedro's OctoQuadLocalizer constructor calls
     * resetLocalizerAndCalibrateIMU(), so every opmode starts at (0, 0, 0).  So the pose is saved
     * here, every loop (update()), by any opmode that was given a known start pose (auto, teleop,
     * Shooter Calibration), and teleop restores it at init with restoreSavedPose().  Static, so it
     * survives opmode changes; null again after the Robot Controller app restarts (a power cycle
     * or a new deploy).  An opmode that never set a start pose (e.g. a test opmode starting at
     * (0, 0, 0)) doesn't overwrite it.
     *
     * The saved pose is from the last loop, but auto is often cut off while driving and the robot then rolls on
     * (2026-12-26: 33-42 in/s at the cutoff).  The OctoQuad keeps tracking between opmodes, so
     * refreshSavedPose() reads its pose at the next init, before it is reset.
     */
    private static Pose savedPose = null;
    private boolean startPoseSet = false;   // this opmode has set a start pose, so its pose is real

    /** The pose the last opmode with a known start ended at, or null if none since the app started. */
    public static Pose getSavedPose() { return savedPose; }

    /** What the last refreshSavedPose() did, for telemetry. */
    public static String savedPoseStatus = "";

    /**
     * Bring the saved pose up to date with the OctoQuad, which has gone on tracking since the last opmode stopped
     * (run-on, or the robot rolled by hand; not lifted).  Call it before anything builds an OctoQuadLocalizer.  One
     * quick read, no waiting; if it can't be used the saved pose stays as it was.  (2026-12-26, run on the robot)
     */
    public static void refreshSavedPose(HardwareMap hardwareMap) {
        savedPoseStatus = "";
        if (savedPose == null) return;
        if (!Constants.octoQuadHasFieldPose) { savedPoseStatus = "last loop"; return; }
        try {
            OctoQuad octoQuad = hardwareMap.get(OctoQuad.class, "octoquad");
            OctoQuad.LocalizerDataBlock data = new OctoQuad.LocalizerDataBlock();
            octoQuad.readLocalizerData(data);
            if (!data.isDataValid()) octoQuad.readLocalizerData(data);   // a bad read now and then is normal
            double x = data.posX_mm / 25.4, y = data.posY_mm / 25.4;     // as OctoQuadLocalizer.update()
            if (!data.isDataValid() || x < 0 || x > 144 || y < 0 || y > 144) {
                savedPoseStatus = "last loop, OctoQuad " + (data.isDataValid() ? "off the field" : "read failed");
            } else {
                savedPoseStatus = String.format(java.util.Locale.US, "tracked, moved %.1f in since stop",
                        Math.hypot(x - savedPose.x(), y - savedPose.y()));
                savedPose = new Pose(x, y, data.heading_rad);
            }
        } catch (Exception e) {
            savedPoseStatus = "last loop, OctoQuad read failed";
        }
        RobotLog.ii("SAVEDPOSE", "%.1f %.1f %.0f %s",
                savedPose.x(), savedPose.y(), Math.toDegrees(savedPose.heading()), savedPoseStatus);
    }

    /** Set the odometry to a known pose and save it.  Use this, not drive.setPose(). */
    public void setStartPose(Pose pose) {
        drive.setPose(pose);
        Constants.octoQuadHasFieldPose = true;
        savedPose = pose;
        startPoseSet = true;
    }

    /** Set the odometry to the saved pose (where the last opmode ended).  False if there is none. */
    public boolean restoreSavedPose() {
        if (savedPose == null) return false;
        setStartPose(savedPose);
        return true;
    }

    // == Current path (for telemetry) ==========================================

    private String   pathName  = null;
    private String[] lineNames = new String[0];

    /** Called by NamedFollowPathCommand when a path starts. */
    public void setCurrentPath(String name, String[] lines) {
        pathName  = name;
        lineNames = lines;
    }

    /**
     * The path being followed (or the last one, while holding its end), and the line within it:
     * e.g. "plan > Left flower (1/1)".  "none" before the first path.
     */
    public String pathStatus() {
        String end = lastGotoEnd == null ? "" : "  [" + lastGotoEnd + "]";
        if (pathName == null) return "none" + end;
        int i = drive.pathIndex();
        if (i < 0 || i >= lineNames.length) return pathName + end;
        return String.format("%s > %s (%d/%d)%s", pathName, lineNames[i], i + 1, lineNames.length, end);
    }

    private String lastGotoEnd = null;

    /** Called by GoToCommand when a goto ends: how it ended, e.g. "Left flower stopped 840 ms".  Shown by pathStatus(). */
    public void setLastGotoEnd(String text) {
        lastGotoEnd = text;
    }

    /** Called by GoToCommand when a goto ends: one line in the auto event log (if this opmode has one). */
    public void logGotoEnd(String label, String how, long ms, double tx, double ty, double thDeg, boolean pulsed) {
        if (eventLog == null) return;
        Pose p = drive.pose();
        eventLog.gotoEnd(label, how, ms, p.x(), p.y(), Math.toDegrees(p.heading()), tx, ty, thDeg, pulsed);
    }

    /** A plan checkHive block: runs the vision check and logs what it decided. */
    public boolean checkHiveLogged() {
        return checkHiveLogged(false, false, 0);
    }

    /** Same; notSeenAsUp: a hive that isn't seen counts as up (VisionSubsystem.checkHive(boolean)).
     *  waitedMs: how long the check waited to see the hive, for the log. */
    public boolean checkHiveLogged(boolean notSeenAsUp, boolean far, long waitedMs) {
        boolean up = vision.checkHive(notSeenAsUp, far);
        if (eventLog != null) {
            Pose p = drive.pose();
            eventLog.hiveCheck(up, vision.isHiveMidway(), far, vision.getTiltAngleDeg(),
                    vision.getHiveSide(), vision.getHiveRollDeg(), waitedMs, p.x(), p.y(), Math.toDegrees(p.heading()));
        }
        return up;
    }

    /** Throw away the bulk-read cache so the next hardware read is fresh (for reads outside the scheduler). */
    public void clearBulkCache() {
        for (LynxModule hub : opMode.hardwareMap.getAll(LynxModule.class)) {
            hub.clearBulkCache();
        }
    }

    // == Heading control for manual driving ====================================

    private static final Controller FALLBACK_HEADING = Controller.proportional(2.0);

    /** The heading controller Foresight uses for path following (tuned in pedro/Constants). */
    public Controller headingController() {
        return drive.algorithm() instanceof Foresight
                ? ((Foresight) drive.algorithm()).config.headingFeedback.get()
                : FALLBACK_HEADING;
    }

    /** Clear the controller's memory; call when a heading lock or turn starts. */
    public void resetHeadingController() {
        headingController().reset();
    }

    private static final Controller NO_FEEDFORWARD = Controller.zero;

    /** Foresight's static heading feedforward (pedro/Constants), or none if it isn't Foresight. */
    private Controller headingStaticFF() {
        return drive.algorithm() instanceof Foresight
                ? ((Foresight) drive.algorithm()).config.headingStaticFF.get()
                : NO_FEEDFORWARD;
    }

    /**
     * How far (radians, + is CCW) the robot would keep turning if it braked now, from its turn rate
     * and Foresight's headingBrakeCoefficients (x = linear, y = quadratic):
     * omega * linear + omega * |omega| * quadratic.  Same model Foresight uses (getBrakeDisplacement).
     */
    public double headingBrakeDisplacement() {
        if (!(drive.algorithm() instanceof Foresight)) return 0;
        Vector2D k = ((Foresight) drive.algorithm()).config.headingBrakeCoefficients.get();
        double omega = drive.velocity().omega;
        return omega * k.x() + omega * Math.abs(omega) * k.y();
    }

    /**
     * Turn power (+ is counter-clockwise, like Pedro) that removes a heading error, limited to
     * +/- maxTurn.  errorRad is target minus actual.  This mirrors what Foresight does when it
     * follows a path: the error is measured from where the heading would stop if the robot braked
     * now (heading + headingBrakeDisplacement()), not from where it is.  That look-ahead is the
     * loop's damping: without it the P gain (about 2.6 per radian) overshoots and oscillates after
     * a large error (a bump, or turning while driving).  Driving and paths use the same
     * coefficients, so they feel the same; tune the damping there (pedro/Constants).  Then the tuned headingFeedback controller
     * plus headingStaticFF in the direction of the error, as Foresight.headingFeedback() (private).
     * No deadband, exactly as Foresight.
     */
    public double turnForError(double errorRad, double maxTurn) {
        double error = Angle.normalizeSigned(errorRad - headingBrakeDisplacement());
        double turn  = headingController().calculate(0, error)
                     + headingStaticFF().calculate(0, Angle.turnDirection(error));
        return Range.clip(turn, -maxTurn, maxTurn);
    }

    /** Turn power to point the robot at a field heading (radians), limited to +/- maxTurn. */
    public double turnToHeading(double targetRad, double maxTurn) {
        return turnForError(targetRad - drive.pose().heading(), maxTurn);
    }

    // == Auto aiming (the chassis turns by shooter.getAimError()) ================

    /**
     * Give up turning to the goal after this long and shoot anyway (the volley still needs isAimed()).
     * The chassis aims (TURRET_ENABLED false): it may have to turn, so 2000 ms.
     */
    public static final long   AIM_TIMEOUT_MS        = 2000;
    /** Same with the turret aiming: only a short wait, e.g. for a flywheel RPM change (2026-12-03). */
    public static final long   AIM_TIMEOUT_TURRET_MS = 750;
    /** The aim timeout in use: AIM_TIMEOUT_TURRET_MS with the turret enabled, else AIM_TIMEOUT_MS. */
    public static long aimTimeoutMs() {
        return ShooterSubsystem.TURRET_ENABLED ? AIM_TIMEOUT_TURRET_MS : AIM_TIMEOUT_MS;
    }
    /** Aimed counts only once the turn has (nearly) stopped, so the volley doesn't start mid-swing. */
    private static final double AIM_SETTLED_TURN_RATE = Math.toRadians(20);   // rad/s
    /**
     * Longest an auto volley may take from when shoot is asked for, spin-up and aiming included.
     * shootAllCommand's own VOLLEY_TIMEOUT_MS only starts at the first feed, so if the shooter never
     * gets ready (flywheel short of target, chassis never aimed) the volley would wait forever.
     */
    public static final long   VOLLEY_MAX_MS         = 2500;
    /** Re-send the hold heading when the aim moves this much (the turret pivot moves as the robot turns). */
    private static final double AIM_RETARGET_RAD      = Math.toRadians(1);

    /**
     * Auto: turn in place until the shooter points at the goal, using Pedro's hold (so the turn uses
     * the same Foresight heading controller as paths; no separate gains).  Holds the x/y where it
     * started and the heading pose.heading + shooter.getAimError(), re-aimed as that moves.  Finishes
     * when shooter.isAimed() and the turn has settled.  With TURRET_ENABLED, getAimError() is 0
     * while the turret can reach the goal, so this just holds where it is and finishes once
     * settled; it only turns if the turret is at a soft limit.  Pedro keeps holding that pose
     * afterwards, until the next path.  Use with a timeout (aimAndShootCommand does).
     *
     * The hold is only used when the chassis must turn (2026-12-14, tested on the robot):
     * |getAimError()| at least AIM_RETARGET_RAD, i.e. the turret is disabled or at a soft limit.
     * Otherwise this never touches the follower, so a goto, jiggle or prune running beside a shoot
     * keeps driving (shoot on the move, shoot while collecting); it was pinning the robot where the
     * shoot began, which was only needed when the robot aimed itself.  Once it has started holding it
     * keeps re-aiming until it ends, and only then waits for the turn to settle.
     */
    public Command aimAtGoalCommand() {
        double[] hold = new double[3];   // x, y, heading being held
        boolean[] holding = new boolean[1];
        Runnable holdIfTurning = () -> {
            double error = shooter.getAimError();
            double heading = drive.pose().heading() + error;
            if (!holding[0]) {
                if (Math.abs(error) < AIM_RETARGET_RAD) return;   // the turret has it: leave the follower alone
                Pose p = drive.pose();
                hold[0] = p.x();
                hold[1] = p.y();
            } else if (Math.abs(Angle.normalizeSigned(heading - hold[2])) < AIM_RETARGET_RAD) return;
            holding[0] = true;
            hold[2] = heading;
            drive.hold(new Pose(hold[0], hold[1], hold[2]));
        };
        return new FunctionalCommand(
                () -> { holding[0] = false; holdIfTurning.run(); },
                holdIfTurning,
                interrupted -> {},
                () -> shooter.isAimed() && (!holding[0] || Math.abs(drive.velocity().omega) < AIM_SETTLED_TURN_RATE));
    }

    /**
     * Auto volley: turn to the goal (at most aimTimeoutMs()), then fire every ball
     * (intake.shootAllCommand(), at most VOLLEY_MAX_MS; on timeout shoot is released and any balls
     * left stay in the column).  The shooter must already be tracking.  Auto turns on
     * setRequireChassisAim(true), so no ball is fed while the chassis is off target.
     */
    public Command aimAndShootCommand() {
        return aimAndShootCommand(0);
    }

    /**
     * Same, but the shooter runs for at least minShootTimeMs from when feeding first starts, so the
     * volley doesn't end just because the transfer is empty: pollen released from the flower has
     * time to leave it and enter the transfer.  The overall limit is the larger of VOLLEY_MAX_MS and
     * minShootTimeMs, so a long minimum isn't cut off.
     */
    public Command aimAndShootCommand(long minShootTimeMs) {
        return new SequentialCommandGroup(
                aimAtGoalCommand().withTimeout(aimTimeoutMs()),
                intake.shootAllCommand(minShootTimeMs).withTimeout(Math.max(VOLLEY_MAX_MS, minShootTimeMs)));
    }

    /**
     * Same as aimAndShootCommand(), but fires only the balls already in the transfer: the intake
     * stays off until the volley is done, so nothing new is taken in.  Limited to VOLLEY_MAX_MS.
     */
    public Command aimAndShootTransferOnlyCommand() {
        return new SequentialCommandGroup(
                aimAtGoalCommand().withTimeout(aimTimeoutMs()),
                intake.shootTransferOnlyCommand().withTimeout(VOLLEY_MAX_MS));
    }
}
