/* Copyright (c) 2021 FIRST. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without modification,
 * are permitted (subject to the limitations in the disclaimer below) provided that
 * the following conditions are met:
 *
 * Redistributions of source code must retain the above copyright notice, this list
 * of conditions and the following disclaimer.
 *
 * Redistributions in binary form must reproduce the above copyright notice, this
 * list of conditions and the following disclaimer in the documentation and/or
 * other materials provided with the distribution.
 *
 * Neither the name of FIRST nor the names of its contributors may be used to endorse or
 * promote products derived from this software without specific prior written permission.
 *
 * NO EXPRESS OR IMPLIED LICENSES TO ANY PARTY'S PATENT RIGHTS ARE GRANTED BY THIS
 * LICENSE. THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
 * "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE
 * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
 * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
 * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
 * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
 * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
 * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 */

package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.StartEndCommand;
import com.seattlesolvers.solverslib.command.button.Trigger;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.util.LoopProfiler;
import org.firstinspires.ftc.teamcode.util.RgbIndicators;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

@TeleOp(name = "G-FORCE TELEOP", group = "Competition")
public class GFORCE_Teleop extends CommandOpMode {

    // #########################################################################
    // ##  FEATURE SWITCHES - true / false settings to change in a hurry
    // ##  Search the project for "FEATURE SWITCHES" to find them all.
    // ##  Re-deploy after changing one.  "Match" = the setting for a match.
    // #########################################################################

    // ---- BALL_CHASE_ENABLED ------------------------------------ Match: false
    //  true  : hold L1 to chase the nearest yellow ball (the ball finder runs
    //          only while L1 is held).  L1 also toggles the flower, so give the
    //          chase another button first.
    //  false : no ball detection in teleop; L1 only toggles the flower.
    private static final boolean BALL_CHASE_ENABLED   = false;

    // ---- CLUSTER_AIM_ENABLED ----------------------------------- Match: false
    //  true  : holding R2 also turns the robot toward the AprilTag cluster when
    //          it is seen (a fallback for goal aim); the tag finder runs only
    //          while R2 is held.
    //  false : no AprilTag work in teleop.
    private static final boolean CLUSTER_AIM_ENABLED  = false;

    // #########################################################################
    // ##  END OF FEATURE SWITCHES
    // #########################################################################

    // Declare robot Subsystems
    private BiobuzzRobot robot = new BiobuzzRobot(this);
    private final double DRIVE_SCALE_FACTOR = 1.00;  // was 1.0
    private final double STEER_SCALE_FACTOR = 0.9;  // was 0.7

    // Drive ramp (anti-wheelie): the most the drive command (stick units, 0-1) may grow per second.
    // The rate is blended in a straight line from LOW (command near 0) to HIGH (full command), so
    // pulling away is quick and the top of the ramp is gentle: 5 / 2 takes about 0.31 s from rest
    // to full.  Tips near top speed: lower HIGH.  Tips pulling away: lower LOW.  Sluggish without
    // tipping: raise LOW.  Only speeding up and reversing are ramped; slowing down is not.
    private static final double DRIVE_ACCEL_LOW_PER_S  = 10.0;
    private static final double DRIVE_ACCEL_HIGH_PER_S = 2.0;   // 2.0 alone stopped the tipping (sluggish)
    private static final double DRIVE_RAMP_MAX_DT_S = 0.05;   // a slow loop can't skip the ramp

    // Speed cap while shooting (R2 held), to make shooting on the move easier: the left stick's
    // translation is scaled by this (1.0 = no cap, so full stick = this fraction of full speed, and
    // the stick keeps its fine control).  The scale itself changes at DRIVE_ACCEL_HIGH_PER_S (so
    // 1.0 <-> 0.5 takes 0.25 s), both into and out of the cap, and the normal drive ramp still
    // applies on top.  Turning is not capped.
    private static final double SHOOT_SPEED_CAP = 0.5;

    // All turning uses Foresight's heading controller (robot.turnForError / turnToHeading); these
    // only limit the turn power.
    // R2 (fire) and L2 (eject) count as held past this much pull (0..1).
    private static final double TRIGGER_PULL = 0.5;

    private static final double MAX_TARGET_TURN = 0.6;   // point at the target cluster
    private static final double MAX_BALL_TURN   = 0.4;   // chase a ball
    private static final double MAX_AIM_TURN    = 0.6;   // point the shooter at the goal
    private static final double MAX_SNAP_TURN   = 0.6;   // heading lock / face-button heading snap

    // Pedro field direction that "stick forward" means to the driver (away from the driver station).
    private static final double DRIVER_FORWARD = Math.toRadians(0);

    // Touchpad + D-pad up home pose (Pedro coordinates, heading 180 deg). Its own spot, not tied to any auto start.
    public static final Pose HOME_POSE = new Pose(9, 57.75, Math.toRadians(180));

    // class Methods
    private boolean             aimAtGoal = false;
    private boolean             aimingActive = false;   // the aim branch dro ve the turn last loop
    private boolean             headingLocked = false;
    private double              headingSetpoint = 0;
    private boolean             poseAutoReset = false;   // init found no start pose set, so reset it
    private int                 lastLedCount = -1;

    // The two goBILDA RGB indicators show the ball count: red empty, blue some balls, green full (the gamepad LED
    // uses amber for some).
    private RgbIndicators       rgb;


    // == Standard Methods ===================================================
    @Override
    public void initialize() {
        robot.initialize();

        rgb = new RgbIndicators(hardwareMap);

        // AprilTag cluster tracking is off in teleop (auto turns it off at its end; make sure).
        // With CLUSTER_AIM_ENABLED it comes on only while R2 is held.
        robot.vision.enableAprilTags(false);

        // Odometry: the OctoQuad was just reset to (0, 0, 0), so put back the pose auto ended at
        // (saved every loop, see BiobuzzRobot.savedPose); field-centric driving needs the real
        // heading.  If nothing has saved one since the app started, e.g. testing teleop on its own,
        // start from the auto start pose, as if the driver had pressed Touchpad + D-pad up.
        poseAutoReset = !robot.restoreSavedPose();
        if (poseAutoReset) resetHeading();
        else headingSetpoint = robot.drive.pose().heading();

        // The shooter always tracks the goal: the flywheel is kept at the table speed (and the hood
        // at the table angle) for wherever we are, from START to the end.  Fire only when it's at
        // that speed AND it points at the goal: the turret on target (TURRET_ENABLED), or else the
        // chassis (setRequireChassisAim; only checked while the turret is disabled).
        robot.shooter.track();
        robot.shooter.setRequireChassisAim(true);

        setAlliance(robot.config.red);

        // Connect buttons with commands
        bindButtons();
    }

    private boolean lastInitL1 = false;
    private boolean lastInitDpadLeft = false;
    private boolean turretZeroed = false;
    // Touchpad + D-pad left after START: when the turret was last zeroed by hand (for the Home line).
    private final ElapsedTime handZeroTimer = new ElapsedTime();
    private boolean handZeroShown = false;
    private boolean lastInitHomeUp = false;
    private final ElapsedTime homePoseTimer = new ElapsedTime();
    private boolean homePoseShown = false;
    private String homePoseText = "";
    private static final double HAND_ZERO_SHOW_S = 5.0;

    /**
     * During init the scheduler doesn't run, so button bindings don't work yet.  L1 (Flower Intake)
     * is the one control that also works before START: each fresh press toggles the flower here.
     * After START the L1 binding in bindButtons() takes over, from wherever the flower was left.
     * D-pad left (init only, for practice) zeroes the turret where it is: center it by hand first.
     * Only in init, so a stray press can't throw the aim off mid-match.
     */
    @Override
    public void initialize_loop() {
        robot.vision.initLoop();   // manual exposure (periodic() doesn't run before START)

        // The ball count shows on the gamepad LED and the RGB indicators during init too (the scheduler
        // doesn't run, so clear the bulk cache and read the sensors here, as auto's init does).
        robot.clearBulkCache();
        robot.intake.refreshSensors();
        showBallCountLed();

        boolean l1 = gamepad1.left_bumper;   // L1
        if (l1 && !lastInitL1) robot.intake.toggleFlower();
        lastInitL1 = l1;

        boolean dpadLeft = gamepad1.dpad_left;
        if (dpadLeft && !lastInitDpadLeft) {
            robot.shooter.homeTurret();
            turretZeroed = true;
        }
        lastInitDpadLeft = dpadLeft;

        // Touchpad + D-pad up sets the pose to HOME_POSE in init too (the scheduler's triggers don't run
        // before START).  Needed since init restores the last pose instead of always resetting it.
        boolean homeUp = gamepad1.touchpad && gamepad1.dpad_up;
        if (homeUp && !lastInitHomeUp) homePoseByButton();
        lastInitHomeUp = homeUp;

        telemetry.addData("Flower", "%s  (L1 toggles)", robot.intake.getFlower());
        telemetry.addData("Servos", robot.intake.servoStatus());
        telemetry.addData("Turret", turretZeroed ? "ZEROED here  (D-pad left again to redo)"
                                                 : "center by hand, D-pad left zeroes (after START: Touchpad + D-pad down re-zeroes from the sensor)");
        if (homePoseShown && homePoseTimer.seconds() < HAND_ZERO_SHOW_S) telemetry.addData("Home", homePoseText);
        telemetry.addData("Start pose", poseAutoReset
                ? "none saved (no auto run): reset to the auto start"
                : String.format(java.util.Locale.US, "from last run: x %.1f  y %.1f  hdg %.0f  (%s)",
                        robot.drive.pose().x(), robot.drive.pose().y(),
                        Math.toDegrees(robot.drive.pose().heading()), BiobuzzRobot.savedPoseStatus));
        telemetry.update();
    }

    private void showTelemetry() {
        Pose pose = robot.drive.pose();
        Velocity vel = robot.drive.velocity();
        telemetry.addData("Cycle", "%4.1f ms  (avg %4.1f)", cycleMs, cycleAvgMs);
        telemetry.addData("Pose", "x %5.1f  y %5.1f  hdg %5.1f",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Vel", "x %5.1f  y %5.1f  turn %5.2f", vel.vx, vel.vy, vel.omega);
        telemetry.addData("Log", robot.shooterLogStatus());
        String score = robot.scorer.status();   // gamepad 2 shot scoring (L1 miss, R1 hit), once used
        if (score != null) telemetry.addData("Score", score);
        if (handZeroShown && handZeroTimer.seconds() < HAND_ZERO_SHOW_S) {
            telemetry.addData("Home", "turret ZEROED here by hand (Touchpad + D-pad left)");
        }
        if (homePoseShown && homePoseTimer.seconds() < HAND_ZERO_SHOW_S) {
            telemetry.addData("Home", homePoseText);
        }
        // The shooter shows BLOCKED (with why) while R2 is held and it isn't ready; the one case it
        // can't see is being ready with nothing to shoot.
        if (robot.intake.isShooting() && robot.shooter.isReady() && robot.intake.isEmpty()) {
            telemetry.addData("BLOCKED", "no balls (ready, but the sensors see none)");
        }
        telemetry.update();

        showBallCountLed();
    }

    // Loop (cycle) time: the time between run() calls, and a smoothed average.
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
        if (BiobuzzRobot.DRIVE_UPDATE_FIRST) {
            manualDrive();          // the stick goes out as late as before; uses last loop's pose and aim
            robot.updatePose();     // so the turret aims from a pose read just now
            runScheduler();
        } else {
            runScheduler();
            manualDrive();
        }
        robot.update();
        long telStart = System.nanoTime();
        showTelemetry();
        LoopProfiler.set(LoopProfiler.Phase.TELEM, telStart);
    }

    /** End of the run (however it ends): release the camera and its processing threads. */
    @Override
    public void end() {
        robot.finish();   // the loop summary file
        if (robot.vision != null) robot.vision.close();
    }

    /** CommandScheduler.run(), timed for the loop profiler (the subsystems' periodic()s and every command). */
    private void runScheduler() {
        long start = System.nanoTime();
        super.run();
        LoopProfiler.add(LoopProfiler.Phase.SCHED, start);
    }

    // == Additional Methods ===================================================

    public void manualDrive() {
        // Manual driving ===================================
        final double MIN_ROTATE      = 0.1;

        double axial    = -gamepad1.left_stick_y  * DRIVE_SCALE_FACTOR;
        double lateral  = -gamepad1.left_stick_x  * DRIVE_SCALE_FACTOR;
        double yaw      = -gamepad1.right_stick_x * STEER_SCALE_FACTOR;

        double[] ramped = rampDrive(axial, lateral);
        axial   = ramped[0];
        lateral = ramped[1];

        double heading = robot.drive.pose().heading();
        boolean aiming = false;     // set by the aim branch; a new aim resets the heading controller

        if (BALL_CHASE_ENABLED && gamepad1.left_bumper && robot.vision.hasBall()) {
            // Chase the nearest yellow ball (the intake is always collecting).  With the left
            // stick idle, drive straight ahead (robot-forward) at BALL_DRIVE_POWER; pushing it
            // drives field-centric as usual.  Twisting the right stick overrides the turn.
            if (yaw == 0) yaw = robot.turnForError(robot.vision.getBallHeadingErrorRad(), MAX_BALL_TURN);
            headingLocked = false;
            if (axial == 0 && lateral == 0) {
                aimingActive = false;
                robot.drive.manual(ManualDrive.fieldCentric(robot.vision.getBallForwardError(), 0, yaw, 0));
                return;
            }
        } else if (CLUSTER_AIM_ENABLED && fireHeld() && robot.vision.hasTarget()) {
            // Point at the target cluster: use the bearing (+ is CCW) as the heading error.
            yaw = robot.turnForError(robot.vision.getTargetHeadingErrorRad(), MAX_TARGET_TURN);
            headingLocked = false;
        } else if (yaw == 0 && aimAtGoal
                   && (!ShooterSubsystem.TURRET_ENABLED || robot.shooter.getAimError() != 0)) {
            // Point the shooter at the goal (leading it when moving).  Twisting the stick overrides.
            // With the turret enabled the turret aims, and this only turns the chassis while the
            // turret is held at a soft limit (getAimError() is the rest); otherwise the heading
            // lock below keeps the driver's heading.
            // Start each aim with a fresh controller (no memory from earlier turning).
            if (!aimingActive) robot.resetHeadingController();
            yaw = robot.turnForError(robot.shooter.getAimError(), MAX_AIM_TURN);
            aiming = true;
            headingLocked = false;
        } else if (yaw == 0 ) {
            // Lock heading if we aren't trying to turn.
            if (headingLocked) {
                yaw = robot.turnToHeading(headingSetpoint, MAX_SNAP_TURN);
            } else if (Math.abs(robot.drive.velocity().omega) < MIN_ROTATE) {
                headingSetpoint = heading;
                headingLocked = true;
                robot.resetHeadingController();
            }
        } else {
            headingLocked = false;
        }
        aimingActive = aiming;

        // Field centric, relative to the driver's view rather than Pedro's +X axis.
        DrivePowers powers = ManualDrive.fieldCentric(
                axial, lateral, yaw, heading - DRIVER_FORWARD
        );

        // Robot-centric drive
        robot.drive.manual(powers);
    }

     // Drive ramp state: the drive command actually sent last loop (driver frame).
    private double cmdAxial = 0, cmdLateral = 0;
    private double speedScale = 1.0;    // current shooting speed cap scale (1.0 = none)
    private final ElapsedTime rampTimer = new ElapsedTime();

    /**
     * Anti-wheelie: limits how fast the translation command grows, so slamming the stick from rest
     * (or reversing it) can't lift the robot.  Works on the (axial, lateral) vector in the driver's
     * frame, before fieldCentric() rotates it, so diagonals are limited like straight moves and
     * turning doesn't count as accelerating.  Slowing down in the same direction (e.g. letting go
     * of the stick) passes straight through, so stopping is unchanged.  Turning is not ramped.
     *
     * A deliberate teleop-only difference from Pedro (auto doesn't wheelie): if auto ever needs it,
     * the Pedro equivalent is Foresight's maxAccelerationConstraint (in/s^2, see ForesightConfig.md).
     */
    private double[] rampDrive(double axial, double lateral) {
        double dt = Math.min(rampTimer.seconds(), DRIVE_RAMP_MAX_DT_S);
        rampTimer.reset();

        // Speed cap while shooting: move the cap scale toward its target at the drive ramp's rate,
        // then scale the stick by it, so the ramp below sees a smooth command in both directions.
        double capTarget = fireHeld() ? SHOOT_SPEED_CAP : 1.0;
        double capStep = DRIVE_ACCEL_HIGH_PER_S * dt;
        speedScale += Math.max(-capStep, Math.min(capStep, capTarget - speedScale));
        axial   *= speedScale;
        lateral *= speedScale;

        double dot = axial * cmdAxial + lateral * cmdLateral;
        boolean slowing = Math.hypot(axial, lateral) <= Math.hypot(cmdAxial, cmdLateral) && dot >= 0;

        if (slowing) {
            cmdAxial = axial;
            cmdLateral = lateral;
        } else {
            double dA = axial - cmdAxial, dL = lateral - cmdLateral;
            double step = Math.hypot(dA, dL);
            double size = Math.min(1.0, Math.hypot(cmdAxial, cmdLateral));
            double rate = DRIVE_ACCEL_LOW_PER_S + (DRIVE_ACCEL_HIGH_PER_S - DRIVE_ACCEL_LOW_PER_S) * size;
            double maxStep = rate * dt;
            if (step > maxStep) {
                dA *= maxStep / step;
                dL *= maxStep / step;
            }
            cmdAxial += dA;
            cmdLateral += dL;
        }
        return new double[] { cmdAxial, cmdLateral };
    }

    /**
     * Connect button triggers to commands
     */
    public void bindButtons() {
        GamepadEx driverOp = new GamepadEx(gamepad1);

        // Home the pose (location and heading)
        // Home Enable: hold Touchpad, then D-pad up homes the pose (HOME_POSE), D-pad down re-zeroes
        // the turret from its home sensor (it swings by itself to the sensor's edge, ~1-2 s; shooting
        // waits until it is done) and D-pad left zeroes the turret where it is now, no movement and
        // no sensor (center it by hand first: zero = pointing straight backwards; it also stops a
        // sensor re-zero that is running).  While Touchpad is held D-pad up / down don't do their own
        // jobs (Nectar Out / In, below).  During init D-pad left alone does the same hand zero (see
        // initialize_loop()).
        new Trigger(() -> homeEnable() && gamepad1.dpad_up)
            .whenActive(new InstantCommand(() -> homePoseByButton()));
        new Trigger(() -> homeEnable() && gamepad1.dpad_down)
            .whenActive(robot.shooter.rezeroTurretCommand());
        new Trigger(() -> homeEnable() && gamepad1.dpad_left)
            .whenActive(new InstantCommand(() -> zeroTurretByHand()));

        // Select the alliance (vision cluster and shooter target): Share = blue, Options = red.
        // (With CLUSTER_AIM_ENABLED, holding R2 also points at the AprilTag cluster; see below.)
        driverOp.getGamepadButton(GamepadKeys.Button.SHARE)
            .whenPressed(new InstantCommand(() -> setAlliance(false)));
        driverOp.getGamepadButton(GamepadKeys.Button.OPTIONS)
            .whenPressed(new InstantCommand(() -> setAlliance(true)));

        // Face buttons turn to a field heading, laid out like a compass on the pad (Triangle up,
        // Square left, Cross down, Circle right).  Twisting the stick takes over.
        driverOp.getGamepadButton(GamepadKeys.Button.TRIANGLE)
            .whenPressed(new InstantCommand(() -> setHeadingTarget(0)));
        driverOp.getGamepadButton(GamepadKeys.Button.SQUARE)
            .whenPressed(new InstantCommand(() -> setHeadingTarget(90)));
        driverOp.getGamepadButton(GamepadKeys.Button.CROSS)
            .whenPressed(new InstantCommand(() -> setHeadingTarget(180)));
        driverOp.getGamepadButton(GamepadKeys.Button.CIRCLE)
            .whenPressed(new InstantCommand(() -> setHeadingTarget(270)));

        // The intake collects by itself; when full (four balls) it stops (INTAKE_HOLD_POWER).

        // R2: fire while held (pulled past TRIGGER_PULL).  Point-at-goal (the chassis turning to aim;
        // with the turret enabled, only when the turret is at a soft limit) is on exactly while R2 is held:
        // released, the chassis stops aiming and the heading is the driver's again.  No ball is fed
        // until the shooter is ready (at speed and aimed); then it feeds until released.
        // Overrides Pass and eject.  The shooter keeps spinning either way.
        // With CLUSTER_AIM_ENABLED, AprilTags run only while R2 is held (manualDrive points at the
        // cluster when it is seen).
        new Trigger(this::fireHeld)
            .whenActive(new InstantCommand(() -> {
                setAimAtGoal(true);
                if (CLUSTER_AIM_ENABLED) robot.vision.enableAprilTags(true);
            }))
            .whenInactive(new InstantCommand(() -> {
                robot.vision.enableAprilTags(false);
                setAimAtGoal(false);
            }))
            .whileActiveOnce(robot.intake.shootWhileHeldCommand());

        // D-pad down: Nectar In, D-pad up: Nectar Out, while held (not while Touchpad is held: then
        // they are the home buttons, above).  Placeholders: not implemented yet, so they do nothing
        // (see nectarInCommand() / nectarOutCommand()).
        new Trigger(() -> gamepad1.dpad_down && !homeEnable())
            .whileActiveContinuous(nectarInCommand());
        new Trigger(() -> gamepad1.dpad_up && !homeEnable())
            .whileActiveContinuous(nectarOutCommand());

        // L1: Flower Intake: each press toggles the flower servo between UP and DOWN.
        driverOp.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
            .whenPressed(robot.intake.toggleFlowerCommand());

        // L1 also chases a ball when BALL_CHASE_ENABLED (manualDrive); they would share the button,
        // so give ball chase another one before turning it on.  The ball finder runs only while held.
        if (BALL_CHASE_ENABLED) {
            driverOp.getGamepadButton(GamepadKeys.Button.LEFT_BUMPER)
                .whenPressed(new InstantCommand(() -> robot.vision.enableBallFinder(true)))
                .whenReleased(new InstantCommand(() -> robot.vision.enableBallFinder(false)));
        }

        // L2: eject while held (pulled past TRIGGER_PULL): intake out, the transfer holds its balls.
        new Trigger(() -> gamepad1.left_trigger > TRIGGER_PULL)
            .whileActiveOnce(robot.intake.ejectCommand());

        // R1: Pass while held: intake and transfer reversed, every ball goes out the intake.
        driverOp.getGamepadButton(GamepadKeys.Button.RIGHT_BUMPER)
            .whileHeld(robot.intake.passCommand());

        // Driver feedback
        new Trigger(robot.intake::isFull).whenActive(() -> gamepad1.rumble(300));
        new Trigger(robot.intake::isEmpty).whenActive(() -> gamepad1.rumbleBlips(2));
    }

    /** Gamepad LED (amber for some balls) and the two RGB indicators (blue for some) show the ball count: red empty, green full. */
    private void showBallCountLed() {
        int state = robot.intake.isFull() ? 2 : robot.intake.isEmpty() ? 0 : 1;
        if (state == lastLedCount) return;
        lastLedCount = state;
        rgb.set(state == 0 ? RgbIndicators.RED : state == 2 ? RgbIndicators.GREEN : RgbIndicators.BLUE);   // orange looked too close to red
        if (state == 0) {
            gamepad1.setLedColor(1, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
        } else if (state == 2) {
            gamepad1.setLedColor(0, 1, 0, Gamepad.LED_DURATION_CONTINUOUS);
        } else {
            gamepad1.setLedColor(1, 0.5, 0, Gamepad.LED_DURATION_CONTINUOUS);
        }
    }

    public void setAlliance(boolean red) {
        robot.vision.setAlliance(red);
        robot.shooter.setAlliance(red);
    }

    /** R2 pulled far enough to fire. */
    private boolean fireHeld() {
        return gamepad1.right_trigger > TRIGGER_PULL;
    }

    /**
     * Point-at-goal (the chassis turns by shooter.getAimError()) on or off.  Turret disabled: the
     * chassis points the shooter at the goal.  Turret enabled: the turret aims, and the chassis
     * only turns while shooting pushes the turret past a soft limit.  The shooter keeps tracking
     * either way.
     */
    public void setAimAtGoal(boolean on) {
        aimAtGoal = on;
    }

    /** Home Enable: Touchpad held turns D-pad up / down / left into the pose / turret home buttons. */
    private boolean homeEnable() {
        return gamepad1.touchpad;
    }

    /** Nectar In while held.  TODO: not implemented yet (no mechanism or mode); does nothing. */
    private Command nectarInCommand() {
        return new StartEndCommand(() -> {}, () -> {});
    }

    /** Nectar Out while held.  TODO: not implemented yet (no mechanism or mode); does nothing. */
    private Command nectarOutCommand() {
        return new StartEndCommand(() -> {}, () -> {});
    }

    /** Turn to a Pedro field heading (degrees) and hold it until the driver twists the stick. Cancels point-at-goal. */
    public void setHeadingTarget(double degrees) {
        headingSetpoint = Math.toRadians(degrees);
        headingLocked = true;
        robot.resetHeadingController();
        aimAtGoal = false;
    }

    /**
     * Touchpad + D-pad up: set the pose to HOME_POSE (9, 57.75, 180 deg), a fixed home spot separate
     * from every auto routine, so place the robot there before pressing it.
     */
    /**
     * Touchpad + D-pad left: zero the turret where it is now (homeTurret(), as D-pad left does in
     * init).  No sweep and no sensor, so the turret must have been centered by hand.  One rumble
     * blip, and a Home telemetry line for HAND_ZERO_SHOW_S.
     */
    private void zeroTurretByHand() {
        robot.shooter.homeTurret();
        turretZeroed = true;
        handZeroTimer.reset();
        handZeroShown = true;
        gamepad1.rumbleBlips(1);
    }

    /**
     * Touchpad + D-pad up pressed: set the pose to HOME_POSE, with one rumble blip and a Home line for
     * HAND_ZERO_SHOW_S saying what it was and what it reads straight after (2026-12-27, so a press that
     * does nothing can be told from one that fires).
     */
    private void homePoseByButton() {
        Pose before = robot.drive.pose();
        resetHeading();
        Pose after = robot.drive.pose();
        homePoseText = String.format(java.util.Locale.US,
                "pose set to HOME (Touchpad + D-pad up): was x %.1f y %.1f hdg %.0f, reads now x %.1f y %.1f hdg %.0f",
                before.x(), before.y(), Math.toDegrees(before.heading()),
                after.x(), after.y(), Math.toDegrees(after.heading()));
        homePoseTimer.reset();
        homePoseShown = true;
        gamepad1.rumbleBlips(1);
    }

    public void resetHeading () {
        robot.setStartPose(HOME_POSE);
        headingSetpoint = HOME_POSE.heading();
    }
}


