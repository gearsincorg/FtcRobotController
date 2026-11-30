package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.ManualDrive;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.gamepad.GamepadEx;
import com.seattlesolvers.solverslib.gamepad.GamepadKeys;

import org.firstinspires.ftc.teamcode.BiobuzzRobot;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

/**
 * Test for yellow ball tracking while intaking (Webcam 1, shared with AprilTags).
 *
 * The intake collects by itself.  Drive robot-centric with the sticks.
 *   L1     hold to drive forward at 20% speed (BALL_DRIVE_POWER) and turn toward the nearest yellow ball (the one
 *          lowest in the image); the sticks override.  Released = normal driving.
 *   Circle eject (hold), Triangle pass (hold)
 * Telemetry "BALL" shows the ball's side (LEFT / CENTER / RIGHT), its pixel position, how far off
 * center it is (-1 left edge .. +1 right edge) and its size.  The camera stream draws a rectangle
 * around it.  The gamepad LED is yellow while a ball is seen.
 * The color range is BiobuzzRobot.POLLEN_YELLOW.
 */
@Disabled
@Utility(name = "Color Tracking Test", description = "Runs the color tracking sample")
public class ColorTrackingTestOpMode extends CommandOpMode {

    // The turn toward the ball comes from Foresight's heading controller (robot.turnForError) using
    // VisionSubsystem.CAMERA_HFOV_DEG; this only limits it.
    private static final double MAX_BALL_TURN = 0.4;
    private static final double DRIVE_SCALE = 0.7;

    private final BiobuzzRobot robot = new BiobuzzRobot(this);
    private VisionSubsystem vision;
    private Boolean lastLedOn = null;

    @Override
    public void initialize() {
        robot.initialize();
        vision = robot.vision;
        vision.enableBallFinder(true);   // on from init, so the preview shows the ball before START

        GamepadEx driverOp = new GamepadEx(gamepad1);
        driverOp.getGamepadButton(GamepadKeys.Button.CIRCLE)
            .whileHeld(robot.intake.ejectCommand());
        driverOp.getGamepadButton(GamepadKeys.Button.TRIANGLE)
            .whileHeld(robot.intake.passCommand());
    }

    @Override
    public void run() {
        robot.updatePose();
        super.run();
        drive();
        robot.update();
        showLed();

        telemetry.addLine("Hold L1 drive to ball, Circle eject, Triangle pass");
        telemetry.addData("Steering", gamepad1.left_bumper ? "ON" : "off");
        telemetry.update();
    }

    private void drive() {
        double axial   = -gamepad1.left_stick_y  * DRIVE_SCALE;
        double lateral = -gamepad1.left_stick_x  * DRIVE_SCALE;
        double yaw     = -gamepad1.right_stick_x * DRIVE_SCALE;

        // Hold L1 to drive forward and steer to the ball.  The sticks override.
        if (gamepad1.left_bumper) {
            if (axial == 0) axial = robot.vision.getBallForwardError();
            if (yaw == 0)   yaw   = robot.turnForError(vision.getBallHeadingErrorRad(), MAX_BALL_TURN);
        }

        // A heading of 0 makes it robot-centric.
        DrivePowers powers = ManualDrive.fieldCentric(axial, lateral, yaw, 0);
        robot.drive.manual(powers);
    }

    /** LED is yellow while a ball is seen, otherwise off. */
    private void showLed() {
        boolean on = vision.hasBall();
        if (lastLedOn != null && lastLedOn == on) return;
        lastLedOn = on;
        if (on) {
            gamepad1.setLedColor(1, 1, 0, Gamepad.LED_DURATION_CONTINUOUS);
        } else {
            gamepad1.setLedColor(0, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
        }
    }
}
