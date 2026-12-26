package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.OctoQuadLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.BiobuzzRobot;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * USB Watch (2026-12-26, camera fault hunt): where on the field is the robot when the camera's USB link resets?
 * It resets after an auto, when the robot is moved by hand and nothing is using the camera.
 *
 * Reads the odometry only: no motors, servos or camera, so the robot is safe to push.  Writes the pose to the
 * hub's log 10 times a second (tag ROBOTPOSE); tools/usbwatch.py on the PC, on the hub's Wi-Fi, catches the
 * resets and shows them with the pose at that moment.
 *
 * Run an auto, leave the robot where it stopped, INIT this and wait for the pose (START isn't needed), then push it.
 * The pose carries on from where the robot really stopped (BiobuzzRobot.refreshSavedPose()).
 */
@Utility(name = "USB Watch", description = "Test")
public class UsbWatchOpMode extends OpMode {

    private static final long LOG_PERIOD_MS = 100;

    private OctoQuadLocalizer localizer;
    private boolean fromLastRun;
    private long lastLogMs = 0;

    @Override
    public void init() {
        BiobuzzRobot.refreshSavedPose(hardwareMap);   // before the reset below
        localizer = new OctoQuadLocalizer(hardwareMap, Constants.localizerConfig());   // resets it and calibrates the IMU
        Constants.setOctoQuadBusSpeed(localizer.octoQuad, Constants.OCTOQUAD_I2C_FAST);
        Pose saved = BiobuzzRobot.getSavedPose();
        fromLastRun = saved != null;
        if (fromLastRun) {
            localizer.setPose(saved);
            Constants.octoQuadHasFieldPose = true;   // so teleop can start from where it was pushed to
        }
    }

    @Override public void init_loop() { watch(); }

    @Override public void loop() { watch(); }

    private void watch() {
        localizer.update();
        Pose p = localizer.state().pose();
        double heading = Math.toDegrees(p.heading());
        long now = System.currentTimeMillis();
        if (now - lastLogMs >= LOG_PERIOD_MS) {
            lastLogMs = now;
            RobotLog.ii("ROBOTPOSE", "%.1f %.1f %.0f %s", p.x(), p.y(), heading, fromLastRun ? "field" : "unknown_start");
        }
        telemetry.addLine("Push the robot by hand (nothing is powered). PC: python tools/usbwatch.py");
        telemetry.addData("Pose", "x %5.1f  y %5.1f  hdg %4.0f", p.x(), p.y(), heading);
        if (fromLastRun) telemetry.addData("Start", BiobuzzRobot.savedPoseStatus);
        else telemetry.addLine("NO SAVED POSE: started at 0, 0. Run an auto first.");
        telemetry.update();
    }
}
