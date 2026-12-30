package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

/**
 * Shows the ball count on the gamepad LED and the two RGB indicators: red empty, green full, and for some balls
 * amber on the gamepad but blue on the indicators (orange looked too close to red there).  Used by teleop and
 * Shooter Calibration.  Call update() every loop, after the intake has read its sensors; during init the scheduler
 * doesn't run, so call robot.clearBulkCache() and robot.intake.refreshSensors() first.
 */
public class BallCountLeds {

    private final RgbIndicators   rgb;
    private final Gamepad         gamepad;
    private final IntakeSubsystem intake;
    private int lastState = -1;         // 0 empty, 1 some, 2 full

    public BallCountLeds(HardwareMap hardwareMap, Gamepad gamepad, IntakeSubsystem intake) {
        this.rgb     = new RgbIndicators(hardwareMap);
        this.gamepad = gamepad;
        this.intake  = intake;
    }

    /** Only sends anything when the color changes. */
    public void update() {
        int state = intake.isFull() ? 2 : intake.isEmpty() ? 0 : 1;
        if (state == lastState) return;
        lastState = state;
        if (state == 0) {
            rgb.set(RgbIndicators.RED);
            gamepad.setLedColor(1, 0, 0, Gamepad.LED_DURATION_CONTINUOUS);
        } else if (state == 2) {
            rgb.set(RgbIndicators.GREEN);
            gamepad.setLedColor(0, 1, 0, Gamepad.LED_DURATION_CONTINUOUS);
        } else {
            rgb.set(RgbIndicators.BLUE);
            gamepad.setLedColor(1, 0.5, 0, Gamepad.LED_DURATION_CONTINUOUS);
        }
    }
}
