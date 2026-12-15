package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;

/**
 * The two goBILDA RGB indicators (a PWM servo signal each): leftRGB on the Control Hub, rightRGB on the
 * Expansion Hub.  Both always show the same color.  Optional: any that isn't in the robot configuration is
 * skipped, so an older configuration still runs.
 *
 * The color is picked by servo position (goBILDA's table; below about 0.277 the light is off).  If a color
 * looks wrong on the robot, adjust these constants.
 */
public class RgbIndicators {

    public static final double OFF    = 0.0;
    public static final double RED    = 0.30;
    public static final double ORANGE = 0.333;
    public static final double YELLOW = 0.388;
    public static final double GREEN  = 0.5;
    public static final double BLUE   = 0.611;
    public static final double PURPLE = 0.722;   // goBILDA's "violet" (2026-12-15, not yet seen on the robot)
    public static final double WHITE  = 1.0;     // goBILDA's top of the range (2026-12-15, not yet seen on the robot)

    private final Servo left, right;
    private double last = Double.NaN;

    public RgbIndicators(HardwareMap hardwareMap) {
        left  = hardwareMap.tryGet(Servo.class, "leftRGB");
        right = hardwareMap.tryGet(Servo.class, "rightRGB");
    }

    /** Show a color (one of the constants above).  Only talks to the servos when the color changes. */
    public void set(double color) {
        if (color == last) return;
        last = color;
        if (left != null)  left.setPosition(color);
        if (right != null) right.setPosition(color);
    }
}
