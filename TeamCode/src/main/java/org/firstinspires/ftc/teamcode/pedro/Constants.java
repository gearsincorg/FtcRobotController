package org.firstinspires.ftc.teamcode.pedro;

import static org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion.hardwareMap;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.algorithm.ForesightConfig;
import com.pedropathing.config.Configuration;
import com.pedropathing.controllers.Controller;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Matrix;
import com.pedropathing.math.Vector2D;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.pedropathing.revhub.drivetrains.MecanumConfig;
import com.pedropathing.revhub.localizers.OctoQuadConfig;
import com.pedropathing.revhub.localizers.OctoQuadLocalizer;
import com.qualcomm.ftccommon.configuration.RobotConfigFileManager;
import com.qualcomm.hardware.digitalchickenlabs.OctoQuad;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

/**
 * Pedro constants for both drive chassis.
 *
 * The chassis is chosen from the name of the active robot configuration (res/xml/prototype.xml
 * or res/xml/production.xml), so the same build runs on either robot.  Anything that depends on
 * drive geometry or gearing (motor and pod directions, pod offsets, heading scalar, Foresight
 * tuning) has one copy per chassis; motor names and OctoQuad ports are shared.
 */
public class Constants {

    // #########################################################################
    // ##  FEATURE SWITCHES - true / false settings to change in a hurry
    // ##  Search the project for "FEATURE SWITCHES" to find them all.
    // ##  Re-deploy after changing one.  "Match" = the setting for a match.
    // #########################################################################

    // ---- OCTOQUAD_I2C_FAST ---------------------------- Match: false (as now)
    //  true  : leave the OctoQuad I2C bus at the 400 kHz (fast) speed its
    //          driver sets.
    //  false : put it back to 100 kHz (standard) after the localizer is
    //          created.  Used to find out whether bus speed causes the OctoQuad
    //          CRC errors (2026-11-29); applies to followers from create() and
    //          the OctoQuad Bus Test.
    public static final boolean OCTOQUAD_I2C_FAST = true;

    // #########################################################################
    // ##  END OF FEATURE SWITCHES
    // #########################################################################

    public enum Chassis { PROTOTYPE, PRODUCTION }

    public static Follower create(HardwareMap h) {
        return create(h, ForesightConfig.Constraint.NONE);
    }

    /**
     * Same, with path following capped at maxPathSpeed (inches/sec).  Only this follower is affected.
     * Sets Foresight's maxVelocityConstraint (in/s).  Not Foresight's own maxPathSpeed: that one is
     * a fraction (0-1) of the robot's top speed, so a value like 20 would cap nothing.
     */
    public static Follower create(HardwareMap h, double maxPathSpeed) {
        ForesightConfig foresight = foresightConfig();
        foresight.maxVelocityConstraint.set(maxPathSpeed);
        // GoToCommand's pulsed braking switches this; an opmode stopped in mid-pulse must not leave it off
        drivetrainConfig().manualBrakeMode.set(true);
        OctoQuadLocalizer localizer = new OctoQuadLocalizer(h, localizerConfig());
        setOctoQuadBusSpeed(localizer.octoQuad, OCTOQUAD_I2C_FAST);
        return new Follower(
            localizer,
            new Mecanum(h, drivetrainConfig()),
            new Foresight(foresight)
        );
    }

    /** Last result of setOctoQuadBusSpeed, for telemetry. */
    public static String octoQuadBusSpeedStatus = "not set";

    /**
     * Sets the I2C bus speed of the OctoQuad's hub I2C channel.  The driver's I2C client is protected, so
     * this finds it and the (Lynx) setBusSpeed method by reflection; it never throws, and the result is
     * in octoQuadBusSpeedStatus.
     */
    public static void setOctoQuadBusSpeed(OctoQuad octoQuad, boolean fast) {
        try {
            for (Class<?> c = octoQuad.getClass(); c != null && c != Object.class; c = c.getSuperclass()) {
                for (java.lang.reflect.Field f : c.getDeclaredFields()) {
                    f.setAccessible(true);
                    Object client = f.get(octoQuad);
                    if (client == null) continue;
                    for (java.lang.reflect.Method m : client.getClass().getMethods()) {
                        if (!m.getName().equals("setBusSpeed") || m.getParameterTypes().length != 1) continue;
                        Class<?> speedType = m.getParameterTypes()[0];
                        if (!speedType.isEnum()) continue;
                        for (Object speed : speedType.getEnumConstants()) {
                            if (speed.toString().contains(fast ? "FAST" : "STANDARD")) {
                                m.invoke(client, speed);
                                octoQuadBusSpeedStatus = "set " + speed;
                                return;
                            }
                        }
                    }
                }
            }
            octoQuadBusSpeedStatus = "FAILED: no setBusSpeed found";
        } catch (Exception e) {
            octoQuadBusSpeedStatus = "FAILED: " + e;
        }
    }

    /** Which chassis we're on, from the active robot configuration name. */
    public static Chassis chassis() {
        String name = new RobotConfigFileManager().getActiveConfig().getName();
        if (name.equalsIgnoreCase("prototype"))  return Chassis.PROTOTYPE;
        if (name.equalsIgnoreCase("production")) return Chassis.PRODUCTION;
        throw new IllegalStateException("Active robot configuration is \"" + name
                + "\". Select \"prototype\" or \"production\" so the right drive constants are used.");
    }

    public static MecanumConfig drivetrainConfig() {
        return chassis() == Chassis.PRODUCTION ? PRODUCTION_DRIVETRAIN : PROTOTYPE_DRIVETRAIN;
    }

    /**
     * True while the OctoQuad's own pose is a real field pose: set by whoever gives it one
     * (BiobuzzRobot.setStartPose()), cleared by localizerConfig().  See BiobuzzRobot.refreshSavedPose().
     */
    public static boolean octoQuadHasFieldPose = false;

    /** For building an OctoQuadLocalizer, whose constructor resets the OctoQuad to (0, 0, 0). */
    public static OctoQuadConfig localizerConfig() {
        octoQuadHasFieldPose = false;
        return chassis() == Chassis.PRODUCTION ? PRODUCTION_LOCALIZER : PROTOTYPE_LOCALIZER;
    }

    /** A new config each call, so a speed cap set on one follower doesn't leak into the next opmode. */
    public static ForesightConfig foresightConfig() {
        return new ForesightConfig(chassis() == Chassis.PRODUCTION ? PRODUCTION_FORESIGHT : PROTOTYPE_FORESIGHT);
    }

    // == Shared ================================================================

    /** Drive motor settings that are the same on both chassis (directions differ by gearing). */
    private static void sharedDrivetrain(MecanumConfig c) {
        c.frontLeftName.set("front_left_drive");
        c.frontRightName.set("front_right_drive");
        c.backLeftName.set("back_left_drive");
        c.backRightName.set("back_right_drive");
        c.manualBrakeMode.set(true);
    }

    /** OctoQuad settings that are the same on both chassis. */
    private static void sharedLocalizer(OctoQuadConfig c) {
        c.name.set("octoquad");
        c.xPodPort.set(0);
        c.yPodPort.set(1);
        c.globalDistanceUnit.set(DistanceUnit.INCH);
        c.offsetUnits.set(DistanceUnit.INCH);
        c.ticksPerUnit.set(505.316944406);
        c.i2cRecoveryMode.set(OctoQuad.I2cRecoveryMode.MODE_1_PERIPH_RST_ON_FRAME_ERR);
    }

    // End integral: extra push for the last few inches, added to each chassis' secondary
    // translational controllers (the ones used under 2.5 in of error).  Each loop, while the
    // error is under `zone` inches: integral = integral * decay + error * dt, clamped to +-max.
    // Output is gain * integral, so it adds at most gain * max power.
    //   gain   power per inch-second; lower it if the robot overshoots or wobbles at the end.
    //   zone   only builds up within this many inches.  Keep it under the 2.5 in switch: above
    //          that the primary runs and this controller isn't called at all.
    //   decay  fraction kept each LOOP (not per second), so it depends on the loop rate.
    //          At ~50 Hz, 0.98 acts like an extra proportional gain of about `gain`.
    //   max    cap on the integral (inch-seconds).
    // Never cleared mid-path.  Between `zone` and 2.5 in it is held and still adds
    // gain * integral; above 2.5 in it is unused but keeps its value for when the error comes
    // back under 2.5 in.  Pedro clears it only when a new path starts (Follower.follow).

    /** A new integral controller each call: each one keeps its own running total. */
    private static Controller endIntegral(double gain, double zone, double decay, double max) {
        return Controller.integral(() -> gain, () -> zone, () -> decay, () -> max);
    }

    // ==========================================================================
    // == PROTOTYPE === PROTOTYPE === PROTOTYPE =================================
    // ==========================================================================

    private static final double PROTOTYPE_END_I_GAIN  = 0.3;
    private static final double PROTOTYPE_END_I_ZONE  = 2.0;    // inches
    private static final double PROTOTYPE_END_I_DECAY = 0.98;   // per loop
    private static final double PROTOTYPE_END_I_MAX   = 0.5;    // inch-seconds (cap: 0.15 power)

    private static Controller prototypeEndIntegral() {
        return endIntegral(PROTOTYPE_END_I_GAIN, PROTOTYPE_END_I_ZONE, PROTOTYPE_END_I_DECAY, PROTOTYPE_END_I_MAX);
    }

    // Prototype gearing: left side reversed.
    private static final MecanumConfig PROTOTYPE_DRIVETRAIN = new MecanumConfig(c -> {
        sharedDrivetrain(c);
        c.frontLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backLeftDirection.set(DcMotorSimple.Direction.REVERSE);
        c.frontRightDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backRightDirection.set(DcMotorSimple.Direction.FORWARD);
    });

    private static final OctoQuadConfig PROTOTYPE_LOCALIZER = new OctoQuadConfig(c -> {
        sharedLocalizer(c);
        c.xPodDirection.set(OctoQuad.EncoderDirection.FORWARD);
        c.yPodDirection.set(OctoQuad.EncoderDirection.REVERSE);
        c.xPodOffset.set(0.2362204724409449);
        c.yPodOffset.set(-1.5748031496062993);
        c.headingScalar.set(1.009115985239217);
    });

    private static final Configuration<ForesightConfig> PROTOTYPE_FORESIGHT = (
        c -> {
            Controller primaryTranslationalForward = Controller.proportional(0.18257094263290366);
            Controller secondaryTranslationalForward = Controller.proportional(0.06745508491742425)
                    .plus(prototypeEndIntegral());
            Controller primaryTranslationalLateral = Controller.proportional(0.2716341796782243);
            Controller secondaryTranslationalLateral = Controller.proportional(0.10036157119214668)
                    .plus(prototypeEndIntegral());

            c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

            c.coast.set(Controller.proportionalFeedforward(0.016096688576042517));
            c.brake.set(Controller.proportionalFeedforward(0.01368218528963614));

            c.headingFeedback.set(Controller.proportional(2.5926570763148415));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.03214582249785932, 0.009670479088120737));

            c.linearBrakeCoefficients.set(Matrix.diag(0.0361039729948627, 0.025073372963681693));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.0022049326116299955, 0.002346840747657526));

            c.maxAchievableForwardVelocity.set(62.95392399917404);
            c.maxAchievableStrafeVelocity.set(34.43322584962535);
            c.naturalForwardDeceleration.set(33.75201289593079);
            c.naturalStrafeDeceleration.set(47.4271060723835);

            // End of path: hold with full translational gain (default 0.45 was too weak to move the
            // last couple of inches), and give it up to 500 ms (default 100) to settle before the
            // path command finishes and the next one starts.
            c.holdPointTranslationalScaling.set(1.0);
            c.timeoutConstraint.set(500.0);
        }
    );

    // ==========================================================================
    // == PRODUCTION === PRODUCTION === PRODUCTION ==============================
    // ==========================================================================

    // Starts as a copy of the prototype's values; tune separately.
    private static final double PRODUCTION_END_I_GAIN  = 0.3;
    private static final double PRODUCTION_END_I_ZONE  = 2.0;    // inches
    private static final double PRODUCTION_END_I_DECAY = 0.98;   // per loop
    private static final double PRODUCTION_END_I_MAX   = 0.5;    // inch-seconds (cap: 0.15 power)

    // Heading damping: the tuned headingBrakeCoefficients (how far the heading coasts while braking)
    // are multiplied by this.  Foresight aims the heading from where it predicts the robot would stop,
    // so a bigger prediction eases off sooner = more damping.  Used by paths AND manual driving
    // (BiobuzzRobot.turnForError), so both stay the same.  1.0 = as tuned (a hard bump in teleop
    // still rang 4-5 times).  Raise in small steps until a bump settles cleanly; too high and turns
    // stop short or creep in.  If the tuner is re-run, paste its numbers and keep this multiplier.
    private static final double PRODUCTION_HEADING_BRAKE_SCALE = 1.0;    // 1.25 no visible change; 2.0 worse (never settles after a move)

    // Back at 1.0 (as tuned): scaling can't give a gentle, smooth stop, so GoToCommand ramps the speed down.
    // The tuned stopping-distance model (linear and quadratic brake coefficients, forward
    // and strafe) is multiplied by this, so Foresight starts braking earlier.  Brake test 2026-12-07:
    //   1.0  one smooth stop, peak 190-260 in/s^2, tipped forward a little from 65 in/s
    //   1.5  no significant tip, but bumpy (Foresight switches between driving and braking), peak 160-250
    //   1.25 still had big tips
    //   2.0  bad chatter (3-4 bumps a stop), peak 150-235; most accurate resting spots
    // Used by path braking and by holding a point.  If the tuner is re-run, paste its
    // numbers and keep this multiplier.  (Don't use maxDecelerationConstraint instead: see ForesightConfig.md.)
    private static final double PRODUCTION_BRAKE_SCALE = 1.0;

    private static Controller productionEndIntegral() {
        return endIntegral(PRODUCTION_END_I_GAIN, PRODUCTION_END_I_ZONE, PRODUCTION_END_I_DECAY, PRODUCTION_END_I_MAX);
    }

    // Production gearing: right side reversed.
    private static final MecanumConfig PRODUCTION_DRIVETRAIN = new MecanumConfig(c -> {
        sharedDrivetrain(c);
        c.frontLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.backLeftDirection.set(DcMotorSimple.Direction.FORWARD);
        c.frontRightDirection.set(DcMotorSimple.Direction.REVERSE);
        c.backRightDirection.set(DcMotorSimple.Direction.REVERSE);
    });

    private static final OctoQuadConfig PRODUCTION_LOCALIZER = new OctoQuadConfig(c -> {
        sharedLocalizer(c);
        c.headingScalar.set(1.009115985239217);
        c.xPodOffset.set(4.5);
        c.yPodOffset.set(0.125);
        c.xPodDirection.set(OctoQuad.EncoderDirection.REVERSE);
        c.yPodDirection.set(OctoQuad.EncoderDirection.REVERSE);
        c.headingScalar.set(1.0053120122844978);
    });

    private static final Configuration<ForesightConfig> PRODUCTION_FORESIGHT = (

        c -> {
            Controller primaryTranslationalForward = Controller.proportional(0.18691352469551276);
            Controller secondaryTranslationalForward = Controller.proportional(0.06905955295362852);
            Controller primaryTranslationalLateral = Controller.proportional(0.23203000516576647);
            Controller secondaryTranslationalLateral = Controller.proportional(0.08572888695282646);

            c.forwardTranslational.set(Controller.piecewise(secondaryTranslationalForward).put(2.5, primaryTranslationalForward));
            c.strafeTranslational.set(Controller.piecewise(secondaryTranslationalLateral).put(2.5, primaryTranslationalLateral));

            c.coast.set(Controller.proportionalFeedforward(0.011397333661157808));
            c.brake.set(Controller.proportionalFeedforward(0.009687733611984137));

            // Tuner (Oct 31) gave 2.636: heading rang after stopping from straight driving, and more
            // damping made it worse, so back to the hand-set 2.0 used before (tuner then gave 2.43).
            //c.headingFeedback.set(Controller.proportional(2.6358512068828435));
            c.headingFeedback.set(Controller.proportional(2.0));
            c.headingBrakeCoefficients.set(Vector2D.cartesian(0.0718958549469754, 0.004568606568965923)
                    .times(PRODUCTION_HEADING_BRAKE_SCALE));

            c.linearBrakeCoefficients.set(Matrix.diag(0.04701364743842883 * PRODUCTION_BRAKE_SCALE,
                                                      0.046012576619526784 * PRODUCTION_BRAKE_SCALE));
            c.quadraticBrakeCoefficients.set(Matrix.diag(0.0018449888022454728 * PRODUCTION_BRAKE_SCALE,
                                                         0.001645090650035763 * PRODUCTION_BRAKE_SCALE));

            c.maxAchievableForwardVelocity.set(91.6880512082507);
            c.maxAchievableStrafeVelocity.set(73.82039458932334);
            c.naturalForwardDeceleration.set(35.95002227035808);
            c.naturalStrafeDeceleration.set(69.05084600466249);

            // End of path: hold with full translational gain, as the prototype does (default 0.45).
            // Brake test 2026-12-07 at 0.45: stops came to rest about 1 in past the target.
            c.holdPointTranslationalScaling.set(1.0);
        }
    );
}
