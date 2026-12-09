package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.follower.Follower;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

import java.util.List;
import java.util.Locale;

/**
 * Turret Home Cal: measures where the turret's magnet sensor (ShooterSubsystem.TURRET_HOME_NAME)
 * switches on, so the zero can be found again mid-match (ShooterSubsystem.rezeroTurret(), teleop
 * D-pad left).
 *
 * INIT: center the turret by hand (pointing straight backwards), press Cross to zero it there.
 *       The Sensor line shows the sensor live (turn the turret by hand to check it switches).
 * START, then:
 *   Cross    calibrate: THE TURRET MOVES BY ITSELF, out to the sensor's band and back and forth
 *            across its edges (ShooterSubsystem.HOME_CAL_PAIRS times each way), then returns to 0.
 *            Paste the two numbers into TURRET_HOME_EDGE_UP_DEG / _DOWN_DEG in ShooterSubsystem.
 *            They are used for the rest of this run without a redeploy.
 *   Square   test a re-zero with what was measured (or the pasted constants): the "moved" number is
 *            how far off the zero was, so straight after a hand zero it should be near 0.
 *            Turn the turret by hand a few degrees first (D-pad left / right nudge it 10 deg) to see
 *            it put the zero back.
 *   D-pad left / right  move the turret 10 deg (the zero is unchanged).
 *   Circle   stop (cancels a job).
 * Only the turret moves: the flywheel stays off and the drive is not used.
 */
@Utility(name = "Turret Home Cal", description = "Tuning")
public class TurretHomeCalOpMode extends CommandOpMode {

    private ShooterSubsystem shooter;
    private boolean zeroed = false;
    private boolean lastCross, lastSquare, lastCircle, lastLeft, lastRight;
    private boolean wasHoming = false;
    private boolean firstLoop = true;
    private double  holdRad = 0;

    @Override
    public void initialize() {
        CommandScheduler.getInstance().setBulkReading(hardwareMap, LynxModule.BulkCachingMode.MANUAL);
        Follower drive = Constants.create(hardwareMap);   // the shooter reads the pose; never driven here
        shooter = new ShooterSubsystem(this, drive);
        shooter.init();
        register(shooter);
    }

    @Override
    public void initialize_loop() {
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) hub.clearBulkCache();
        if (gamepad1.cross && !lastCross) {
            shooter.homeTurret();
            zeroed = true;
        }
        lastCross = gamepad1.cross;
        telemetry.addLine("Center the turret by hand (straight backwards), then Cross zeroes it.");
        telemetry.addData("Turret", zeroed ? "ZEROED here (Cross again to redo)" : "not zeroed this run");
        telemetry.addData("Sensor", sensorText(shooter.hasHomeSensor() && shooter.readHomeSensorNow()));
        telemetry.addLine("After START: Cross calibrate (THE TURRET MOVES), Square test re-zero, Circle stop");
        telemetry.update();
    }

    @Override
    public void run() {
        super.run();   // shooter periodic(): sensor read, homing, turret loop, its telemetry lines

        if (gamepad1.cross && !lastCross && !shooter.isHoming()) {
            if (!zeroed) {
                telemetry.log().add("Zero the turret by hand first (Cross during INIT).");
            } else {
                shooter.calibrateTurretHome();
            }
        }
        if (gamepad1.square && !lastSquare && !shooter.isHoming()) shooter.rezeroTurret();
        if (gamepad1.circle && !lastCircle) {
            shooter.cancelHoming();
            holdRad = shooter.getactualTurretRad();
            shooter.holdTurretAt(holdRad);
        }
        if (!shooter.isHoming()) {
            if (gamepad1.dpad_left && !lastLeft)   nudge(Math.toRadians(10));
            if (gamepad1.dpad_right && !lastRight) nudge(Math.toRadians(-10));
        }
        lastCross  = gamepad1.cross;
        lastSquare = gamepad1.square;
        lastCircle = gamepad1.circle;
        lastLeft   = gamepad1.dpad_left;
        lastRight  = gamepad1.dpad_right;

        // A job just ended: a calibration goes back to 0, a re-zero holds where it stopped.
        boolean homing = shooter.isHoming();
        if (wasHoming && !homing) {
            holdRad = shooter.getHomeStatus().startsWith("calibrated") ? 0 : shooter.getactualTurretRad();
            shooter.holdTurretAt(holdRad);
        } else if (firstLoop && !homing) {
            holdRad = shooter.getactualTurretRad();   // hold where it is, flywheel off
            shooter.holdTurretAt(holdRad);
        }
        firstLoop = false;
        wasHoming = homing;

        telemetry.addData("Sensor", sensorText(shooter.isHomeSeen()));
        telemetry.addData("Home", shooter.getHomeStatus().isEmpty() ? "-" : shooter.getHomeStatus());
        telemetry.addData("Cal +", samples(shooter.getCalUpDeg()));
        telemetry.addData("Cal -", samples(shooter.getCalDownDeg()));
        telemetry.addData("Paste", ShooterSubsystem.isHomeCalibrated()
                ? String.format(Locale.US, "EDGE_UP_DEG = %.2f;  EDGE_DOWN_DEG = %.2f",
                        ShooterSubsystem.TURRET_HOME_EDGE_UP_DEG, ShooterSubsystem.TURRET_HOME_EDGE_DOWN_DEG)
                : "not calibrated");
        telemetry.addData("Zero moved", "%+.1f deg since the hand zero", ShooterSubsystem.getTurretOffsetDeg());
        telemetry.addLine("Cross calibrate, Square test re-zero, D-pad L/R move 10, Circle stop");
        telemetry.update();
    }

    private void nudge(double rad) {
        holdRad = shooter.getTurretTargetRad() + rad;
        shooter.holdTurretAt(holdRad);
    }

    private String sensorText(boolean seen) {
        if (!shooter.hasHomeSensor()) return "NOT IN CONFIG ('" + ShooterSubsystem.TURRET_HOME_NAME + "')";
        return seen ? "ON (magnet in range)" : "off";
    }

    private static String samples(List<Double> v) {
        if (v.isEmpty()) return "-";
        StringBuilder sb = new StringBuilder();
        for (double x : v) sb.append(String.format(Locale.US, "%.2f  ", x));
        return sb.toString();
    }
}
