package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Is there a braking level between coasting and full braking that doesn't tip the robot?  (2026-12-07.  The
 * first version of this test showed motor brake and 2 to 20 % reverse all brake equally hard, about 140-220
 * in/s^2, against 36 floating, and any of them tipped it.)
 *
 * THE ROBOT DRIVES BY ITSELF after START, forward and back along a straight line LINE_IN long.  Place it at
 * one end, facing along the line, with that much clear ahead plus a margin at both ends.  Circle stops it.
 *
 * Each trial: drive at CRUISE_POWER for ACCEL_IN, then stop from that speed with ONE setting at zero power
 * and no steering, so any tip belongs to that setting, then creep to the other end for the next trial (so the
 * trials alternate forward and backward).  Watch which ones tip.  The settings:
 *   trailing brake  only the two wheels at the back OF THE DIRECTION OF TRAVEL in motor brake, the others float
 *   pulsed brake    all four, alternating brake and float every PULSE_S
 *   leading brake   only the two wheels at the front of the direction of travel
 *   all four brake  for comparison
 *
 * The motors are driven through Pedro's own Mecanum and the pose read from its localizer; the Follower itself
 * is never updated, so no controller is involved.  For a pair, the Mecanum first puts all four at zero power
 * floating, then the pair alone is switched to brake directly, and back to float afterwards (Pedro's motor
 * wrapper caches both settings, so they must be left as it set them).  Every loop goes to
 * /sdcard/FIRST/brake_test/brake_&lt;stamp&gt;.csv; on the PC, python tools/brakepower.py pulls and summarises it.
 */
@Utility(name = "Brake Power Test", description = "Test")
public class BrakePowerTestOpMode extends LinearOpMode {

    private static final double LINE_IN      = 96.0;   // the line the robot drives on
    private static final double ACCEL_IN     = 36.0;   // drive this far before the test setting
    private static final double CRUISE_POWER = 0.75;   // about 65 in/s
    private static final double MEASURE_S    = 1.5;    // longest time on the test setting
    private static final double MEASURE_IN   = 46.0;   // longest distance on it
    private static final double END_SPEED    = 12.0;   // the setting has stopped it once below this (in/s)
    private static final double SLOPE_MIN_SPEED = 25.0;   // deceleration is measured down to this (in/s)
    private static final double PULSE_S      = 0.02;   // pulsed brake: this long braking, this long floating

    private enum Setting {
        TRAILING("trailing brake"), PULSED("pulsed brake"), LEADING("leading brake"), ALL("all four brake");
        final String label;
        Setting(String label) { this.label = label; }
    }

    private Follower follower;
    private DcMotorEx[] frontPair, backPair;
    private BufferedWriter out;
    private final ElapsedTime clock = new ElapsedTime();
    private final List<String> results = new ArrayList<>();
    private String abort = null;
    private String trialName = "";
    private int trial, dir;

    // This loop's reading
    private double x, y, headingDeg, speed;

    @Override
    public void runOpMode() {
        telemetry.addLine("Setting up (hold the robot still)...");
        telemetry.update();
        follower = Constants.create(hardwareMap);
        frontPair = new DcMotorEx[] { hardwareMap.get(DcMotorEx.class, "front_left_drive"),
                                      hardwareMap.get(DcMotorEx.class, "front_right_drive") };
        backPair  = new DcMotorEx[] { hardwareMap.get(DcMotorEx.class, "back_left_drive"),
                                      hardwareMap.get(DcMotorEx.class, "back_right_drive") };

        telemetry.addLine("THE ROBOT DRIVES BY ITSELF after START.");
        telemetry.addLine(String.format(Locale.US, "Clear %.0f in ahead, plus a margin at both ends.", LINE_IN));
        telemetry.addLine("Circle (or Stop) stops it.");
        telemetry.update();
        waitForStart();
        if (!opModeIsActive()) return;

        follower.localizer.setPose(new Pose(0, 0, 0));
        open();
        clock.reset();

        for (Setting setting : Setting.values()) {
            for (int half = 0; half < 2 && running(); half++) {
                dir = half == 0 ? 1 : -1;
                trial++;
                runTrial(setting);
            }
        }

        follower.drivetrain.stop(true);
        close();
        while (opModeIsActive()) {
            show(abort == null ? "Done" : "STOPPED: " + abort);
        }
    }

    private void runTrial(Setting setting) {
        trialName = setting.label;
        double volts = volts();
        pause(1.0);

        // 1. up to speed, steering to stay on the line
        double from = x;
        while (running() && Math.abs(x - from) < ACCEL_IN) {
            read();
            steer(dir * CRUISE_POWER);
            log("accel", dir * CRUISE_POWER, volts);
        }

        // 2. stop with the test setting alone: zero power, no steering
        double startSpeed = speed, startX = x, t0 = clock.seconds();
        List<double[]> samples = new ArrayList<>();   // {time, speed}
        DcMotorEx[] pair = null;
        if (setting == Setting.TRAILING) pair = dir > 0 ? backPair : frontPair;
        if (setting == Setting.LEADING)  pair = dir > 0 ? frontPair : backPair;
        if (pair != null) {
            follower.drivetrain.stop(false);   // all four: power 0, float
            for (DcMotorEx m : pair) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
        while (running() && speed > END_SPEED && clock.seconds() - t0 < MEASURE_S
                && Math.abs(x - startX) < MEASURE_IN) {
            if (setting == Setting.ALL) follower.drivetrain.stop(true);
            if (setting == Setting.PULSED) follower.drivetrain.stop((clock.seconds() - t0) % (2 * PULSE_S) < PULSE_S);
            read();
            if (speed >= SLOPE_MIN_SPEED) samples.add(new double[] { clock.seconds() - t0, speed });
            log("test", 0, volts);
        }
        // Back to what Pedro's wrapper believes they are.  Not after an abort: running() has then just put all
        // four in brake through Pedro, and that must stand.
        if (pair != null && abort == null) {
            for (DcMotorEx m : pair) m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        }
        if (!running()) return;
        results.add(String.format(Locale.US, "%-14s %s %2.0f in/s: %3.0f in/s2%s",
                trialName, dir > 0 ? "fwd " : "back", startSpeed, slope(samples),
                speed > END_SPEED ? " (didn't stop)" : ""));

        // 3. only if the setting didn't stop it in the room allowed: motor brake, then a little reverse
        double target = dir > 0 ? LINE_IN : 0;
        while (running() && speed > 15) {
            read();
            if (speed > 30 && (target - x) * dir > 20) {
                follower.drivetrain.stop(true);
                log("down", 0, volts);
            } else {
                follower.drivetrain.drive(new DrivePowers(-dir * 0.08, 0, 0), false);
                log("down", -dir * 0.08, volts);
            }
        }

        // 4. creep to the end of the line, ready for the trial back the other way
        ElapsedTime creep = new ElapsedTime();
        while (running() && Math.abs(target - x) > 1.5 && creep.seconds() < 6) {
            read();
            double error = target - x;
            double power = Math.copySign(Math.min(0.35, 0.12 + 0.012 * Math.abs(error)), error);
            steer(power);
            log("creep", power, volts);
        }
        follower.drivetrain.stop(true);
        show("Running: " + trialName);
    }

    /** Drive forward / back with a little correction back to the line (y = 0, heading 0). */
    private void steer(double forward) {
        double turn = clip(-0.015 * headingDeg, 0.2);
        double strafe = clip(-0.04 * y, 0.2);
        follower.drivetrain.drive(new DrivePowers(forward, strafe, turn), false);
    }

    private static double clip(double v, double limit) {
        return Math.max(-limit, Math.min(limit, v));
    }

    private void read() {
        follower.localizer.update();
        Pose p = follower.localizer.pose();
        Velocity v = follower.localizer.velocity();
        x = p.x();
        y = p.y();
        headingDeg = Math.toDegrees(Math.atan2(Math.sin(p.heading()), Math.cos(p.heading())));
        speed = Math.hypot(v.vx, v.vy);
    }

    /** Keep going?  False once Stop or Circle is pressed or the robot is somewhere it shouldn't be. */
    private boolean running() {
        if (abort != null || !opModeIsActive()) return false;
        if (gamepad1.circle) abort = "Circle";
        else if (x < -10 || x > LINE_IN + 10) abort = String.format(Locale.US, "off the end (x %.0f)", x);
        else if (Math.abs(y) > 12) abort = String.format(Locale.US, "off the line (y %.0f)", y);
        else if (Math.abs(headingDeg) > 30) abort = String.format(Locale.US, "turned %.0f deg", headingDeg);
        if (abort != null) follower.drivetrain.stop(true);
        return abort == null;
    }

    private void pause(double seconds) {
        ElapsedTime t = new ElapsedTime();
        follower.drivetrain.stop(true);
        while (running() && t.seconds() < seconds) {
            read();
            show("Next: " + trialName + (dir > 0 ? " forward" : " backward"));
        }
    }

    /** Deceleration (in/s^2, positive = slowing): least-squares slope of speed, skipping the first 30 ms. */
    private static double slope(List<double[]> samples) {
        double n = 0, st = 0, sv = 0, stt = 0, stv = 0;
        for (double[] s : samples) {
            if (s[0] < 0.03) continue;
            n++;
            st += s[0];
            sv += s[1];
            stt += s[0] * s[0];
            stv += s[0] * s[1];
        }
        double det = n * stt - st * st;
        return n < 3 || det <= 0 ? 0 : -(n * stv - st * sv) / det;
    }

    private double volts() {
        double v = 0;
        for (VoltageSensor s : hardwareMap.voltageSensor) v = Math.max(v, s.getVoltage());
        return v;
    }

    private void show(String status) {
        telemetry.addLine(status);
        for (String r : results) telemetry.addLine(r);
        telemetry.update();
    }

    private void open() {
        try {
            File folder = new File(AppUtil.FIRST_FOLDER, "brake_test");
            if (!folder.isDirectory() && !folder.mkdirs()) throw new IOException("can't create " + folder);
            String stamp = new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(new Date());
            out = new BufferedWriter(new FileWriter(new File(folder, "brake_" + stamp + ".csv")));
            out.write("trial,setting,dir,phase,t_s,power,x,y,heading_deg,speed,volts");
            out.newLine();
        } catch (IOException e) {
            results.add("NO LOG FILE: " + e.getMessage());
            out = null;
        }
    }

    private void log(String phase, double power, double volts) {
        if (out == null) return;
        try {
            out.write(String.format(Locale.US, "%d,%s,%d,%s,%.4f,%.3f,%.2f,%.2f,%.1f,%.1f,%.2f",
                    trial, trialName, dir, phase, clock.seconds(), power, x, y, headingDeg, speed, volts));
            out.newLine();
        } catch (IOException e) {
            out = null;
        }
    }

    private void close() {
        if (out == null) return;
        try {
            out.close();
        } catch (IOException ignored) {
        }
        out = null;
    }
}
