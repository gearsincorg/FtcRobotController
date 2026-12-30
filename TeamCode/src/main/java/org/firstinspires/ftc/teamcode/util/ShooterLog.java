package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.algorithm.Foresight;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Arrays;
import java.util.Date;
import java.util.Locale;

/**
 * Per-loop shooter log: one CSV row every robot loop, for the whole opmode run, to
 * /sdcard/FIRST/shooter_log/<OpMode>_<yyyyMMdd-HHmmss>.csv on the hub (the newest MAX_FILES are kept).
 * Pull and plot it on the PC with `python tools/shotlog.py`.
 *
 * Rows are buffered and flushed every FLUSH_EVERY_ROWS (about half a second), so logging doesn't
 * slow the loop; the last half second may be lost when the opmode stops.  Any file error stops the
 * log (see getStatus()) but never the robot.
 *
 * Two sizes (BiobuzzRobot.SHOOTER_LOG, FEATURE SWITCHES): TINY_LOG writes only what is needed to look at the
 * flywheel speed against the shooting state, the gate and boost (the first group of columns below);
 * FULL_LOG adds the turret, odometry and timing columns (from tur_target on).  tools/shotlog.py reads
 * either.
 *
 * Columns (RPM = flywheel RPM; booleans 0/1):
 *   t_s, dt_ms        time since the first row, and since the previous row
 *   shooter_mode      IDLE / MANUAL / TRACKING
 *   target_rpm        speed wanted (shot table)
 *   command_rpm       speed asked of the motor this loop (target, or the spin-up ramp)
 *   actual_rpm        speed read this loop (the command while SHOOTER_SIMULATED)
 *   rpm_err           actual - target
 *   ramping, boosting spin-up ramp / full-power recovery (boost) active this loop
 *   at_speed, ready   isAtSpeed(), isReady()
 *   blocked           why not ready (blockedReason(), commas made ';'), empty when ready
 *   intake_mode       INTAKING / FULL / EJECTING / PASS / SPINUP / SHOOTING / CLEARING
 *   gate_pos          gate servo position commanded;  gate_open: it is the open position
 *   balls             ball count;  shoot_held: fire held
 *   dist_in, hood_horiz_deg, aim_err_deg   distance to the aim point, hood target (degrees from horizontal; logs
 *                     from before 2026-12-30 have hood_deg, degrees from vertical), chassis aim error
 *   volts             battery, as the shooter's speed loop uses it (read every 0.25 s; not in the bulk read)
 *   power, ff_power, i_power   flywheel motor power sent, and its feedforward and integral parts
 *   wheel_mm          flywheel diameter: wheel speed (m/s) = pi x wheel_mm x RPM / 60000
 *   tur_target, tur_actual, tur_want   turret degrees from its zero (want: before the soft limits)
 *   tur_power, tur_p .. tur_ff         turret power sent, and its P, I, D, Ks and Kv parts
 *   tur_rate_trans, tur_rate_rot       rad/s the target moves from driving past the goal / chassis turning
 *   tur_flip          a 360 flip is under way
 *   x, y, heading_deg, vx, vy, omega   odometry read at the END of this loop: this row's turret target
 *                     was worked out from the previous row's
 *   pose_age_ms       from just before the pose read (last loop's update()) to the turret power it led to
 *   pose_update_ms    how long this row's update() took (pose read, then the drive motor writes)
 *   log_ms            how long writing the PREVIOUS row took (the text, plus a flush every FLUSH_EVERY_ROWS)
 *   sched_ms          the whole CommandScheduler.run() this loop: the subsystem periodic()s below, the hub bulk
 *                     read and every command (LoopProfiler)
 *   drive_ms, shooter_ms, intake_ms, vision_ms   Follower.update() (pose read and motor writes) and each
 *                     subsystem's periodic(), part of sched_ms (drive is not)
 *   sh_read_ms, sh_out_ms, in_read_ms, in_out_ms   inside shooter_ms / intake_ms: the shooter's first hardware
 *                     reads (they trigger the hub bulk read), its motor and servo writes; the intake's sensor
 *                     reads and its motor and servo writes
 *   tel_ms            the PREVIOUS loop's telemetry update (it runs after the row)
 *                     what dt_ms does not account for (dt - sched - drive - tel - log) is outside our code
 *   cpu_c, cpu_mhz, gc_n, gc_ms, cam_fps   hub temperature, CPU clock, garbage collections and their total
 *                     ms so far, camera frames per second; read once a second on a background thread
 *                     (HubHealth), so they repeat; -1 = couldn't be read
 *   intake_power      intake motor power commanded (+ = in)
 *   intake_tps        intake motor encoder speed, ticks/s (+ = in; its encoder cable must be plugged in)
 *   intake_amps       intake motor current, amps (IntakeSubsystem.READ_INTAKE_CURRENT; -1 = not read)
 *   transfer_power, transfer_tps   the same for the transfer (a fraction of top speed: it runs on its encoder)
 *                     (these five are in both TINY_LOG and FULL_LOG, after cam_fps; added 2026-12-09 to see nectar jams)
 *   slots_raw         the raw (undebounced) ball sensors, slot1 first, e.g. 1110 (2026-12-27; the balls column is debounced)
 *   auto_eject        1 while the intake's auto eject (stalled intake) runs (IntakeSubsystem.AUTO_EJECT; 2026-12-09)
 *   hive_tilt_deg     vision.getTiltAngleDeg() (90 = no cluster)
 *   hive_up           isHiveUp(): tilt below the threshold (0 with no cluster)
 *   hive_seen         hasTarget(): the alliance cluster is seen (with its hold window)
 *   hive_check        result of the latest plan checkHive: 1 up, 0 tipped or not seen, -1 none yet
 *   hive_checks       how many checkHive blocks have run
 *   drive_limit       Foresight's speed limit now, in/s (GoToCommand's slow-down ramp); -1 = no limit
 *   drive_target      Foresight's target speed from its last path update, in/s (negative: braking back)
 *   drive_braking     1 while Foresight is in its braking phase (both keep their last value while holding)
 *   hive_side         the side of the hive the tilt is read from: AUDIENCE, SCORING, empty = not seen
 *   hive_roll         that cluster's roll, deg (near 0 on the robot's side, 90 and more is rejected; 0 = not seen)
 *   hive_mirrored     1 while the latest frame gave the mirrored pose, which is ignored (the tilt is the held one)
 */
public class ShooterLog {

    /** OFF: no log.  TINY_LOG: flywheel, state, gate, boost.  FULL_LOG: also turret, odometry and timing. */
    public enum Mode { OFF, TINY_LOG, FULL_LOG }

    public static final String FOLDER = "shooter_log";
    private static final int    MAX_FILES        = 10;
    private static final int    FLUSH_EVERY_ROWS = 25;

    private static final String HEADER_TINY = "t_s,dt_ms,shooter_mode,target_rpm,command_rpm,actual_rpm,rpm_err,"
            + "ramping,boosting,at_speed,ready,blocked,intake_mode,gate_pos,gate_open,balls,shoot_held,"
            + "dist_in,hood_horiz_deg,aim_err_deg,volts,power,ff_power,i_power,"
            + "sched_ms,drive_ms,shooter_ms,intake_ms,vision_ms,tel_ms,sh_read_ms,sh_out_ms,in_read_ms,in_out_ms,cpu_c,cpu_mhz,gc_n,gc_ms,cam_fps,"
            + "intake_power,intake_tps,intake_amps,transfer_power,transfer_tps,auto_eject,slots_raw,wheel_mm";
    private static final String HEADER_FULL = HEADER_TINY + ","
            + "tur_target,tur_actual,tur_want,tur_power,tur_p,tur_i,tur_d,tur_ks,tur_ff,"
            + "tur_rate_trans,tur_rate_rot,tur_flip,x,y,heading_deg,vx,vy,omega,pose_age_ms,pose_update_ms,log_ms,"
            + "hive_tilt_deg,hive_up,hive_seen,hive_check,hive_checks,"
            + "drive_limit,drive_target,drive_braking,"
            + "hive_side,hive_roll,hive_mirrored";

    private final OpMode opMode;
    private final Mode   mode;
    private BufferedWriter out;
    private double lastRowMs = 0;
    private String fileName = "";
    private String status   = "not started";
    private int    rows     = 0;

    private final HubHealth   health;
    private final ElapsedTime clock      = new ElapsedTime();
    private double            lastT      = -1;

    public ShooterLog(OpMode opMode, Mode mode, HubHealth health) {
        this.opMode = opMode;
        this.mode = mode;
        this.health = health;
    }

    /** Open a new log file for this opmode run (call once, during init). */
    public void start(String opModeName) {
        try {
            File dir = new File(AppUtil.FIRST_FOLDER, FOLDER);
            if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("can't create " + dir);
            fileName = opModeName + "_" + new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(new Date()) + ".csv";
            out = new BufferedWriter(new FileWriter(new File(dir, fileName)));
            out.write(mode == Mode.FULL_LOG ? HEADER_FULL : HEADER_TINY);
            out.newLine();
            pruneOldFiles(dir);
            status = "ok";
        } catch (IOException e) {
            fail(e);
        }
    }

    /** Write this loop's row (call once per loop, after the subsystems have run). */
    public void row(ShooterSubsystem shooter, IntakeSubsystem intake, Follower drive, VisionSubsystem vision) {
        if (out == null) return;
        long rowStart = System.nanoTime();
        if (lastT < 0) clock.reset();               // t = 0 at the first row (START)
        double t  = clock.seconds();
        double dt = lastT < 0 ? 0 : (t - lastT) * 1000.0;
        lastT = t;

        String blocked = shooter.blockedReason();
        blocked = blocked == null ? "" : blocked.replace(',', ';');
        double actual = shooter.getActualRPM();
        String line = String.format(Locale.US,
                "%.3f,%.1f,%s,%.0f,%.0f,%.0f,%.0f,%d,%d,%d,%d,%s,%s,%.3f,%d,%d,%d,%.1f,%.1f,%.1f,%.2f,%.3f,%.3f,%.3f",
                t, dt, shooter.getMode(), shooter.getTargetRPM(), shooter.getCommandRPM(), actual,
                actual - shooter.getTargetRPM(),
                b(shooter.isRamping()), b(shooter.isBoosting()), b(shooter.isAtSpeed()), b(shooter.isReady()),
                blocked, intake.getMode(), intake.getGatePosition(), b(intake.isGateOpen()),
                intake.ballCount(), b(intake.isShooting()),
                shooter.getDistance(), shooter.getTargetHoodDeg(), Math.toDegrees(shooter.getAimError()),
                shooter.getBatteryVolts(), shooter.getFlywheelPower(),
                shooter.getFeedforwardPower(), shooter.getIntegralPower());
        line += String.format(Locale.US, ",%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.0f,%.0f,%.0f,%.1f",
                LoopProfiler.get(LoopProfiler.Phase.SCHED), LoopProfiler.get(LoopProfiler.Phase.DRIVE),
                LoopProfiler.get(LoopProfiler.Phase.SHOOTER), LoopProfiler.get(LoopProfiler.Phase.INTAKE),
                LoopProfiler.get(LoopProfiler.Phase.VISION), LoopProfiler.get(LoopProfiler.Phase.TELEM),
                LoopProfiler.get(LoopProfiler.Phase.SH_READ), LoopProfiler.get(LoopProfiler.Phase.SH_OUT),
                LoopProfiler.get(LoopProfiler.Phase.IN_READ), LoopProfiler.get(LoopProfiler.Phase.IN_OUT),
                health.cpuC(), health.cpuMhz(), health.gcCount(), health.gcMs(), health.camFps());
        line += String.format(Locale.US, ",%.2f,%.0f,%.2f,%.2f,%.0f,%d,%s,%.0f",
                intake.getIntakePower(), intake.getIntakeTps(), intake.getIntakeAmps(),
                intake.getTransferPower(), intake.getTransferTps(), b(intake.isAutoEjecting()), intake.rawPattern(),
                ShooterSubsystem.FLYWHEEL_DIAMETER_MM);
        if (mode == Mode.FULL_LOG) line += fullColumns(shooter, drive, vision);
        try {
            out.write(line);
            out.newLine();
            if (++rows % FLUSH_EVERY_ROWS == 0) out.flush();
        } catch (IOException e) {
            fail(e);
        }
        lastRowMs = (System.nanoTime() - rowStart) / 1e6;
    }

    /** The FULL_LOG columns: turret, odometry (read at the end of this loop) and timing. */
    private String fullColumns(ShooterSubsystem shooter, Follower drive, VisionSubsystem vision) {
        Pose pose = drive.pose();
        Velocity vel = drive.velocity();
        Foresight foresight = (Foresight) drive.algorithm();
        double limit = foresight.config.maxVelocityConstraint.get();
        return String.format(Locale.US,
                ",%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%.2f,%.2f,%.2f,%.1f,%.1f,%.3f,%.2f,%.2f,%.2f,%.1f,%d,%d,%d,%d,%.1f,%.1f,%d,%s,%.1f,%d",
                Math.toDegrees(shooter.getTurretTargetRad()), Math.toDegrees(shooter.getactualTurretRad()),
                Math.toDegrees(shooter.getTurretWantRad()), shooter.getTurretPower(),
                shooter.getTurretPTerm(), shooter.getTurretITerm(), shooter.getTurretDTerm(),
                shooter.getTurretKsTerm(), shooter.getTurretFfTerm(),
                shooter.getTurretTransRate(), shooter.getTurretRotRate(), b(shooter.isTurretFlipping()),
                pose.x(), pose.y(), Math.toDegrees(pose.heading()), vel.vx, vel.vy, vel.omega,
                shooter.getPoseAgeMs(), shooter.getPoseUpdateMs(), lastRowMs,
                vision.getTiltAngleDeg(), b(vision.isHiveUp()), b(vision.hasTarget()),
                vision.getLastHiveCheck(), vision.getHiveCheckCount(),
                Double.isInfinite(limit) ? -1.0 : limit, foresight.targetVelocity(), b(foresight.isBraking()),
                vision.getHiveSide(), vision.getHiveRollDeg(), b(vision.isPoseMirrored()));
    }

    /** "shooter_log/<file> (n rows)", or why it isn't logging. */
    public String getStatus() {
        return "ok".equals(status) ? FOLDER + "/" + fileName + " (" + rows + " rows)" : status;
    }

    private static int b(boolean v) {
        return v ? 1 : 0;
    }

    private void fail(IOException e) {
        status = "LOG FAILED: " + e.getMessage();
        try {
            if (out != null) out.close();
        } catch (IOException ignored) {
        }
        out = null;
    }

    /** Keep only the newest MAX_FILES logs (the timestamped names sort oldest first per opmode, so sort by time). */
    private static void pruneOldFiles(File dir) {
        File[] files = dir.listFiles((d, name) -> name.endsWith(".csv"));
        if (files == null || files.length <= MAX_FILES) return;
        Arrays.sort(files, (a, c) -> Long.compare(a.lastModified(), c.lastModified()));
        for (int i = 0; i < files.length - MAX_FILES; i++) files[i].delete();
    }
}
