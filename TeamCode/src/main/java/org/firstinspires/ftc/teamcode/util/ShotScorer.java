package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayDeque;
import java.util.Date;
import java.util.Locale;

/**
 * Practice shot scoring from a second gamepad (2026-12-14, tested on the robot).
 *
 * A "scorer" watches the goal with gamepad 2 and presses, once per ball:
 *   L1 (left bumper)   MISS
 *   R1 (right bumper)  HIT (in the goal)   (was L2 until 2026-12-15)
 *   Share              undo the last press
 * Each press is matched to the oldest ball not yet scored that left the robot in the last SCORE_WINDOW_MS (a ball
 * "leaves" when the ball count drops while shoot is held), and one CSV row is written with where the robot was and
 * what the shooter was doing when that ball left, so a history of good and bad shooting spots builds up.  A press with
 * no ball to match (the sensors missed one) is still written, with matched = 0 and the robot's state at the last ball
 * (or now).  Rumble on gamepad 2: one blip = hit, two = miss, long = undo.
 *
 *   /sdcard/FIRST/shot_scores/<OpMode>_<yyyyMMdd-HHmmss>.csv   (a file only once something is pressed)
 *
 * Columns: id,t_s,result,matched,ball_t_s,x,y,heading_deg,vx,vy,omega,speed,goal,goal_x,goal_y,dist,target_rpm,
 *          actual_rpm,hood_horiz_deg,turret_err_deg,volts,balls_before,opmode,wheel_mm
 *   rpm     flywheel RPM; wheel speed (m/s) = pi x wheel_mm x RPM / 60000
 *   hood_horiz_deg  degrees from horizontal (files from before 2026-12-30: hood_deg, degrees from vertical)
 *   result  hit / miss / undo (undo: the row with id = matched is void; `matched` then holds that id)
 *   goal    garden / loading: the goal at the robot's end (y below / above 72)
 * Every row is appended and flushed as it is pressed (only when the scorer presses, so it costs nothing in a match).
 * `python tools/shotscore.py` pulls them into BiobuzzLogs/shot_scores/ and builds Stinger's shot map (tools/planner/shotmap.js).
 *
 * Works in every opmode that calls BiobuzzRobot.update() (teleop, auto, Shooter Calibration); gamepad 2 is not used
 * for anything else.
 */
public class ShotScorer {
    private static final String FOLDER = "shot_scores";
    private static final long SCORE_WINDOW_MS = 15000;   // a press scores a ball that left at most this long ago
    private static final int  MAX_PENDING = 12;
    private static final String HEADER = "id,t_s,result,matched,ball_t_s,x,y,heading_deg,vx,vy,omega,speed,goal,goal_x,goal_y,"
            + "dist,target_rpm,actual_rpm,hood_horiz_deg,turret_err_deg,volts,balls_before,opmode,wheel_mm";

    /** What the robot was doing when one ball left. */
    private static final class Ball {
        long ms; double x, y, h, vx, vy, omega, gx, gy, dist, target, actual, hood, turretErr, volts; int before;
    }

    private final OpMode opMode;
    private final String stamp = new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(new Date());
    private final long startMs = System.currentTimeMillis();
    private final ArrayDeque<Ball> pending = new ArrayDeque<>();
    private Ball lastBall = null;
    private int lastCount = -1;
    private boolean l1, r1, share;           // last loop's buttons (edge detection)
    private int nextId = 1, lastId = 0, hits = 0, misses = 0;
    private boolean lastHit;
    private String lastResult = null;
    private boolean used = false;            // gamepad 2 has pressed something: show the telemetry line
    private String error = null;

    public ShotScorer(OpMode opMode) {
        this.opMode = opMode;
    }

    /** Once per loop, after the subsystems ran (BiobuzzRobot.update()). */
    public void update(IntakeSubsystem intake, ShooterSubsystem shooter, Follower drive) {
        long now = System.currentTimeMillis();
        int count = intake.ballCount();
        if (lastCount >= 0 && count < lastCount && intake.isShooting()) {
            for (int i = 0; i < lastCount - count; i++) {
                Ball b = snapshot(now, intake, shooter, drive);
                b.before = lastCount - i;
                pending.addLast(b);
                lastBall = b;
            }
            while (pending.size() > MAX_PENDING) pending.removeFirst();
        }
        lastCount = count;
        while (!pending.isEmpty() && now - pending.peekFirst().ms > SCORE_WINDOW_MS) pending.removeFirst();

        Gamepad g = opMode.gamepad2;
        if (g == null) return;
        boolean nl1 = g.left_bumper, nr1 = g.right_bumper, nshare = g.share;   // L1 miss, R1 hit
        if (nl1 && !l1) mark(false, now, intake, shooter, drive, g);
        if (nr1 && !r1) mark(true, now, intake, shooter, drive, g);
        if (nshare && !share) undo(now, g);
        l1 = nl1; r1 = nr1; share = nshare;
    }

    private Ball snapshot(long now, IntakeSubsystem intake, ShooterSubsystem shooter, Follower drive) {
        Ball b = new Ball();
        Pose p = drive.pose();
        b.ms = now; b.x = p.x(); b.y = p.y(); b.h = Math.toDegrees(p.heading());
        b.vx = drive.velocity().vx; b.vy = drive.velocity().vy; b.omega = drive.velocity().omega;
        Pose goal = shooter.getGoal();
        b.gx = goal.x(); b.gy = goal.y();
        b.dist = shooter.getDistance();
        b.target = shooter.getTargetRPM(); b.actual = shooter.getActualRPM(); b.hood = shooter.getTargetHoodDeg();
        b.turretErr = Math.toDegrees(shooter.getTargetTurretRad() - shooter.getactualTurretRad());
        b.volts = shooter.getBatteryVolts();
        b.before = intake.ballCount();
        return b;
    }

    private void mark(boolean hit, long now, IntakeSubsystem intake, ShooterSubsystem shooter, Follower drive, Gamepad g) {
        used = true;
        Ball b = pending.pollFirst();
        boolean matched = b != null;
        if (!matched) b = lastBall != null && now - lastBall.ms < 2 * SCORE_WINDOW_MS ? lastBall : snapshot(now, intake, shooter, drive);
        int id = nextId++;
        double speed = Math.hypot(b.vx, b.vy);
        write(String.format(Locale.US,
                "%d,%.2f,%s,%d,%.2f,%.1f,%.1f,%.1f,%.1f,%.1f,%.2f,%.1f,%s,%.1f,%.1f,%.1f,%.0f,%.0f,%.1f,%.1f,%.2f,%d,%s,%.0f",
                id, (now - startMs) / 1000.0, hit ? "hit" : "miss", matched ? 1 : 0, (b.ms - startMs) / 1000.0,
                b.x, b.y, b.h, b.vx, b.vy, b.omega, speed, b.y < 72 ? "garden" : "loading", b.gx, b.gy, b.dist,
                b.target, b.actual, b.hood, b.turretErr, b.volts, b.before, opMode.getClass().getSimpleName(),
                ShooterSubsystem.FLYWHEEL_DIAMETER_MM));
        lastId = id;
        lastHit = hit;
        if (hit) hits++; else misses++;
        lastResult = (hit ? "HIT" : "MISS") + (matched ? "" : " (no ball seen)") + String.format(Locale.US, " at %.0f in", b.dist);
        g.rumbleBlips(hit ? 1 : 2);
    }

    private void undo(long now, Gamepad g) {
        used = true;
        if (lastId == 0) { lastResult = "nothing to undo"; return; }
        write(String.format(Locale.US, "%d,%.2f,undo,%d,,,,,,,,,,,,,,,,,,,%s,", nextId++, (now - startMs) / 1000.0, lastId,
                opMode.getClass().getSimpleName()));
        lastResult = "undid #" + lastId;
        if (lastHit) hits--; else misses--;
        lastId = 0;   // one undo per press; the row before stays
        g.rumble(400);
    }

    private void write(String row) {
        try {
            File dir = new File(AppUtil.FIRST_FOLDER, FOLDER);
            if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("can't create " + dir);
            File file = new File(dir, opMode.getClass().getSimpleName() + "_" + stamp + ".csv");
            boolean fresh = !file.exists();
            try (FileWriter out = new FileWriter(file, true)) {
                if (fresh) out.write(HEADER + "\n");
                out.write(row + "\n");
            }
        } catch (IOException e) {
            error = e.getMessage();   // never stop the robot over a log
        }
    }

    /** One telemetry line, or null until gamepad 2 has pressed something. */
    public String status() {
        if (!used) return null;
        if (error != null) return "FILE ERROR " + error;
        return String.format(Locale.US, "%d in, %d out, %d to mark  %s", hits, misses, pending.size(),
                lastResult == null ? "" : "[" + lastResult + "]");
    }
}
