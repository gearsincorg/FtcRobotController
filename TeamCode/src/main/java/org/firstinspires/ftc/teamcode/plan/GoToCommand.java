package org.firstinspires.ftc.teamcode.plan;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.Paths;
import com.pedropathing.algorithm.Foresight;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.config.ConfigVar;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.revhub.drivetrains.Mecanum;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.BiobuzzRobot;

import java.util.ArrayList;
import java.util.List;

/**
 * Drive from wherever the robot is now to a target pose: a straight line, or a curve through up
 * to two via points (Bezier control points), heading turning linearly to the target heading.
 * The path is built when the command STARTS, from the live pose, because a plan doesn't know
 * where the previous block left the robot.  Wraps a NamedFollowPathCommand, so telemetry shows
 * "plan > <label>" like the generated paths.
 *
 * A chain of legs (the planner's "path" block) is ONE Pedro path made of several lines, so the follower
 * runs them continuously, as the generated Path_*.java do, instead of stopping at the end of each.
 * Each leg starts where the previous one ends.
 *
 * Until stopped (the LAST leg's untilStopped; for gotos into a wall or flower): the goto also ends once the
 * robot is within STOP_NEAR_IN of the end point and has been slower than STOP_SPEED_IN_S for STOP_HOLD_MS,
 * after having been faster than that at least once (so a goto that starts from rest close to its end isn't
 * ended at once).  Pedro has no such check: a path only ends once the robot is within the last 2.5 % of it
 * (parametricTConstraint), so a robot stopped by the wall short of that runs until the block's timeout.
 * With this the contact point can be put a little PAST the wall, so the robot surely touches, and the timeout
 * is only a backstop.  On such a stop the follower holds the CURRENT pose (as a timeout does, through
 * FollowPathCommand.end(true)), not the end point: holding a point inside the wall would keep pushing, and
 * the end integral would wind the push up, for the whole collect that follows.
 *
 * Slow-down ramp (2026-12-07, so the robot doesn't tip forward stopping from speed): every loop the speed
 * limit is lowered to sqrt(RAMP_FLOOR_IN_S^2 + 2 * RAMP_DECEL_IN_S2 * distance left to the END of the path),
 * so Pedro eases the power off before its final brake.  It depends only on the distance left, so a short move
 * simply meets the falling limit before reaching its top speed.  The robot lags a falling limit somewhat.
 * This command therefore owns Foresight's maxVelocityConstraint while it runs (the leg's maxSpeed, else the
 * follower's own cap, then the ramp) and puts it back when it finishes.  Pedro's maxDecelerationConstraint
 * is meant to do this but doesn't work (ForesightConfig.md).
 *
 * Pulsed braking (2026-12-07; PULSE_BRAKE; not on a goto that ends until stopped, since 2026-12-15): from speed, the end of a move is braked by switching the motors
 * between brake and coast, loop by loop, which stopped from 66 in/s at about 105 in/s^2 without tipping
 * (all four braking, or Pedro's reverse power, is about 200 and tips it).  It starts when the distance left is
 * what a PULSE_DECEL_IN_S2 stop needs, but ONLY if the rest of the path is nearly straight (PULSE_MAX_BEND_IN),
 * the robot is moving toward the end (PULSE_MAX_AIM_DEG) and has little turning left (PULSE_MAX_TURN_DEG),
 * because nothing steers or turns while it pulses.  Other moves are braked by Pedro as before.  The follower is
 * stopped while pulsing (idle: it sends zero power, and brake or coast by the drivetrain's manualBrakeMode,
 * which is what gets switched); then, below PULSE_EXIT_IN_S or PULSE_EXIT_NEAR_IN from the end, a new straight
 * path from where the robot is to the same end finishes the move.  "(pulsed)" in the telemetry marks it.
 *
 * How each goto ended (arrived / stopped / timed out, and after how long) goes to robot.setLastGotoEnd(),
 * which the auto Follower telemetry line shows, and to the match-safe auto event log (robot.logGotoEnd(): stop
 * pose and target too).
 *
 * Cleanup is also done in isFinished(): SolversLib's withTimeout() never calls end() on a
 * command that finished by itself (see CLAUDE.md).
 */
public class GoToCommand extends CommandBase {
    // #########################################################################
    // ##  FEATURE SWITCHES                                                   ##
    // #########################################################################

    // == PULSE_BRAKE ================================================ Match: true
    // true:  straight ends of plan moves are braked with pulsed brake / coast
    // false: Pedro brakes every move
    public static final boolean PULSE_BRAKE = true;

    // #########################################################################
    // ##  END OF FEATURE SWITCHES                                            ##
    // #########################################################################

    // Pulsed braking (see the class comment); not yet run on the robot
    public static double PULSE_DECEL_IN_S2  = 100.0;  // the stop it plans for (in/s^2); measured about 105
    public static double PULSE_LEAD_S       = 0.03;   // the command takes about a loop to act
    public static double PULSE_MARGIN_IN    = 3.0;    // aim to be slow this far before the end
    public static double PULSE_MIN_SPEED    = 30.0;   // slower than this, leave it to Pedro (in/s)
    public static double PULSE_EXIT_IN_S    = 15.0;   // hand back to Pedro below this speed
    public static double PULSE_EXIT_NEAR_IN = 3.0;    // ... or this close to the end
    // Speed limit for the rest of the move after the hand-back (in/s).  Without it Pedro sped up again, from
    // about 11 back to 20 in/s over the last 6 in, then braked hard: a visible jump (first run, 2026-12-07).
    public static double PULSE_AFTER_IN_S   = 12.0;
    public static double PULSE_MAX_BEND_IN  = 2.0;    // path left may exceed the straight distance by this
    public static double PULSE_MAX_AIM_DEG  = 15.0;   // velocity within this of the direction to the end
    public static double PULSE_MAX_TURN_DEG = 20.0;   // heading still to turn
    private static final long PULSE_MAX_MS  = 1500;

    private static final double MIN_MOVE_IN = 0.5;   // closer than this: already there, nothing to follow

    // Until stopped (see the class comment); not yet run on the robot
    public static double STOP_NEAR_IN    = 4.0;   // only this close to the end point (in)
    public static double STOP_SPEED_IN_S = 2.0;   // "stopped" = slower than this (in/s)
    public static long   STOP_HOLD_MS    = 150;   // for this long

    // Slow-down ramp (see the class comment)
    public static double RAMP_DECEL_IN_S2 = 60.0;    // how fast the limit falls (in/s^2); 0 = no ramp
    // (120 was too steep: the robot lags the limit and reached Pedro's braking point still near full speed)
    public static double RAMP_FLOOR_IN_S  = 20.0;    // the limit at the end point (in/s); lower = gentler, slower

    /** One leg: end pose, 0-2 Bezier control points {x, y}, speed cap in/s (0 = none), until stopped (last leg only). */
    public static class Leg {
        final String label;
        final double x, y, headingDeg, maxSpeed;
        final double[][] via;
        final boolean untilStopped;

        public Leg(String label, double x, double y, double headingDeg, double[][] via, double maxSpeed,
                   boolean untilStopped) {
            this.label = label;
            this.x = x;
            this.y = y;
            this.headingDeg = headingDeg;
            this.via = via;
            this.maxSpeed = maxSpeed;
            this.untilStopped = untilStopped;
        }
    }

    private final BiobuzzRobot robot;
    private final List<Leg> legs;

    private FollowPathCommand inner;
    private boolean ended;
    private long startMs;
    private boolean moved;        // faster than STOP_SPEED_IN_S at least once
    private long slowSinceMs;     // when it last became slow near the end; -1 = not slow near the end
    private ConfigVar<Double> speedLimit;   // Foresight's maxVelocityConstraint
    private double ownLimit;      // what it was before this command, put back at the end
    private double[] lengthAfter; // path length after each leg (in)
    private Pose target;          // the end of the whole path
    private boolean pulsing;      // braking by pulses: the follower is stopped
    private boolean pulsed;       // has pulsed (once per command); the path after it is the last leg
    private boolean pulseBrake;   // this loop's half of the pulse
    private long pulseStartMs;
    private boolean onTarget;     // pulsing ended right on the target: nothing left to follow

    /** One straight line or curve.  @param maxSpeed in/s cap for this move, 0 = no cap (the auto-wide cap still applies) */
    public GoToCommand(BiobuzzRobot robot, String label, double x, double y, double headingDeg,
                       double[][] via, double maxSpeed) {
        this(robot, java.util.Collections.singletonList(new Leg(label, x, y, headingDeg, via, maxSpeed, false)));
    }

    /** A chain of legs followed as one path (at least one). */
    public GoToCommand(BiobuzzRobot robot, List<Leg> legs) {
        this.robot = robot;
        this.legs = legs;
    }

    @Override
    public void initialize() {
        ended = false;
        startMs = System.currentTimeMillis();
        moved = false;
        slowSinceMs = -1;
        pulsing = false;
        pulsed = false;
        onTarget = false;
        PoseFactory poses = PoseFactory.degrees();
        Pose start = robot.drive.pose();
        Leg last = legs.get(legs.size() - 1);
        Pose end = poses.of(last.x, last.y, last.headingDeg);
        if (legs.size() == 1 && Math.hypot(end.x() - start.x(), end.y() - start.y()) < MIN_MOVE_IN) {
            inner = null;
            return;
        }

        speedLimit = ((Foresight) robot.drive.algorithm()).config.maxVelocityConstraint;
        ownLimit = speedLimit.get();

        List<Path> pieces = new ArrayList<>();
        String[] names = new String[legs.size()];
        Pose from = start;
        for (int i = 0; i < legs.size(); i++) {
            Leg leg = legs.get(i);
            Pose to = poses.of(leg.x, leg.y, leg.headingDeg);
            Pose c1 = leg.via.length > 0 ? poses.of(leg.via[0][0], leg.via[0][1], 0) : null;
            Pose c2 = leg.via.length > 1 ? poses.of(leg.via[1][0], leg.via[1][1], 0) : null;
            Path piece = c1 == null ? line(from, to).linear(from, to)
                       : c2 == null ? curve(from, c1, to).linear(from, to)
                                    : curve(from, c1, c2, to).linear(from, to);
            pieces.add(piece);
            names[i] = leg.label;
            from = to;
        }

        lengthAfter = new double[pieces.size()];
        for (int i = pieces.size() - 2; i >= 0; i--) {
            lengthAfter[i] = lengthAfter[i + 1] + pieces.get(i + 1).curve.length();
        }

        target = end;
        Path path = Paths.path(pieces.toArray(new Path[0]));
        inner = new NamedFollowPathCommand(robot, "plan", names, path);
        inner.initialize();
        limitSpeed();
    }

    /** Sets this loop's speed limit: the current leg's cap, lowered by the slow-down ramp near the path's end. */
    private void limitSpeed() {
        int i = pulsed ? legs.size() - 1 : Math.max(0, Math.min(robot.drive.pathIndex(), legs.size() - 1));
        Leg leg = legs.get(i);
        double limit = leg.maxSpeed > 0 ? leg.maxSpeed : ownLimit;
        if (RAMP_DECEL_IN_S2 > 0) {
            // Along the curve, but never less than the straight distance (Pedro's figure is stale until its
            // first update on this path)
            double left = pathLeft(i);
            limit = Math.min(limit, Math.sqrt(RAMP_FLOOR_IN_S * RAMP_FLOOR_IN_S + 2 * RAMP_DECEL_IN_S2 * left));
        }
        if (pulsed && !pulsing) limit = Math.min(limit, PULSE_AFTER_IN_S);
        speedLimit.set(Math.max(1.0, limit));
    }

    /** Distance still to drive, from leg i. */
    private double pathLeft(int i) {
        Leg leg = legs.get(i);
        Pose p = robot.drive.pose();
        return Math.max(robot.drive.remainingDistance(), Math.hypot(leg.x - p.x(), leg.y - p.y()))
                + (pulsed ? 0 : lengthAfter[i]);
    }

    @Override
    public void execute() {
        if (inner == null) return;
        if (pulsing) {
            pulse();
            return;
        }
        inner.execute();
        limitSpeed();
        // (2026-12-15, Mr Phil) no pulsed braking on a goto that ends until stopped, i.e. one that runs into a wall or
        // flower: it must arrive with real power to fully engage; the pulse stopped it 1.5-2.7 in short of the flower
        if (PULSE_BRAKE && !pulsed && !legs.get(legs.size() - 1).untilStopped && timeToPulse()) {
            pulsing = true;
            pulsed = true;
            pulseBrake = true;
            pulseStartMs = System.currentTimeMillis();
            brakeMode().set(true);
            robot.drive.stop();   // idle: the next follower update sends zero power in brake
        }
    }

    /** True when the braking distance has been reached on a part of the path that pulsing can handle. */
    private boolean timeToPulse() {
        Velocity v = robot.drive.velocity();
        double speed = Math.hypot(v.vx, v.vy);
        if (speed < PULSE_MIN_SPEED) return false;
        int i = Math.max(0, Math.min(robot.drive.pathIndex(), legs.size() - 1));
        double left = pathLeft(i);
        double needed = (speed * speed - PULSE_EXIT_IN_S * PULSE_EXIT_IN_S) / (2 * PULSE_DECEL_IN_S2)
                + speed * PULSE_LEAD_S + PULSE_MARGIN_IN;
        if (left > needed) return false;

        Pose p = robot.drive.pose();
        double dx = target.x() - p.x(), dy = target.y() - p.y();
        double straight = Math.hypot(dx, dy);
        if (straight <= PULSE_EXIT_NEAR_IN || left - straight > PULSE_MAX_BEND_IN) return false;
        double aim = Math.toDegrees(Math.acos(Math.max(-1, Math.min(1, (v.vx * dx + v.vy * dy) / (speed * straight)))));
        double turn = target.heading() - p.heading();
        turn = Math.toDegrees(Math.atan2(Math.sin(turn), Math.cos(turn)));
        return aim <= PULSE_MAX_AIM_DEG && Math.abs(turn) <= PULSE_MAX_TURN_DEG;
    }

    /** One loop of pulsed braking, and the hand-back to Pedro once slow or near the end. */
    private void pulse() {
        Velocity v = robot.drive.velocity();
        double speed = Math.hypot(v.vx, v.vy);
        Pose p = robot.drive.pose();
        double dx = target.x() - p.x(), dy = target.y() - p.y();
        double ahead = speed > 0 ? (v.vx * dx + v.vy * dy) / speed : 0;   // distance to the end along the motion

        if (speed > PULSE_EXIT_IN_S && ahead > PULSE_EXIT_NEAR_IN
                && System.currentTimeMillis() - pulseStartMs < PULSE_MAX_MS) {
            pulseBrake = !pulseBrake;
            brakeMode().set(pulseBrake);
            return;
        }

        pulsing = false;
        brakeMode().set(true);
        if (Math.hypot(dx, dy) < MIN_MOVE_IN) {
            robot.drive.hold(target);
            onTarget = true;
            return;
        }
        String label = legs.get(legs.size() - 1).label;
        inner = new NamedFollowPathCommand(robot, "plan", new String[] { label },
                Paths.path(line(p, target).linear(p, target)));
        inner.initialize();
        limitSpeed();
    }

    private ConfigVar<Boolean> brakeMode() {
        return ((Mecanum) robot.drive.drivetrain).config.manualBrakeMode;
    }

    @Override
    public boolean isFinished() {
        if (inner == null) {
            finish(false, "already there");
            return true;
        }
        if (pulsing) return false;   // the follower is stopped on purpose
        if (onTarget || inner.isFinished()) {
            finish(false, "arrived");
            return true;
        }
        if (stoppedNearEnd()) {
            finish(true, "stopped");   // true: FollowPathCommand.end(true) holds the current pose
            return true;
        }
        return false;
    }

    /** Until stopped: true once the robot has stayed slow near the end for STOP_HOLD_MS (see the class comment). */
    private boolean stoppedNearEnd() {
        Leg last = legs.get(legs.size() - 1);
        if (!last.untilStopped) return false;
        Velocity v = robot.drive.velocity();
        double speed = Math.hypot(v.vx, v.vy);
        if (speed >= STOP_SPEED_IN_S) {
            moved = true;
            slowSinceMs = -1;
            return false;
        }
        Pose p = robot.drive.pose();
        if (!moved || Math.hypot(last.x - p.x(), last.y - p.y()) > STOP_NEAR_IN) {
            slowSinceMs = -1;
            return false;
        }
        long now = System.currentTimeMillis();
        if (slowSinceMs < 0) slowSinceMs = now;
        return now - slowSinceMs >= STOP_HOLD_MS;
    }

    @Override
    public void end(boolean interrupted) {
        finish(interrupted, interrupted ? "timed out" : "arrived");
    }

    private void finish(boolean interrupted, String how) {
        if (ended) return;
        ended = true;
        if (inner != null) {
            if (pulsing) brakeMode().set(true);
            inner.end(interrupted);   // interrupted: holds the current pose, which also ends the idle state
            speedLimit.set(ownLimit);
        }
        Leg last = legs.get(legs.size() - 1);
        long ms = System.currentTimeMillis() - startMs;
        robot.setLastGotoEnd(String.format("%s %s %d ms%s", last.label, how, ms, pulsed ? " (pulsed)" : ""));
        robot.logGotoEnd(last.label, how, ms, last.x, last.y, last.headingDeg, pulsed);   // auto event log
    }
}
