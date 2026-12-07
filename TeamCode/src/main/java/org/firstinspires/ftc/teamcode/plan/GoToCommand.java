package org.firstinspires.ftc.teamcode.plan;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.paths.Path;
import com.pedropathing.config.Modifier;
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
 * How each goto ended (arrived / stopped / timed out, and after how long) goes to robot.setLastGotoEnd(),
 * which the auto Follower telemetry line shows.
 *
 * Cleanup is also done in isFinished(): SolversLib's withTimeout() never calls end() on a
 * command that finished by itself (see CLAUDE.md).
 */
public class GoToCommand extends CommandBase {
    private static final double MIN_MOVE_IN = 0.5;   // closer than this: already there, nothing to follow

    // Until stopped (see the class comment); not yet run on the robot
    public static double STOP_NEAR_IN    = 4.0;   // only this close to the end point (in)
    public static double STOP_SPEED_IN_S = 2.0;   // "stopped" = slower than this (in/s)
    public static long   STOP_HOLD_MS    = 150;   // for this long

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
        PoseFactory poses = PoseFactory.degrees();
        Pose start = robot.drive.pose();
        Leg last = legs.get(legs.size() - 1);
        Pose end = poses.of(last.x, last.y, last.headingDeg);
        if (legs.size() == 1 && Math.hypot(end.x() - start.x(), end.y() - start.y()) < MIN_MOVE_IN) {
            inner = null;
            return;
        }

        List<Path> pieces = new ArrayList<>();
        String[] names = new String[legs.size()];
        Pose from = start;
        for (int i = 0; i < legs.size(); i++) {
            Leg leg = legs.get(i);
            Pose to = poses.of(leg.x, leg.y, leg.headingDeg);
            Pose c1 = leg.via.length > 0 ? poses.of(leg.via[0][0], leg.via[0][1], 0) : null;
            Pose c2 = leg.via.length > 1 ? poses.of(leg.via[1][0], leg.via[1][1], 0) : null;
            Modifier cap = leg.maxSpeed > 0
                    ? ((com.pedropathing.algorithm.Foresight) robot.drive.algorithm()).config.maxVelocityConstraint.at(leg.maxSpeed)
                    : null;
            Path piece = c1 == null ? line(from, to).linear(from, to)
                       : c2 == null ? curve(from, c1, to).linear(from, to)
                                    : curve(from, c1, c2, to).linear(from, to);
            pieces.add(cap != null ? piece.with(cap) : piece);
            names[i] = leg.label;
            from = to;
        }

        Path path = Paths.path(pieces.toArray(new Path[0]));
        inner = new NamedFollowPathCommand(robot, "plan", names, path);
        inner.initialize();
    }

    @Override
    public void execute() {
        if (inner != null) inner.execute();
    }

    @Override
    public boolean isFinished() {
        if (inner == null) {
            finish(false, "already there");
            return true;
        }
        if (inner.isFinished()) {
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
        if (inner != null) inner.end(interrupted);
        robot.setLastGotoEnd(String.format("%s %s %d ms", legs.get(legs.size() - 1).label, how,
                System.currentTimeMillis() - startMs));
    }
}
