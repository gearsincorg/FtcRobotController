package org.firstinspires.ftc.teamcode.plan;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.config.Modifier;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.BiobuzzRobot;
import org.firstinspires.ftc.teamcode.paths.NamedFollowPathCommand;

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
 * Cleanup is also done in isFinished(): SolversLib's withTimeout() never calls end() on a
 * command that finished by itself (see CLAUDE.md).
 */
public class GoToCommand extends CommandBase {
    private static final double MIN_MOVE_IN = 0.5;   // closer than this: already there, nothing to follow

    /** One leg: end pose, 0-2 Bezier control points {x, y}, speed cap in/s (0 = none). */
    public static class Leg {
        final String label;
        final double x, y, headingDeg, maxSpeed;
        final double[][] via;

        public Leg(String label, double x, double y, double headingDeg, double[][] via, double maxSpeed) {
            this.label = label;
            this.x = x;
            this.y = y;
            this.headingDeg = headingDeg;
            this.via = via;
            this.maxSpeed = maxSpeed;
        }
    }

    private final BiobuzzRobot robot;
    private final List<Leg> legs;

    private FollowPathCommand inner;
    private boolean ended;

    /** One straight line or curve.  @param maxSpeed in/s cap for this move, 0 = no cap (the auto-wide cap still applies) */
    public GoToCommand(BiobuzzRobot robot, String label, double x, double y, double headingDeg,
                       double[][] via, double maxSpeed) {
        this(robot, java.util.Collections.singletonList(new Leg(label, x, y, headingDeg, via, maxSpeed)));
    }

    /** A chain of legs followed as one path (at least one). */
    public GoToCommand(BiobuzzRobot robot, List<Leg> legs) {
        this.robot = robot;
        this.legs = legs;
    }

    @Override
    public void initialize() {
        ended = false;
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
        boolean done = inner == null || inner.isFinished();
        if (done) finish(false);
        return done;
    }

    @Override
    public void end(boolean interrupted) {
        finish(interrupted);
    }

    private void finish(boolean interrupted) {
        if (ended) return;
        ended = true;
        if (inner != null) inner.end(interrupted);
    }
}
