package org.firstinspires.ftc.teamcode.plan;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.CommandBase;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.BiobuzzRobot;
import org.firstinspires.ftc.teamcode.paths.NamedFollowPathCommand;

/**
 * Drive from wherever the robot is now to a target pose: a straight line, or a curve through up
 * to two via points (Bezier control points), heading turning linearly to the target heading.
 * The path is built when the command STARTS, from the live pose, because a plan doesn't know
 * where the previous block left the robot.  Wraps a NamedFollowPathCommand, so telemetry shows
 * "plan > <label>" like the generated paths.
 *
 * Cleanup is also done in isFinished(): SolversLib's withTimeout() never calls end() on a
 * command that finished by itself (see CLAUDE.md).
 */
public class GoToCommand extends CommandBase {
    private static final double MIN_MOVE_IN = 0.5;   // closer than this: already there, nothing to follow

    private final BiobuzzRobot robot;
    private final String label;
    private final double x, y, headingDeg, maxSpeed;
    private final double[][] via;                    // 0-2 control points {x, y}

    private FollowPathCommand inner;
    private boolean ended;

    /** @param maxSpeed in/s cap for this move, 0 = no cap (the auto-wide cap still applies) */
    public GoToCommand(BiobuzzRobot robot, String label, double x, double y, double headingDeg,
                       double[][] via, double maxSpeed) {
        this.robot = robot;
        this.label = label;
        this.x = x;
        this.y = y;
        this.headingDeg = headingDeg;
        this.via = via;
        this.maxSpeed = maxSpeed;
    }

    @Override
    public void initialize() {
        ended = false;
        PoseFactory poses = PoseFactory.degrees();
        Pose start = robot.drive.pose();
        Pose end = poses.of(x, y, headingDeg);
        if (Math.hypot(end.x() - start.x(), end.y() - start.y()) < MIN_MOVE_IN) {
            inner = null;
            return;
        }

        Pose c1 = via.length > 0 ? poses.of(via[0][0], via[0][1], 0) : null;
        Pose c2 = via.length > 1 ? poses.of(via[1][0], via[1][1], 0) : null;
        com.pedropathing.config.Modifier cap = maxSpeed > 0
                ? ((com.pedropathing.algorithm.Foresight) robot.drive.algorithm()).config.maxVelocityConstraint.at(maxSpeed)
                : null;

        Path path;
        if (c1 == null) {
            path = cap != null ? Paths.path(line(start, end).linear(start, end).with(cap))
                               : Paths.path(line(start, end).linear(start, end));
        } else if (c2 == null) {
            path = cap != null ? Paths.path(curve(start, c1, end).linear(start, end).with(cap))
                               : Paths.path(curve(start, c1, end).linear(start, end));
        } else {
            path = cap != null ? Paths.path(curve(start, c1, c2, end).linear(start, end).with(cap))
                               : Paths.path(curve(start, c1, c2, end).linear(start, end));
        }

        inner = new NamedFollowPathCommand(robot, "plan", new String[] {label}, path);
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
