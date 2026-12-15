package org.firstinspires.ftc.teamcode.plan;

import com.pedropathing.math.Pose;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.BiobuzzRobot;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;

import java.util.function.Supplier;

/**
 * Runs a plan block's command and writes one line to the auto event log when it ends (2026-12-14, NOT yet run on the
 * robot): how long it took, the ball count before and after and, for a shoot, when the first ball was fed (the intake
 * entered SHOOTING).  For calibrating Stinger's block times from real runs (`python tools/shotlog.py --times`).
 *
 * Logs in isFinished() as well as end(): SolversLib's withTimeout() never calls end() on a command that finished by
 * itself (CLAUDE.md), and an interrupted one (a collect's jiggle cut off by the deadline) only gets end().
 */
public class LoggedCommand extends CommandBase {
    private final BiobuzzRobot robot;
    private final String kind, label;
    private final Command inner;
    private final Supplier<String> how;   // how it ended, asked when it ends (null: "done")
    private long startMs, feedMs;
    private int ballsBefore;
    private boolean logged;

    public LoggedCommand(BiobuzzRobot robot, String kind, String label, Command inner, Supplier<String> how) {
        this.robot = robot;
        this.kind = kind;
        this.label = label;
        this.inner = inner;
        this.how = how;
        m_requirements.addAll(inner.getRequirements());
    }

    @Override public void initialize() {
        startMs = System.currentTimeMillis();
        feedMs = -1;
        ballsBefore = robot.intake.ballCount();
        logged = false;
        inner.initialize();
    }

    @Override public void execute() {
        inner.execute();
        if (feedMs < 0 && robot.intake.getMode() == IntakeSubsystem.Mode.SHOOTING) feedMs = System.currentTimeMillis() - startMs;
    }

    @Override public boolean isFinished() {
        boolean done = inner.isFinished();
        if (done) log(false);
        return done;
    }

    @Override public void end(boolean interrupted) {
        inner.end(interrupted);
        log(interrupted);
    }

    private void log(boolean interrupted) {
        if (logged || robot.eventLog == null) return;
        logged = true;
        Pose p = robot.drive.pose();
        String h = interrupted ? "cut off" : how == null ? "done" : how.get();
        String note = String.format(java.util.Locale.US, "balls %d>%d%s", ballsBefore, robot.intake.ballCount(),
                feedMs >= 0 ? " feed " + feedMs : "");
        robot.eventLog.block(kind, label, h, System.currentTimeMillis() - startMs, p.x(), p.y(), Math.toDegrees(p.heading()), note);
    }
}
