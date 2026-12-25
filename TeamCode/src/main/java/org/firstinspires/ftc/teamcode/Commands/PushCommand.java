package org.firstinspires.ftc.teamcode.Commands;

import com.pedropathing.utils.Timer;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.BiobuzzRobot;

/**
 * Pushes the robot forward in pulses, to keep it pressed against a wall or flower while it
 * collects: PUSH_POWER forward for PUSH_MS, then BACK_POWER in reverse for BACK_MS, over and over
 * (2026-12-25, Mr Phil: the reverse replaced a coast; not yet run on the robot).  Robot-centric
 * manual drive, no strafe or turn, heading not held.  The power is never zero while it runs, so the
 * drive's brake / coast setting doesn't matter.
 *
 * timeoutMs 0 = run until interrupted, otherwise until timeoutMs has passed.  In auto a plan's
 * collect block with "push": true runs it with 0, in a ParallelDeadlineGroup with
 * intake.intakeUntilFullCommand(), so it stops when the collect ends.  Don't run it beside anything
 * else that drives (goto, jiggle, prune).
 *
 * The pulses are timed from the start of the command, but the power only changes once a loop, so a
 * single push or reverse can be a loop (about 30 ms) long or short; the average stays right.
 */
public class PushCommand extends CommandBase {
    private static final double PUSH_POWER = 0.3;   // forward power while pushing
    private static final int    PUSH_MS    = 150;
    private static final double BACK_POWER = 0.2;   // reverse power between pushes (a magnitude)
    private static final int    BACK_MS    = 100;

    private final BiobuzzRobot robot;
    private final int          timeoutMs;
    private final Timer        timer = new Timer();   // whole command
    private boolean pushing;

    public PushCommand(BiobuzzRobot robot, int timeoutMs) {
        this.robot = robot;
        this.timeoutMs = timeoutMs;
    }

    @Override
    public void initialize() {
        timer.reset();
        push(true);
    }

    @Override
    public void execute() {
        boolean want = timer.milliseconds() % (PUSH_MS + BACK_MS) < PUSH_MS;
        if (want != pushing) push(want);
    }

    @Override
    public boolean isFinished() {
        if (timeoutMs <= 0 || timer.milliseconds() < timeoutMs) return false;
        stopPushing();   // also here: SolversLib's withTimeout() / race groups skip end() for a command that finished by itself
        return true;
    }

    @Override
    public void end(boolean interrupted) {
        stopPushing();
    }

    private void push(boolean on) {
        pushing = on;
        robot.drive.manual(on ? PUSH_POWER : -BACK_POWER, 0, 0);
    }

    private void stopPushing() {
        robot.drive.stop();
    }
}
