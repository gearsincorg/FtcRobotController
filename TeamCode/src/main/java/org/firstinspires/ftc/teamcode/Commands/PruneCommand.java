package org.firstinspires.ftc.teamcode.Commands;

import com.pedropathing.utils.Timer;
import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.BiobuzzRobot;

/**
 * Drives the robot straight back for pruneTimeMs, then stops the drive, so it ends backed off from
 * where it started (until 2026-12-26 it then drove forward again).  Robot-centric manual drive, no
 * strafe.  Used in auto to pull any pollen the flower has released into the intake.
 *
 * Both parameters are magnitudes (the sign is ignored); it always drives back: new PruneCommand(robot, 0.4, 250).
 *
 * The heading isn't held while it drives (manual drive, not Pedro), so the robot can turn a
 * little; the aimAndShootCommand() that follows in auto re-aims anyway.
 */
public class PruneCommand extends CommandBase {

    private final BiobuzzRobot robot;
    private final int pruneTimeMs;
    private final double prunePower;     // magnitude
    private final Timer pruneTimer = new Timer();

    public PruneCommand(BiobuzzRobot robot, double prunePower, int pruneTimeMs) {
        this.robot = robot;
        this.pruneTimeMs = Math.abs(pruneTimeMs);
        this.prunePower = Math.abs(prunePower);
    }

    @Override
    public void initialize() {
        pruneTimer.reset();
        robot.drive.manual(-prunePower, 0, 0);
    }

    @Override
    public boolean isFinished() {
        return pruneTimer.milliseconds() >= pruneTimeMs;
    }

    @Override
    public void end(boolean interrupted) {
        robot.drive.stop();
    }
}
