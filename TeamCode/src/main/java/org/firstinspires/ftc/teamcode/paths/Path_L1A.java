package org.firstinspires.ftc.teamcode.paths;

import static com.pedropathing.api.Paths.curve;
import static com.pedropathing.api.Paths.line;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;
import com.seattlesolvers.solverslib.pedroCommand.FollowPathCommand;

import org.firstinspires.ftc.teamcode.BiobuzzRobot;
import org.firstinspires.ftc.teamcode.Commands.JiggleCommand;
import org.firstinspires.ftc.teamcode.Commands.PruneCommand;

public class Path_L1A {
    private PoseFactory poseFactory;
    private BiobuzzRobot robot;

    public Path_L1A(BiobuzzRobot robot) {
        this.robot = robot;
        poseFactory = PoseFactory.degrees();
    }

    public Command autoCommand() {

        SequentialCommandGroup auto = new SequentialCommandGroup();
        robot.setStartPose(getStartPose());

        // Add paths and other subsystem commands here
        auto.addCommands(robot.shooter.startTrackingCommand());
        auto.addCommands(path_start(), robot.vision.waitForTipUpCommand(), robot.aimAndShootCommand());  // shoot everything.

        auto.addCommands(new ParallelCommandGroup(new JiggleCommand(robot, 1000), robot.aimAndShootCommand()));
        auto.addCommands(new PruneCommand(robot, 0.4, 250),robot.aimAndShootCommand(2000));
        auto.addCommands(new ParallelCommandGroup(path_7(), new SequentialCommandGroup(new WaitCommand(250), robot.intake.flowerUpCommand())));  // Park
        auto.addCommands(robot.shooter.stopTrackingCommand());

        return auto;
    }

    // =================================================
    // Note:  Do not change anything above this line.
    //        Create a public method below for each file in the pp folder.
    // =================================================

    // Generated from L1A_start.turt
    public Pose getStartPose() {
        return poseFactory.of(65.6446, 134.7929, 90); // from start path in this name group
    }

    public FollowPathCommand path_start() {
        final Pose start = getStartPose();
        final Pose farFlower = poseFactory.of(48, 128, 90);
        final Pose farFlowerControl1 = poseFactory.of(65.6446, 116.9, 0);
        final Pose farFlowerControl2 = poseFactory.of(48.6468, 120.6654, 0);

        Path path_startPath = Paths.path(
                curve(start, farFlowerControl1, farFlowerControl2, farFlower).linear(start, farFlower)
        );

        return new NamedFollowPathCommand(robot, "L1A_start", new String[] {"farFlower"}, path_startPath);
    }

    // Generated from L1A_7.turt
    public FollowPathCommand path_7() {
        final Pose start = poseFactory.of(48, 128, 90);
        final Pose driveToShoot = poseFactory.of(14, 120, 0);
        final Pose driveToShootControl1 = poseFactory.of(48, 120, 0);

        Path path_7Path = Paths.path(
                curve(start, driveToShootControl1, driveToShoot).linear(start, driveToShoot)
        );

        return new NamedFollowPathCommand(robot, "L1A_7", new String[] {"driveToShoot"}, path_7Path);
    }

    /** Caps path speed (in/s) on one line of a path; from maxSpeed in the .turt file. */
    private com.pedropathing.config.Modifier maxVelocity(double inchesPerSec) {
        return ((com.pedropathing.algorithm.Foresight) robot.drive.algorithm())
                .config.maxVelocityConstraint.at(inchesPerSec);
    }
}
