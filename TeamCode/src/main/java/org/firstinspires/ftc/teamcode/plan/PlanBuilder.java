package org.firstinspires.ftc.teamcode.plan;

import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.ConditionalCommand;
import com.seattlesolvers.solverslib.command.ParallelCommandGroup;
import com.seattlesolvers.solverslib.command.ParallelDeadlineGroup;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.WaitCommand;

import org.firstinspires.ftc.teamcode.BiobuzzRobot;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;
import org.firstinspires.ftc.teamcode.Commands.PushCommand;
import org.firstinspires.ftc.teamcode.Commands.JiggleCommand;
import org.firstinspires.ftc.teamcode.Commands.PruneCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import org.json.JSONArray;
import org.json.JSONObject;

/**
 * Turns an AutoPlan into one command, from the same pieces the hand-written Path_*.autoCommand()
 * methods use.  Call at START (GFORCE_Auto.run() does), like autoCommand(): it also sets the
 * odometry start pose.
 *
 * Block types and their numbers (all optional unless marked; times in ms, distances in inches):
 *   goto       x, y, headingDeg, timeoutMs > 0 (required, no default); via [{x,y}] up to 2 (curve
 *              control points); maxSpeed in/s (0 = none); label (empty: the linked point's name);
 *              untilStopped (false): also end once the robot has stopped near the end point, for gotos
 *              into a wall or flower (GoToCommand; in a path only the LAST goto's counts)
 *   path       blocks [goto, ...] (required, gotos only): the gotos followed as ONE continuous Pedro
 *              path (the way the generated Path_*.java run a multi-line path); its time limit is the
 *              SUM of the gotos' timeoutMs
 *   shoot      minShootTimeMs (0); transferOnly (false): turn to the goal and fire everything
 *   collect    timeoutMs (2000), jiggleMs (0): wait for a full intake, jiggling for jiggleMs;
 *              push (false): instead of a jiggle, push forward in pulses the whole time (PushCommand)
 *   jiggle     ms (1000): strafe left/right to shake balls in (JiggleCommand); usually inside a parallel
 *   prune      power (0.4), ms (250)
 *   flower     position: up | down (required)
 *   wait       ms (1000)
 *   checkHive  ifUp [blocks], ifTipped [blocks] (required): branch on the hive tilt right now; if the
 *              hive isn't seen, first waits up to HIVE_SEE_WAIT_MS for it (not with notSeen "up");
 *              far (true / false, default false): this is the opposite side to the one last shot at.  A
 *              hive seen MIDWAY is moving: far, it is coming up and counts as up, and the next shoot waits
 *              for it to get there; not far, it is going down and counts as tipped (before our first
 *              volley its direction decides).  A far check that sees no movement keeps looking until
 *              HIVE_MOVE_BY_MS after the last volley (VisionSubsystem.checkHive(), waitForFarHiveCommand());
 *              remember (flag name, optional): that flag is SET when the hive is tipped;
 *              notSeen ("tipped" default, or "up"): what a hive the camera can't see counts as
 *   setFlag    flag (name, required): set the named flag (it stays set for the rest of the run; flags start not set)
 *   ifFlag     flag (name, required), ifSet [blocks], ifNotSet [blocks] (required): branch on the flag when the block starts
 *   waitHiveUp timeoutMs (0 = wait for ever)
 *   waitHiveDown timeoutMs (0 = wait for ever): wait until the hive is SEEN tipped down (not seen
 *              doesn't count); for waiting at our own end while the partner tips that side
 *   parallel / sequence   blocks [..] (required): run the children together / one after another
 */
public class PlanBuilder {

    private PlanBuilder() {}

    /** @param delaySec the menu's start delay, applied before the robot drives (the shooter spins up during it) */
    public static Command build(BiobuzzRobot robot, AutoPlan plan, int delaySec) {
        try {
            robot.setStartPose(plan.startPose);
            java.util.Set<String> flags = new java.util.HashSet<>();   // named flags for this run (setFlag / ifFlag / checkHive remember)
            SequentialCommandGroup auto = new SequentialCommandGroup();
            auto.addCommands(new InstantCommand(flags::clear));   // already empty for a new build; kept in case the command is ever run twice
            auto.addCommands(robot.shooter.startTrackingCommand());   // first: the flywheel spins up during the delay
            if (delaySec > 0) auto.addCommands(new WaitCommand(delaySec * 1000L));
            auto.addCommands(sequence(robot, flags, plan.blocks));
            auto.addCommands(robot.shooter.stopTrackingCommand());
            return auto;
        } catch (Exception e) {
            throw new RuntimeException("Plan " + plan.name + ": " + e.getMessage(), e);
        }
    }

    private static GoToCommand.Leg leg(JSONObject b) throws Exception {
        JSONArray v = b.optJSONArray("via");
        double[][] via = new double[v == null ? 0 : v.length()][2];
        for (int i = 0; i < via.length; i++) {
            via[i][0] = v.getJSONObject(i).getDouble("x");
            via[i][1] = v.getJSONObject(i).getDouble("y");
        }
        String label = b.optString("label", "");
        if (label.isEmpty()) label = b.optString("point", "goto");   // the planner leaves labels empty: use the point name
        return new GoToCommand.Leg(label, b.getDouble("x"), b.getDouble("y"),
                b.getDouble("headingDeg"), via, b.optDouble("maxSpeed", 0), b.optBoolean("untilStopped", false));
    }

    private static Command logged(BiobuzzRobot robot, String kind, JSONObject b, Command c,
                                  java.util.function.Supplier<String> how) {
        return new LoggedCommand(robot, kind, b.optString("part", ""), c, how);
    }

    private static Command sequence(BiobuzzRobot robot, java.util.Set<String> flags, JSONArray list) throws Exception {
        SequentialCommandGroup seq = new SequentialCommandGroup();
        for (int i = 0; i < list.length(); i++) seq.addCommands(block(robot, flags, list.getJSONObject(i)));
        return seq;
    }

    private static Command block(BiobuzzRobot robot, java.util.Set<String> flags, JSONObject b) throws Exception {
        switch (b.getString("type")) {
            case "goto":
                return new GoToCommand(robot, java.util.Collections.singletonList(leg(b)))
                        .withTimeout(b.getLong("timeoutMs"));
            case "path": {
                JSONArray kids = b.getJSONArray("blocks");
                java.util.List<GoToCommand.Leg> legs = new java.util.ArrayList<>();
                long total = 0;
                for (int i = 0; i < kids.length(); i++) {
                    legs.add(leg(kids.getJSONObject(i)));
                    total += kids.getJSONObject(i).getLong("timeoutMs");
                }
                return new GoToCommand(robot, legs).withTimeout(total);
            }
            // shoot, collect, jiggle, prune and waitHiveUp leave a line in the auto event log (LoggedCommand), with
            // how long they took, for calibrating Stinger's block times (python tools/shotlog.py --times)
            // A shoot after a checkHive that saw the hive coming up first waits for the hive to be up.  It has its own line in the
            // log (hiverise), so the shoot's time stays the volley's own.
            case "shoot":
                return new SequentialCommandGroup(
                        new ConditionalCommand(
                                logged(robot, "hiverise", b, robot.vision.waitForRisenHiveCommand(),
                                        () -> robot.vision.isHiveUp() ? "up" : "timed out"),
                                new InstantCommand(),
                                robot.vision::isRisePending),
                        logged(robot, "shoot", b, b.optBoolean("transferOnly", false)
                                ? robot.aimAndShootTransferOnlyCommand()
                                : robot.aimAndShootCommand(b.optLong("minShootTimeMs", 0)),
                                () -> robot.intake.isEmpty() ? "empty" : "left " + robot.intake.ballCount()),
                        new InstantCommand(robot.vision::noteVolleyEnd));
            case "collect": {
                long timeout = b.optLong("timeoutMs", 2000);
                int jiggle = b.optInt("jiggleMs", 0);
                boolean push = b.optBoolean("push", false);   // both drive the robot: with push on, jiggleMs is ignored
                return logged(robot, "collect", b, push
                        ? new ParallelDeadlineGroup(robot.intake.intakeUntilFullCommand(timeout),
                                                    new PushCommand(robot, 0))
                        : jiggle > 0
                        ? new ParallelDeadlineGroup(robot.intake.intakeUntilFullCommand(timeout),
                                                    new JiggleCommand(robot, jiggle))
                        : robot.intake.intakeUntilFullCommand(timeout),
                        () -> robot.intake.isFull() ? "full" : "timed out");
            }
            case "jiggle":
                return logged(robot, "jiggle", b, new JiggleCommand(robot, b.optInt("ms", 1000)), null);
            case "prune":
                return logged(robot, "prune", b, new PruneCommand(robot, b.optDouble("power", 0.4), b.optInt("ms", 250)), null);
            case "flower":
                switch (b.getString("position")) {
                    case "up":   return robot.intake.flowerUpCommand();
                    case "down": return robot.intake.flowerDownCommand();
                    default:     throw new IllegalArgumentException("flower position must be up or down");
                }
            case "wait":
                return new WaitCommand(b.optLong("ms", 1000));
            case "checkHive": {
                String remember = b.optString("remember", "").trim();
                Command tipped = sequence(robot, flags, b.getJSONArray("ifTipped"));
                if (!remember.isEmpty())
                    tipped = new SequentialCommandGroup(new InstantCommand(() -> flags.add(remember)), tipped);
                boolean notSeenAsUp = "up".equals(b.optString("notSeen", "tipped"));
                boolean far = b.optBoolean("far", false);
                long[] startNs = { System.nanoTime() };
                Command decide = new ConditionalCommand(
                        sequence(robot, flags, b.getJSONArray("ifUp")),
                        tipped,
                        // vision.checkHive() plus a line in the auto event log
                        () -> robot.checkHiveLogged(notSeenAsUp, far, (System.nanoTime() - startNs[0]) / 1_000_000L));
                // notSeen "up" follows a waitHiveDown, which has already done the waiting.
                if (notSeenAsUp)
                    return new SequentialCommandGroup(new InstantCommand(() -> startNs[0] = System.nanoTime()), decide);
                if (far)
                    return new SequentialCommandGroup(new InstantCommand(() -> startNs[0] = System.nanoTime()),
                            robot.vision.waitForFarHiveCommand(), decide);
                return new SequentialCommandGroup(
                        new InstantCommand(() -> startNs[0] = System.nanoTime()),
                        robot.vision.waitForSeenCommand(VisionSubsystem.HIVE_SEE_WAIT_MS),
                        robot.vision.waitForHiveMotionCommand(),
                        decide);
            }
            case "setFlag": {
                String name = b.getString("flag").trim();
                return new InstantCommand(() -> flags.add(name));
            }
            case "ifFlag": {
                String name = b.getString("flag").trim();
                return new ConditionalCommand(
                        sequence(robot, flags, b.getJSONArray("ifSet")),
                        sequence(robot, flags, b.getJSONArray("ifNotSet")),
                        () -> flags.contains(name));
            }
            case "waitHiveUp": {
                long timeout = b.optLong("timeoutMs", 0);
                return logged(robot, "waithive", b, timeout > 0 ? robot.vision.waitForTipUpCommand(timeout)
                                                                : robot.vision.waitForTipUpCommand(),
                        () -> robot.vision.isHiveUp() ? "up" : "timed out");
            }
            case "waitHiveDown": {
                long timeout = b.optLong("timeoutMs", 0);
                return logged(robot, "waithivedown", b, robot.vision.waitForSeenDownCommand(timeout),
                        () -> robot.vision.isTipConfirmed() ? "down" : "timed out");
            }
            case "parallel": {
                JSONArray kids = b.getJSONArray("blocks");
                ParallelCommandGroup par = new ParallelCommandGroup();
                for (int i = 0; i < kids.length(); i++) par.addCommands(block(robot, flags, kids.getJSONObject(i)));
                return par;
            }
            case "sequence":
                return sequence(robot, flags, b.getJSONArray("blocks"));
            default:
                throw new Exception("unknown block type " + b.getString("type"));
        }
    }
}
