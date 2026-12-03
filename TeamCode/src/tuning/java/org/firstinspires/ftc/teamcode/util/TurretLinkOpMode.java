package org.firstinspires.ftc.teamcode.util;

import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.BiobuzzRobot;
import org.firstinspires.ftc.teamcode.GFORCE_Teleop;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.json.JSONArray;
import org.json.JSONException;
import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.IOException;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.nio.charset.StandardCharsets;
import java.util.Locale;
import java.util.concurrent.ConcurrentLinkedQueue;
import java.util.concurrent.LinkedBlockingQueue;
import java.util.function.DoubleUnaryOperator;

/**
 * Turret tuning driven from the PC (tools/turretlink.py) over the hub's Wi-Fi: the PC commands a
 * turret test, the robot runs it and sends back every loop, the PC changes the parameters and goes
 * again.  Nothing is saved on the robot: final values go into the ShooterSubsystem TURRET_* constants.
 *
 * THE TURRET MOVES BY ITSELF after START.  Before START: centre the turret by hand (pointing straight
 * backwards) and press Cross to home.
 *   Options    DISARM: turret power 0 until Cross is pressed (the PC can't re-arm)
 *   Cross      re-arm (holds wherever the turret is)
 *   Touchpad   reset the pose to the teleop home
 *   Sticks     drive (field-centric), except during a stationary turret test.  The PC never drives.
 * The intake and flywheel stay off.  START on the Driver Station arms the turret.
 *
 * Protocol: one client on PORT, one JSON object per line each way; {"cmd":"hb"} is the heartbeat and
 * has no reply.  A test (step, sine, ramp, open, track) replies once, when it ends.  The socket
 * threads only queue lines: everything that touches hardware runs in run().  A test ends (turret
 * held) if no line arrives for HEARTBEAT_S or the client goes away.
 */
@Utility(name = "Turret Link", description = "Turret tuning from the PC")
public class TurretLinkOpMode extends CommandOpMode {

    public static final int PORT = 8123;
    private static final double HEARTBEAT_S     = 0.5;
    private static final double LIMIT_MARGIN    = Math.toRadians(5);    // inside the soft limits
    private static final double MAX_TEST_S      = 10, MAX_TRACK_S = 120;
    private static final double MAX_POWER       = 0.8;                  // open loop, and the most maxPower can be set to
    private static final double MAX_RATE        = 10;                   // rad/s a trajectory may ask for
    private static final double STALL_POWER     = 0.5, STALL_S = 0.5, STALL_RAD = Math.toRadians(1);
    private static final double DRIVE_RAMP_PER_S = 2.0;                 // as teleop's DRIVE_ACCEL_HIGH_PER_S (didn't tip)

    private BiobuzzRobot robot;
    private ShooterSubsystem shooter;
    private boolean armed = false, started = false;
    private boolean pCross, pOptions, pTouch;
    private String status = "waiting for START";
    private double loopMs = 20;        // minimum loop time, so tuning sees about what teleop does
    private final ElapsedTime loopTimer = new ElapsedTime();
    private double dtMs = 20, loopAvgMs = 20;

    // == Test state ==============================================================
    private enum Test { NONE, STEP, TRAJ, OPEN, TRACK }
    private Test   test = Test.NONE;
    private Conn   testConn;
    private long   testId;
    private double testStart, testEnd, testCenter, testWindow;
    private double[] stepTargets;
    private double stepHold;
    private DoubleUnaryOperator traj;       // seconds -> radians
    private double openU0, openU1;
    private final ElapsedTime clock = new ElapsedTime();
    private double stallSince = Double.NaN, stallAngle;

    private static final String[] COLS = { "t", "dt_ms", "target", "actual", "power", "p", "i", "d", "ks", "ff",
            "rate_trans", "rate_rot", "omega", "vx", "vy", "x", "y", "heading", "volts", "flip" };
    private static final int MAX_ROWS = 8000;
    private final float[][] rec = new float[MAX_ROWS][];
    private int rows = 0;

    // == Link ====================================================================
    private ServerSocket server;
    private volatile boolean closing = false;
    private volatile Conn conn;
    private volatile String serverStatus = "starting";

    private static class Line {
        final Conn from; final String text;
        Line(Conn from, String text) { this.from = from; this.text = text; }
    }
    private final ConcurrentLinkedQueue<Line> inbox = new ConcurrentLinkedQueue<>();

    /** Something to send, turned into text on the writer thread (a long test is a lot of text). */
    private interface Message { String text() throws JSONException; }

    /** One client: a reader (the server thread) and a writer thread, so a slow network never slows the loop. */
    private class Conn {
        final Socket socket;
        volatile long lastHeardNs = System.nanoTime();
        volatile boolean open = true;
        final LinkedBlockingQueue<Message> out = new LinkedBlockingQueue<>();

        Conn(Socket s) { socket = s; }

        void send(Message m) { if (open) out.add(m); }

        void close() {
            open = false;
            try { socket.close(); } catch (IOException ignored) { }
        }

        void serve() {
            Thread writer = new Thread(() -> {
                try (BufferedWriter w = new BufferedWriter(
                        new OutputStreamWriter(socket.getOutputStream(), StandardCharsets.UTF_8))) {
                    while (open) {
                        w.write(out.take().text());
                        w.write('\n');
                        w.flush();
                    }
                } catch (IOException | JSONException | InterruptedException e) {
                    close();
                }
            }, "TurretLink writer");
            writer.setDaemon(true);
            writer.start();
            try {
                socket.setTcpNoDelay(true);
                socket.setSoTimeout(3000);      // a client that vanished (Wi-Fi gone) must not block the next one
                BufferedReader r = new BufferedReader(
                        new InputStreamReader(socket.getInputStream(), StandardCharsets.UTF_8));
                String s;
                while (open && (s = r.readLine()) != null) {
                    lastHeardNs = System.nanoTime();
                    if (!s.contains("\"hb\"")) inbox.add(new Line(this, s));
                }
            } catch (IOException ignored) {
                // closed or timed out: the same as the client leaving
            } finally {
                close();
                writer.interrupt();
            }
        }
    }

    private void startServer() {
        Thread t = new Thread(() -> {
            try {
                server = new ServerSocket();
                server.setReuseAddress(true);
                server.bind(new InetSocketAddress(PORT));
                if (closing) server.close();
                serverStatus = "listening on " + PORT;
                while (!closing) {
                    Conn c = new Conn(server.accept());
                    conn = c;
                    c.serve();          // until it leaves: one client at a time
                    conn = null;
                }
            } catch (IOException e) {
                if (!closing) serverStatus = "LINK FAILED: " + e.getMessage();
            }
        }, "TurretLink server");
        t.setDaemon(true);
        t.start();
    }

    // == Opmode ==================================================================

    @Override
    public void initialize() {
        robot = new BiobuzzRobot(this);
        robot.initialize();
        shooter = robot.shooter;
        shooter.setFlywheelInhibited(true);
        shooter.idle();
        // The intake collects by itself after START: leave it (and its motors) out of this opmode.
        CommandScheduler.getInstance().unregisterSubsystem(robot.intake);
        if (!robot.restoreSavedPose()) robot.setStartPose(GFORCE_Teleop.HOME_POSE);
        shooter.setAlliance(robot.config.red);
        startServer();
    }

    @Override
    public void initialize_loop() {
        if (gamepad1.cross && !pCross) {
            shooter.homeTurret();
            status = "homed here";
        }
        pCross = gamepad1.cross;
        telemetry.addLine("THE TURRET MOVES BY ITSELF AFTER START");
        telemetry.addLine("Centre it by hand (backwards), Cross homes.  After START: Options disarms.");
        telemetry.addData("Status", "%s   link %s", status, serverStatus);
        telemetry.update();
    }

    @Override
    public void run() {
        dtMs = Math.min(loopTimer.milliseconds(), 200);
        loopTimer.reset();
        loopAvgMs += 0.05 * (dtMs - loopAvgMs);

        if (!started) {
            started = true;
            armed = true;
            status = "ARMED";
            shooter.holdTurretAt(shooter.getactualTurretRad());
        }
        robot.updatePose();     // the pose, as early as possible in the loop (if BiobuzzRobot.DRIVE_UPDATE_FIRST)
        // Options is checked before the turret power is sent, so it takes effect this loop.
        if (gamepad1.options && !pOptions) disarm("Options pressed");
        pOptions = gamepad1.options;

        super.run();        // the shooter reads the turret and sends its power

        if (gamepad1.cross && !pCross && !armed) rearm();
        pCross = gamepad1.cross;
        if (gamepad1.touchpad && !pTouch) robot.setStartPose(GFORCE_Teleop.HOME_POSE);
        pTouch = gamepad1.touchpad;

        Line l;
        while ((l = inbox.poll()) != null) if (l.from.open) handle(l);

        if (test != Test.NONE) runTest();
        else checkStall();
        drive();
        showTelemetry();

        // Pace the loop.  With DRIVE_UPDATE_FIRST the pose is read at the top of the next loop, right
        // after this sleep; otherwise update() reads it, so the sleep must come first.
        if (BiobuzzRobot.DRIVE_UPDATE_FIRST) robot.update();
        double left = loopMs - loopTimer.milliseconds();
        if (left > 0.5) sleep((long) left);
        if (!BiobuzzRobot.DRIVE_UPDATE_FIRST) robot.update();
    }

    @Override
    public void end() {
        closing = true;
        if (shooter != null) {
            shooter.setTurretOpenLoop(Double.NaN);
            shooter.setFlywheelInhibited(false);
        }
        Conn c = conn;
        if (c != null) c.close();
        try { if (server != null) server.close(); } catch (IOException ignored) { }
    }

    private void disarm(String why) {
        if (test != Test.NONE) endTest("DISARMED: " + why);
        armed = false;
        shooter.holdTurretAt(shooter.getactualTurretRad());
        shooter.setTurretOpenLoop(0);
        status = "DISARMED (" + why + "): Cross re-arms";
    }

    private void rearm() {
        armed = true;
        shooter.setTurretOpenLoop(Double.NaN);
        shooter.holdTurretAt(shooter.getactualTurretRad());
        stallSince = Double.NaN;
        status = "ARMED";
    }

    /** Pushing hard without moving: jammed, so let go. */
    private void checkStall() {
        double now = clock.seconds(), a = shooter.getactualTurretRad();
        if (!armed || Math.abs(shooter.getTurretPower()) < STALL_POWER) {
            stallSince = Double.NaN;
        } else if (Double.isNaN(stallSince) || Math.abs(a - stallAngle) > STALL_RAD) {
            stallSince = now;
            stallAngle = a;
        } else if (now - stallSince > STALL_S) {
            disarm("stalled");
        }
    }

    // Field-centric driving (sticks only).  Stopped during a stationary turret test.
    private double cmdA = 0, cmdL = 0;

    private void drive() {
        if (test != Test.NONE && test != Test.TRACK) {
            cmdA = cmdL = 0;
            robot.drive.stop();
            return;
        }
        double a = -gamepad1.left_stick_y, l = -gamepad1.left_stick_x, step = DRIVE_RAMP_PER_S * dtMs / 1000;
        double dA = a - cmdA, dL = l - cmdL, d = Math.hypot(dA, dL);
        // As in teleop: only speeding up and reversing are limited; letting go is not.
        boolean slowing = Math.hypot(a, l) <= Math.hypot(cmdA, cmdL) && a * cmdA + l * cmdL >= 0;
        if (!slowing && d > step) { dA *= step / d; dL *= step / d; }
        cmdA += dA;
        cmdL += dL;
        robot.drive.manual(ManualDrive.fieldCentric(cmdA, cmdL, -gamepad1.right_stick_x * 0.7,
                                                    robot.drive.pose().heading()));
    }

    // == Commands ================================================================

    private void handle(Line l) {
        long id = 0;
        try {
            JSONObject m = new JSONObject(l.text);
            id = m.optLong("id");
            String cmd = m.getString("cmd");
            switch (cmd) {
                case "status": reply(l.from, id, statusJson());   break;
                case "get":    reply(l.from, id, paramsJson());   break;
                case "set":    set(m.getJSONObject("values")); reply(l.from, id, paramsJson()); break;
                case "stop":
                    if (test != Test.NONE) endTest("stopped by the PC");
                    reply(l.from, id, statusJson());
                    break;
                case "step": case "sine": case "ramp": case "open": case "track":
                    startTest(cmd, m, l.from, id);
                    break;
                default: throw new IllegalArgumentException("unknown cmd " + cmd);
            }
        } catch (JSONException | IllegalArgumentException e) {
            final long fid = id;
            l.from.send(() -> new JSONObject().put("id", fid).put("ok", false)
                                              .put("error", String.valueOf(e.getMessage())).toString());
        }
    }

    private void reply(Conn to, long id, JSONObject result) {
        to.send(() -> new JSONObject().put("id", id).put("ok", true).put("result", result).toString());
    }

    private JSONObject statusJson() throws JSONException {
        return new JSONObject().put("armed", armed).put("status", status).put("test", test.toString())
                .put("actual_deg", Math.toDegrees(shooter.getactualTurretRad()))
                .put("target_deg", Math.toDegrees(shooter.getTurretTargetRad()))
                .put("min_deg", Math.toDegrees(minRad())).put("max_deg", Math.toDegrees(maxRad()))
                .put("volts", shooter.getBatteryVolts()).put("loop_ms", loopAvgMs)
                .put("params", paramsJson());
    }

    private JSONObject paramsJson() throws JSONException {
        ShooterSubsystem.TurretParams p = shooter.turretParams();
        return new JSONObject().put("KP", p.kp).put("KI", p.ki).put("KD", p.kd).put("KS", p.ks).put("KV", p.kv)
                .put("KV_TRANS", p.kvTrans).put("KV_LEAD", p.kvLead).put("LEAD_FILTER", p.leadFilter)
                .put("LATENCY_S", p.latencyS)
                .put("KS_RAMP_DEG", Math.toDegrees(p.ksRampRad)).put("I_ZONE_DEG", Math.toDegrees(p.iZoneRad))
                .put("I_MAX", p.iMaxPower).put("D_FILTER", p.dFilter).put("MAX_POWER", p.maxPower).put("NOMINAL_VOLTS", p.nominalVolts)
                .put("LOOP_MS", loopMs);
    }

    /** All or nothing: every name and range is checked before any value changes. */
    private void set(JSONObject v) throws JSONException {
        JSONArray names = v.names();
        if (names == null) return;
        for (int pass = 0; pass < 2; pass++) {
            for (int i = 0; i < names.length(); i++) {
                String n = names.getString(i);
                setOne(n, v.getDouble(n), pass == 1);
            }
        }
    }

    private void setOne(String n, double x, boolean apply) {
        ShooterSubsystem.TurretParams p = shooter.turretParams();
        switch (n) {
            case "KP":          check(n, x, 0, 10);     if (apply) p.kp = x; break;
            case "KI":          check(n, x, 0, 20);     if (apply) p.ki = x; break;
            case "KD":          check(n, x, 0, 1);      if (apply) p.kd = x; break;
            case "KS":          check(n, x, 0, 0.3);    if (apply) p.ks = x; break;
            case "KV":          check(n, x, 0, 1);      if (apply) p.kv = x; break;
            case "KV_TRANS":    check(n, x, 0, 2);      if (apply) p.kvTrans = x; break;
            case "KV_LEAD":     check(n, x, 0, 2);      if (apply) p.kvLead = x; break;
            case "LEAD_FILTER": check(n, x, 0.05, 1);   if (apply) p.leadFilter = x; break;
            case "LATENCY_S":   check(n, x, 0, 0.2);   if (apply) p.latencyS = x; break;
            case "KS_RAMP_DEG": check(n, x, 0, 45);     if (apply) p.ksRampRad = Math.toRadians(x); break;
            case "I_ZONE_DEG":  check(n, x, 0, 45);     if (apply) p.iZoneRad = Math.toRadians(x); break;
            case "I_MAX":       check(n, x, 0, 0.5);    if (apply) p.iMaxPower = x; break;
            case "D_FILTER":    check(n, x, 0.05, 1);   if (apply) p.dFilter = x; break;
            case "MAX_POWER":   check(n, x, 0.1, MAX_POWER); if (apply) p.maxPower = x; break;
            case "NOMINAL_VOLTS": check(n, x, 0, 14);   if (apply) p.nominalVolts = x; break;
            case "LOOP_MS":     check(n, x, 0, 60);     if (apply) loopMs = x; break;
            default: throw new IllegalArgumentException("unknown parameter " + n);
        }
    }

    private static double check(String what, double x, double lo, double hi) {
        if (!(x >= lo && x <= hi)) {        // also refuses NaN
            throw new IllegalArgumentException(what + " " + x + " is outside " + lo + ".." + hi);
        }
        return x;
    }

    // == Tests ===================================================================

    private static double minRad() { return ShooterSubsystem.turretMinRad() + LIMIT_MARGIN; }
    private static double maxRad() { return ShooterSubsystem.turretMaxRad() - LIMIT_MARGIN; }

    private static void checkAngle(double rad) {
        if (!(rad >= minRad() && rad <= maxRad())) {
            throw new IllegalArgumentException(String.format(Locale.US, "%.0f deg is outside the turret's safe range",
                                                             Math.toDegrees(rad)));
        }
    }

    private void startTest(String cmd, JSONObject m, Conn from, long id) throws JSONException {
        if (!armed)             throw new IllegalArgumentException("DISARMED: press Cross on the gamepad");
        if (test != Test.NONE)  throw new IllegalArgumentException("a test is already running");
        double a = shooter.getactualTurretRad();
        checkAngle(a);
        Test next;
        double secs, window;
        switch (cmd) {
            case "step": {
                JSONArray t = m.getJSONArray("targets");
                stepHold = check("hold", m.optDouble("hold", 1.0), 0.1, 5);
                if (t.length() == 0) throw new IllegalArgumentException("no targets");
                stepTargets = new double[t.length()];
                window = 0;
                for (int i = 0; i < stepTargets.length; i++) {
                    stepTargets[i] = Math.toRadians(t.getDouble(i));
                    checkAngle(stepTargets[i]);
                    window = Math.max(window, Math.abs(stepTargets[i] - a));
                }
                window += Math.toRadians(15);
                secs = stepHold * stepTargets.length;
                next = Test.STEP;
                break;
            }
            case "sine": {
                double amp = Math.toRadians(check("amp", m.getDouble("amp"), 1, 120));
                double f   = check("freq", m.getDouble("freq"), 0.05, 5);
                secs = m.getDouble("secs");
                check("peak rate", amp * 2 * Math.PI * f, 0, MAX_RATE);
                // Fades in over the first period, so it starts from rest.
                traj = t -> a + amp * Math.min(1, t * f) * Math.sin(2 * Math.PI * f * t);
                window = amp;
                next = Test.TRAJ;
                break;
            }
            case "ramp": {          // constant rate there and back, about the start: +amp, -amp, ...
                double amp  = Math.toRadians(check("amp", m.getDouble("amp"), 1, 120));
                double rate = check("rate", m.getDouble("rate"), 0.05, MAX_RATE);
                secs = m.getDouble("secs");
                traj = t -> {
                    double u = (t * rate / amp) % 4;        // triangle wave, 4 amps long
                    return a + amp * (u < 1 ? u : u < 3 ? 2 - u : u - 4);
                };
                window = amp;
                next = Test.TRAJ;
                break;
            }
            case "open":            // open loop: power going from u0 to u1
                openU0 = check("u0", m.getDouble("u0"), -MAX_POWER, MAX_POWER);
                openU1 = check("u1", m.optDouble("u1", openU0), -MAX_POWER, MAX_POWER);
                secs = m.getDouble("secs");
                window = Math.toRadians(check("window", m.optDouble("window", 30), 2, 90));
                next = Test.OPEN;
                break;
            default:
                secs = m.getDouble("secs");
                window = Double.NaN;
                next = Test.TRACK;
        }
        check("secs", secs, 0.05, next == Test.TRACK ? MAX_TRACK_S : MAX_TEST_S);
        if (next == Test.TRAJ) {
            checkAngle(a + window);
            checkAngle(a - window);
            window += Math.toRadians(20);
        }

        test = next;
        testConn = from;
        testId = id;
        testCenter = a;
        testWindow = window;
        testStart = clock.seconds();
        testEnd = testStart + secs;
        rows = 0;
        stallSince = Double.NaN;
        status = "running " + cmd;
        if (next == Test.TRACK) shooter.track();
        command(0);         // sent on the next loop
    }

    /** This loop's setpoint, t seconds into the test. */
    private void command(double t) {
        switch (test) {
            case STEP:
                shooter.holdTurretAt(stepTargets[Math.min(stepTargets.length - 1, (int) (t / stepHold))]);
                break;
            case TRAJ: {
                double h = 0.005;
                double rate = (traj.applyAsDouble(t + h) - traj.applyAsDouble(Math.max(0, t - h)))
                              / (t + h - Math.max(0, t - h));
                shooter.holdTurretAt(traj.applyAsDouble(t), Range.clip(rate, -MAX_RATE, MAX_RATE));
                break;
            }
            case OPEN:
                shooter.setTurretOpenLoop(openU0 + (openU1 - openU0) * Math.min(1, t / (testEnd - testStart)));
                break;
            default:        // TRACK: the shooter aims by itself
        }
    }

    private void runTest() {
        double now = clock.seconds(), t = now - testStart, a = shooter.getactualTurretRad();
        record(t);
        if (!testConn.open)                                                        endTest("client left");
        else if ((System.nanoTime() - testConn.lastHeardNs) / 1e9 > HEARTBEAT_S)   endTest("heartbeat lost");
        else if (test != Test.TRACK && Math.abs(a - testCenter) > testWindow) {
            if (test == Test.OPEN) endTest("window reached");       // the normal end of a burst
            else disarm("left the test window");
        }
        else if (test != Test.TRACK && (a < minRad() || a > maxRad()))             endTest("near a soft limit");
        else if (now >= testEnd)                                                   endTest("done");
        else {
            checkStall();
            if (test != Test.NONE) command(t);
        }
    }

    private void record(double t) {
        if (rows >= MAX_ROWS) return;
        Velocity v = robot.drive.velocity();
        rec[rows++] = new float[] {
                (float) t, (float) dtMs,
                (float) Math.toDegrees(shooter.getTurretTargetRad()), (float) Math.toDegrees(shooter.getactualTurretRad()),
                (float) shooter.getTurretPower(), (float) shooter.getTurretPTerm(), (float) shooter.getTurretITerm(),
                (float) shooter.getTurretDTerm(), (float) shooter.getTurretKsTerm(), (float) shooter.getTurretFfTerm(),
                (float) shooter.getTurretTransRate(), (float) shooter.getTurretRotRate(),
                (float) v.omega, (float) v.vx, (float) v.vy,
                (float) robot.drive.pose().x(), (float) robot.drive.pose().y(),
                (float) Math.toDegrees(robot.drive.pose().heading()),
                (float) shooter.getBatteryVolts(), shooter.isTurretFlipping() ? 1 : 0 };
    }

    /** Hold the turret (a finished step stays on its target) and send the recording. */
    private void endTest(String why) {
        boolean keepTarget = test == Test.STEP && "done".equals(why);
        test = Test.NONE;
        shooter.setTurretOpenLoop(Double.NaN);
        if (!keepTarget) shooter.holdTurretAt(shooter.getactualTurretRad());
        status = (armed ? "ARMED: " : "") + why;

        final float[][] data = java.util.Arrays.copyOf(rec, rows);
        final long id = testId;
        testConn.send(() -> {
            StringBuilder sb = new StringBuilder(data.length * 120 + 200);
            sb.append("{\"id\":").append(id).append(",\"ok\":true,\"result\":{\"end\":")
              .append(JSONObject.quote(why)).append(",\"cols\":").append(new JSONArray(java.util.Arrays.asList(COLS)))
              .append(",\"rows\":[");
            for (int i = 0; i < data.length; i++) {
                sb.append(i == 0 ? "[" : ",[");
                for (int k = 0; k < data[i].length; k++) {
                    float x = data[i][k];
                    if (k > 0) sb.append(',');
                    sb.append(Float.isNaN(x) || Float.isInfinite(x) ? "0" : Float.toString(x));
                }
                sb.append(']');
            }
            return sb.append("]}}").toString();
        });
    }

    private void showTelemetry() {
        telemetry.addData("Link", "%s  %s", armed ? "ARMED" : "DISARMED", conn != null ? "PC connected" : serverStatus);
        telemetry.addData("Status", "%s", status);
        telemetry.addData("Turret", "T %.1f A %.1f deg  pwr %.2f", Math.toDegrees(shooter.getTurretTargetRad()),
                Math.toDegrees(shooter.getactualTurretRad()), shooter.getTurretPower());
        ShooterSubsystem.TurretParams p = shooter.turretParams();
        telemetry.addData("Gains", "Kp %.3f Ki %.3f Kd %.3f Ks %.3f Kv %.3f", p.kp, p.ki, p.kd, p.ks, p.kv);
        telemetry.addData("Cycle", "%.1f ms", loopAvgMs);
        telemetry.addLine("Options DISARM   Cross re-arm   Touchpad home pose");
        telemetry.update();
    }
}
