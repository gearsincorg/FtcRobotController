package org.firstinspires.ftc.teamcode.util;

import android.content.Context;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.teamcode.paths.AutoRoutine;
import org.firstinspires.ftc.teamcode.plan.AutoPlan;
import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

import java.io.InputStream;
import java.io.OutputStream;
import java.util.ArrayList;
import java.util.List;
import java.util.Properties;

/**
 * On-screen setup menu for the autonomous, run during init on the Driver Station.
 * Gamepad 1 D-pad: up/down choose an item, left/right change it.  Every change is saved to a
 * file on the Control Hub so the settings survive a restart (and teleop can read the alliance).
 */
public class AutoConfig {

    public static final int MAX_DELAY_SEC = 15;

    private static final String FILE_NAME = "GFORCE_auto.properties";
    public static final int MIN_CAMERA = 1, MAX_CAMERA = 50;   // camera exposure (ms) and gain range
    private static final int ITEMS = 6;     // alliance, delay, path, use turret, camera exposure, camera gain

    // Settings
    public boolean       red      = true;
    public int           delaySec = 0;
    public AutoRoutine   routine  = AutoRoutine.values()[0];
    // true: run the family's turret paths.  false: run its _NT (no turret, robot-only goal pointing) paths.
    public boolean       useTurret = true;
    // Camera manual exposure (ms) and gain for auto, 1..50 (used when MANUAL_EXPOSURE is on).
    public int           cameraExposure = clamp(VisionSubsystem.EXPOSURE_MS, MIN_CAMERA, MAX_CAMERA);
    public int           cameraGain     = clamp(VisionSubsystem.GAIN, MIN_CAMERA, MAX_CAMERA);
    // Step mode (testing only): pause after each path until gamepad 1 Cross is pressed.
    // DISABLED: no menu item turns it on, so it is always off.  To bring it back, add a menu item that toggles it.
    // Never saved, so it is off every time the opmode starts and can't be left on for a match.
    public boolean       stepMode = false;
    // A plan from /sdcard/FIRST/auto_plans/ (made with tools/planner, pushed with tools/plan_push.py).
    // null: run `routine` instead.  `plan` is the loaded and checked plan, null if it failed (planError says why).
    public String        planName = null;
    public AutoPlan      plan = null;
    public String        planError = null;

    private List<String> planNames = new ArrayList<>();
    private final OpMode opMode;
    private Context context;
    private int  item;
    private boolean lastUp, lastDown, lastLeft, lastRight;

    public AutoConfig(OpMode opMode) {
        this.opMode = opMode;
    }

    /** Load the saved settings (defaults if there are none). */
    public void initialize() {
        context = opMode.hardwareMap.appContext;
        item = 0;
        load();
        refreshPlans();
    }

    /** True when the menu has a plan selected (the plan, not `routine`, runs at START). */
    public boolean usingPlan() { return planName != null; }

    /** Re-read the plan folder (a plan may have been pushed since) and load the selected plan. */
    private void refreshPlans() {
        planNames = AutoPlan.listNames();
        plan = null;
        planError = null;
        if (planName == null) return;
        if (!planNames.contains(planName)) {
            planError = "plan '" + planName + "' not found on the hub";
            return;
        }
        try {
            plan = AutoPlan.load(planName);
        } catch (Exception e) {
            planError = e.getMessage();
        }
    }

    /** The Path menu entries: every generated routine, then every plan on the hub. */
    private void changePath(int dir) {
        refreshPlans();
        int routines = AutoRoutine.values().length;
        int current = planName == null ? routine.ordinal()
                                       : routines + Math.max(0, planNames.indexOf(planName));
        int next = wrap(current + dir, routines + planNames.size());
        if (next < routines) {
            routine = AutoRoutine.values()[next];
            planName = null;
        } else {
            planName = planNames.get(next - routines);
        }
        refreshPlans();
    }

    /** Call every init loop: handles the D-pad and shows the menu (caller does telemetry.update()). */
    public void runMenu() {
        boolean up = opMode.gamepad1.dpad_up, down = opMode.gamepad1.dpad_down;
        boolean left = opMode.gamepad1.dpad_left, right = opMode.gamepad1.dpad_right;

        if (down && !lastDown)    item = (item + 1) % ITEMS;
        else if (up && !lastUp)   item = (item + ITEMS - 1) % ITEMS;
        else if (right && !lastRight) { change(+1); save(); }
        else if (left && !lastLeft)   { change(-1); save(); }

        lastUp = up; lastDown = down; lastLeft = left; lastRight = right;
        show();
    }

    private void change(int dir) {
        switch (item) {
            case 0: red = !red; break;
            case 1: delaySec = clamp(delaySec + dir, 0, MAX_DELAY_SEC); break;
            case 2: changePath(dir); break;
            case 3: useTurret = !useTurret; break;
            case 4: cameraExposure = clamp(cameraExposure + dir, MIN_CAMERA, MAX_CAMERA); break;
            case 5: cameraGain = clamp(cameraGain + dir, MIN_CAMERA, MAX_CAMERA); break;
        }
    }

    private void show() {
        opMode.telemetry.addLine("AUTO SETUP  (D-pad: up/down = item, left/right = change)");
        line(0, "Alliance",    red ? "RED" : "BLUE");
        line(1, "Start delay", delaySec + " s");
        line(2, "Path",        planName != null ? "PLAN " + planName : routine.label);
        line(3, "Use turret",  useTurret ? "TRUE" : "FALSE");
        line(4, "Camera exposure", cameraExposure + " ms");
        line(5, "Camera gain",     Integer.toString(cameraGain));
        if (planName != null) {
            if (plan == null) {
                opMode.telemetry.addLine("   PLAN ERROR: " + planError);
            } else {
                opMode.telemetry.addLine(String.format("   %d blocks, start (%.0f, %.0f, %.0f deg), %s", plan.blockCount,
                        plan.startPose.x(), plan.startPose.y(), Math.toDegrees(plan.startPose.heading()), plan.pointsInfo));
                for (String w : plan.warnings) opMode.telemetry.addLine("   WARNING: " + w);
            }
        } else if (!routine.hasVersion(useTurret)) {
            opMode.telemetry.addLine("   (no " + (useTurret ? "turret" : "no-turret") + " version of this path: running the "
                    + (useTurret ? "no-turret" : "turret") + " one)");
        }
    }

    private void line(int index, String name, String value) {
        opMode.telemetry.addData((item == index ? "> " : "   ") + name, value);
    }

    // == Saving ==============================================================
    public void save() {
        try (OutputStream out = context.openFileOutput(FILE_NAME, Context.MODE_PRIVATE)) {
            Properties p = new Properties();
            p.setProperty("red", Boolean.toString(red));
            p.setProperty("delaySec", Integer.toString(delaySec));
            p.setProperty("routine", routine.name());
            if (planName != null) p.setProperty("plan", planName);
            p.setProperty("useTurret", Boolean.toString(useTurret));
            p.setProperty("cameraExposure", Integer.toString(cameraExposure));
            p.setProperty("cameraGain", Integer.toString(cameraGain));
            p.store(out, "G-FORCE auto setup");
        } catch (Exception e) {
            opMode.telemetry.addData("Auto setup", "save failed: " + e);
        }
    }

    private void load() {
        try (InputStream in = context.openFileInput(FILE_NAME)) {
            Properties p = new Properties();
            p.load(in);
            red      = Boolean.parseBoolean(p.getProperty("red", "true"));
            delaySec = clamp(parseInt(p.getProperty("delaySec"), 0), 0, MAX_DELAY_SEC);
            // Older saved files have "noTurret" (the opposite): use it if there is no "useTurret" yet.
            String use = p.getProperty("useTurret");
            useTurret = use != null ? Boolean.parseBoolean(use)
                                    : !Boolean.parseBoolean(p.getProperty("noTurret", "false"));
            cameraExposure = clamp(parseInt(p.getProperty("cameraExposure"), cameraExposure), MIN_CAMERA, MAX_CAMERA);
            cameraGain     = clamp(parseInt(p.getProperty("cameraGain"), cameraGain), MIN_CAMERA, MAX_CAMERA);
            routine  = parseEnum(AutoRoutine.class, p.getProperty("routine"), AutoRoutine.values()[0]);
            planName = p.getProperty("plan");
        } catch (Exception e) {
            // No file yet (or unreadable): keep the defaults.
        }
    }

    private static int parseInt(String s, int fallback) {
        try { return Integer.parseInt(s.trim()); } catch (Exception e) { return fallback; }
    }

    private static <E extends Enum<E>> E parseEnum(Class<E> type, String s, E fallback) {
        try { return Enum.valueOf(type, s.trim()); } catch (Exception e) { return fallback; }
    }

    private static int clamp(int v, int lo, int hi) { return Math.max(lo, Math.min(hi, v)); }
    private static int wrap(int v, int n)           { return (v % n + n) % n; }
}
