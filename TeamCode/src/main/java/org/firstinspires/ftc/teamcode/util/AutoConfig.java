package org.firstinspires.ftc.teamcode.util;

import android.content.Context;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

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

    public static final int MAX_DELAY_SEC = 30;

    private static final String FILE_NAME = "GFORCE_auto.properties";
    public static final int MIN_CAMERA = 1, MAX_CAMERA = 50;   // camera exposure (ms) and gain range
    private static final int ITEMS = 7;     // alliance, delay, path, park, use turret, camera exposure, camera gain

    // Settings
    public boolean       red      = true;
    public int           delaySec = 0;
    // Whether the turret hardware is in use.  Kept for code that must cope with failed hardware (it no longer
    // selects anything: the old _NT path families are gone).
    public boolean       useTurret = true;
    // Camera manual exposure (ms) and gain for auto, 1..50 (used when MANUAL_EXPOSURE is on).
    public int           cameraExposure = clamp(VisionSubsystem.EXPOSURE_MS, MIN_CAMERA, MAX_CAMERA);
    public int           cameraGain     = clamp(VisionSubsystem.GAIN, MIN_CAMERA, MAX_CAMERA);
    // A plan from /sdcard/FIRST/auto_plans/ (made with tools/planner, pushed with tools/plan_push.py).
    // null: NO PLAN (auto does nothing).  `plan` is the loaded and checked plan, null if it failed (planError says why).
    public String        planName = null;
    public AutoPlan      plan = null;
    public String        planError = null;
    // Park side for a plan that comes as a -L / -R pair (e.g. Loading-T2-3-L and Loading-T2-3-R): the Path
    // menu shows the pair once and this picks which of the two runs.  Ignored for a plan with no twin.
    public boolean       parkLeft = true;

    private List<String> planNames = new ArrayList<>();
    private List<PathEntry> entries = new ArrayList<>();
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

    /** True when the menu has a plan selected (it runs at START). */
    public boolean usingPlan() { return planName != null; }

    /** One Path menu entry: a plan on its own, or a -L / -R pair shown once (park picks the side). */
    private static class PathEntry {
        String label, left, right, single;
        boolean isPair() { return left != null && right != null; }
        boolean has(String name) { return name != null && (name.equals(left) || name.equals(right) || name.equals(single)); }
        String pick(boolean parkLeft) { return isPair() ? (parkLeft ? left : right) : single; }
    }

    /** The plan names grouped: a name ending -L or -R (or _L / _R) whose twin is also on the hub is one entry. */
    private static List<PathEntry> group(List<String> names) {
        List<PathEntry> out = new ArrayList<>();
        java.util.Map<String, PathEntry> pairs = new java.util.HashMap<>();
        for (String n : names) {
            String base = lrBase(n);
            if (base != null) {
                String twin = base + n.charAt(base.length()) + (Character.toUpperCase(n.charAt(n.length() - 1)) == 'L' ? "R" : "L");
                String key = base.toLowerCase();
                if (containsIgnoreCase(names, twin)) {
                    PathEntry e = pairs.get(key);
                    if (e == null) {
                        e = new PathEntry();
                        e.label = base;
                        pairs.put(key, e);
                        out.add(e);
                    }
                    if (Character.toUpperCase(n.charAt(n.length() - 1)) == 'L') e.left = n; else e.right = n;
                    continue;
                }
            }
            PathEntry e = new PathEntry();
            e.label = n;
            e.single = n;
            out.add(e);
        }
        return out;
    }

    /** "Loading-T2-3" for "Loading-T2-3-L" / "Loading-T2-3_R"; null if the name has no L/R ending. */
    private static String lrBase(String name) {
        int n = name.length();
        if (n < 3) return null;
        char sep = name.charAt(n - 2), side = Character.toUpperCase(name.charAt(n - 1));
        if ((sep != '-' && sep != '_') || (side != 'L' && side != 'R')) return null;
        return name.substring(0, n - 2);
    }

    private static boolean containsIgnoreCase(List<String> names, String s) {
        for (String n : names) if (n.equalsIgnoreCase(s)) return true;
        return false;
    }

    private int entryIndex() {
        for (int i = 0; i < entries.size(); i++) if (entries.get(i).has(planName)) return i;
        return -1;
    }

    /** Re-read the plan folder (a plan may have been pushed since) and load the selected plan. */
    private void refreshPlans() {
        planNames = AutoPlan.listNames();
        entries = group(planNames);
        // The selected plan's own name says the side when it is one of a pair.
        int i = entryIndex();
        if (i >= 0 && entries.get(i).isPair()) parkLeft = planName.equals(entries.get(i).left);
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

    /** The Path menu entries: NO PLAN, then every plan on the hub, a -L / -R pair once. */
    private void changePath(int dir) {
        refreshPlans();
        boolean keepLeft = parkLeft;
        int current = planName == null ? 0 : 1 + Math.max(0, entryIndex());
        int next = wrap(current + dir, 1 + entries.size());
        planName = next == 0 ? null : entries.get(next - 1).pick(keepLeft);
        parkLeft = keepLeft;    // the park choice carries over to the next pair
        refreshPlans();
    }

    /** Park left / right: switches between the two plans of a pair; does nothing for a plan with no twin. */
    private void changePark() {
        parkLeft = !parkLeft;   // (entries are current: refreshPlans() would put the old side back from planName)
        int i = entryIndex();
        if (i >= 0 && entries.get(i).isPair()) {
            planName = entries.get(i).pick(parkLeft);
            refreshPlans();
        }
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
            case 3: changePark(); break;
            case 4: useTurret = !useTurret; break;
            case 5: cameraExposure = clamp(cameraExposure + dir, MIN_CAMERA, MAX_CAMERA); break;
            case 6: cameraGain = clamp(cameraGain + dir, MIN_CAMERA, MAX_CAMERA); break;
        }
    }

    private void show() {
        line(0, "Alliance",    red ? "RED" : "BLUE");
        line(1, "Start delay", delaySec + " s");
        int ei = planName == null ? -1 : entryIndex();
        boolean pair = ei >= 0 && entries.get(ei).isPair();
        line(2, "Path",        planName == null ? "NO PLAN"
                               : (pair ? entries.get(ei).label + " (L/R)" : planName));
        line(3, "Park",        (parkLeft ? "LEFT" : "RIGHT")
                               + (pair ? "  (" + planName + ")" : "  (not used: this plan has no L/R)"));
        line(4, "Use turret",  useTurret ? "TRUE" : "FALSE");
        line(5, "Camera exposure", cameraExposure + " ms");
        line(6, "Camera gain",     Integer.toString(cameraGain));
        if (planName != null) {
            // (The blocks / start pose / points line was dropped 2026-12-26 to keep the init screen short.)
            if (plan == null) {
                opMode.telemetry.addLine("   PLAN ERROR: " + planError);
            } else {
                for (String w : plan.warnings) opMode.telemetry.addLine("   WARNING: " + w);
            }
        } else {
            opMode.telemetry.addLine("   NO PLAN: auto will do nothing (pick one with D-pad left/right)");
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
            if (planName != null) p.setProperty("plan", planName);
            p.setProperty("parkLeft", Boolean.toString(parkLeft));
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
            planName = p.getProperty("plan");
            parkLeft = Boolean.parseBoolean(p.getProperty("parkLeft", "true"));
        } catch (Exception e) {
            // No file yet (or unreadable): keep the defaults.
        }
    }

    private static int parseInt(String s, int fallback) {
        try { return Integer.parseInt(s.trim()); } catch (Exception e) { return fallback; }
    }

    private static int clamp(int v, int lo, int hi) { return Math.max(lo, Math.min(hi, v)); }
    private static int wrap(int v, int n)           { return (v % n + n) % n; }
}
