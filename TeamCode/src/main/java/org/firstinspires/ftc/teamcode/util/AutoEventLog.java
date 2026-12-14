package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Date;
import java.util.List;
import java.util.Locale;

/**
 * Match-safe auto event log (2026-12-14, goal planner phase 1; NOT yet run on the robot).
 *
 * One line per plan event, kept in memory during the run and written to ONE small text file at the end
 * (end() of the opmode, however it ends), so it costs no file work in the loop and is safe to leave on in
 * matches, whatever BiobuzzRobot.SHOOTER_LOG is.  Made for the early flower stops seen at a competition.
 *
 *   /sdcard/FIRST/auto_events/<OpMode>_<yyyyMMdd-HHmmss>.events.csv   (the newest MAX_FILES are kept)
 *
 * CSV columns: t_s,event,label,how,ms,x,y,h,tx,ty,th,err_in,note
 *   t_s      seconds since the plan started (START, before any menu delay)
 *   event    plan / goto / hive
 *   label    goto: the leg's label (point name); hive: "check"; plan: the plan name
 *   how      goto: arrived / stopped (untilStopped) / timed out / already there; hive: up / tipped
 *   ms       goto: how long it ran
 *   x,y,h    pose when it ended (h in degrees)
 *   tx,ty,th goto: its target (the last leg's end pose)
 *   err_in   goto: distance from the stop pose to the target (in)
 *   note     "pulsed" when the stop was pulse-braked; hive: the tilt in degrees
 *
 * `python tools/shotlog.py --events` pulls and prints them (tools/logs/*.events.csv).
 */
public class AutoEventLog {
    // == AUTO_EVENT_LOG ============================================== Match: true
    // true:  every auto run leaves an .events.csv (a few hundred bytes, written once at the end)
    // false: nothing is kept or written
    public static final boolean AUTO_EVENT_LOG = true;

    private static final String FOLDER = "auto_events";
    private static final int    MAX_FILES = 60;
    private static final int    MAX_LINES = 400;   // a 30 s auto has a few dozen; a cap so a bug can't grow it
    private static final String HEADER = "t_s,event,label,how,ms,x,y,h,tx,ty,th,err_in,note";

    private final OpMode opMode;
    private final String stamp = new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(new Date());
    private final List<String> lines = new ArrayList<>();
    private long startMs = -1;
    private boolean written = false;

    public AutoEventLog(OpMode opMode) {
        this.opMode = opMode;
    }

    /** The plan has started (t = 0). */
    public void planStart(String planName, double x, double y, double hDeg) {
        startMs = System.currentTimeMillis();
        add(String.format(Locale.US, "%.2f,plan,%s,start,,%.1f,%.1f,%.0f,,,,,", 0.0, clean(planName), x, y, hDeg));
    }

    /** A goto (or path) ended. */
    public void gotoEnd(String label, String how, long ms, double x, double y, double hDeg,
                        double tx, double ty, double thDeg, boolean pulsed) {
        add(String.format(Locale.US, "%.2f,goto,%s,%s,%d,%.1f,%.1f,%.0f,%.1f,%.1f,%.0f,%.1f,%s",
                t(), clean(label), how, ms, x, y, hDeg, tx, ty, thDeg,
                Math.hypot(tx - x, ty - y), pulsed ? "pulsed" : ""));
    }

    /** A checkHive block decided. */
    public void hiveCheck(boolean up, double tiltDeg, double x, double y, double hDeg) {
        add(String.format(Locale.US, "%.2f,hive,check,%s,,%.1f,%.1f,%.0f,,,,,tilt %.1f",
                t(), up ? "up" : "tipped", x, y, hDeg, tiltDeg));
    }

    private double t() {
        return startMs < 0 ? 0 : (System.currentTimeMillis() - startMs) / 1000.0;
    }

    private void add(String line) {
        if (AUTO_EVENT_LOG && lines.size() < MAX_LINES) lines.add(line);
    }

    private static String clean(String s) {
        return s == null ? "" : s.replace(',', ' ').replace('\n', ' ');
    }

    /** Write the file (once; later calls do nothing).  Nothing is written if the plan never started. */
    public void write() {
        if (written || !AUTO_EVENT_LOG || lines.isEmpty()) return;
        written = true;
        try {
            File dir = new File(AppUtil.FIRST_FOLDER, FOLDER);
            if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("can't create " + dir);
            File file = new File(dir, opMode.getClass().getSimpleName() + "_" + stamp + ".events.csv");
            try (BufferedWriter out = new BufferedWriter(new FileWriter(file))) {
                out.write(HEADER);
                out.write('\n');
                for (String l : lines) {
                    out.write(l);
                    out.write('\n');
                }
                out.write(String.format(Locale.US, "%.2f,plan,end,,,,,,,,,,\n", t()));
            }
            prune(dir);
        } catch (IOException e) {
            // never stop the robot over a log
        }
    }

    private static void prune(File dir) {
        File[] files = dir.listFiles((d, name) -> name.endsWith(".events.csv"));
        if (files == null || files.length <= MAX_FILES) return;
        Arrays.sort(files, (a, c) -> Long.compare(a.lastModified(), c.lastModified()));
        for (int i = 0; i < files.length - MAX_FILES; i++) files[i].delete();
    }
}
