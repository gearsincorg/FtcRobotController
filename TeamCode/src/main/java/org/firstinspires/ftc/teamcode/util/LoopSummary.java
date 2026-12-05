package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.text.SimpleDateFormat;
import java.util.Arrays;
import java.util.Date;
import java.util.Locale;

/**
 * A short loop-time summary of one opmode run, for when the per-loop shooter log is off (2026-12-04).
 * Per loop it only adds a few numbers to running totals (no file work, no allocation); write() makes
 * one small text file at the end of the run: /sdcard/FIRST/shooter_log/<OpMode>_<yyyyMMdd-HHmmss>.summary.txt
 * (key = value lines).  `python tools/shotlog.py` pulls and prints them (tools/logs/*.summary.txt).
 *
 * Contents: loop mean / median / p90 / p99 / worst and how many loops were over 40 / 60 / 100 ms, the same
 * phase split the log has (LoopProfiler: scheduler with shooter / intake / vision, drive, telemetry,
 * the hub reads and writes inside them), and the hub health at the start and end (HubHealth: CPU
 * temperature, clock, garbage collections, camera fps).  Fed by BiobuzzRobot.update() every loop of the run.
 */
public class LoopSummary {
    private static final String FOLDER = "shooter_log";
    private static final int    MAX_FILES = 40;
    private static final int    BUCKETS = 200;   // 1 ms histogram of the loop time, the last bucket is "200 ms or more"

    private final OpMode opMode;
    private final HubHealth health;
    private final String stamp = new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(new Date());

    private final long[] hist = new long[BUCKETS + 1];
    private long loops = 0, over40 = 0, over60 = 0, over100 = 0;
    private long lastNs = 0, firstNs = 0;
    private double worstMs = 0, sumMs = 0;
    private final LoopProfiler.Phase[] phases = LoopProfiler.Phase.values();
    private final double[] phaseSum = new double[LoopProfiler.Phase.values().length];

    private double cpuStart = Double.NaN, cpuEnd = -1, cpuMax = -1, mhzMin = Double.MAX_VALUE;
    private double gcStart = Double.NaN, gcEnd = -1, gcMsStart = Double.NaN, gcMsEnd = -1, fpsSum = 0;
    private long fpsN = 0;
    private boolean written = false;

    public LoopSummary(OpMode opMode, HubHealth health) {
        this.opMode = opMode;
        this.health = health;
    }

    /** Call once per loop, after the subsystems ran and before LoopProfiler.reset(). */
    public void record() {
        long now = System.nanoTime();
        if (lastNs != 0) {
            double dt = (now - lastNs) / 1e6;
            loops++;
            sumMs += dt;
            worstMs = Math.max(worstMs, dt);
            hist[(int) Math.min(BUCKETS, dt)]++;
            if (dt > 40) over40++;
            if (dt > 60) over60++;
            if (dt > 100) over100++;
            for (int i = 0; i < phases.length; i++) phaseSum[i] += LoopProfiler.get(phases[i]);
            sampleHealth();
        } else {
            firstNs = now;
        }
        lastNs = now;
    }

    private void sampleHealth() {
        double c = health.cpuC(), m = health.cpuMhz(), g = health.gcCount(), gm = health.gcMs(), f = health.camFps();
        if (c > 0) {
            if (Double.isNaN(cpuStart)) cpuStart = c;
            cpuEnd = c;
            cpuMax = Math.max(cpuMax, c);
        }
        if (m > 0) mhzMin = Math.min(mhzMin, m);
        if (g >= 0) {
            if (Double.isNaN(gcStart)) { gcStart = g; gcMsStart = gm; }
            gcEnd = g;
            gcMsEnd = gm;
        }
        if (f >= 0) {
            fpsSum += f;
            fpsN++;
        }
    }

    private double percentile(double p) {
        long target = (long) Math.ceil(loops * p), seen = 0;
        for (int i = 0; i <= BUCKETS; i++) {
            seen += hist[i];
            if (seen >= target) return i;
        }
        return BUCKETS;
    }

    private double phaseMean(LoopProfiler.Phase p) {
        return loops == 0 ? 0 : phaseSum[p.ordinal()] / loops;
    }

    /** Write the file (once; later calls do nothing).  Skips a run with fewer than 20 loops (an opmode stopped in init). */
    public void write() {
        if (written || loops < 20) return;
        written = true;
        try {
            File dir = new File(AppUtil.FIRST_FOLDER, FOLDER);
            if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("can't create " + dir);
            File file = new File(dir, opMode.getClass().getSimpleName() + "_" + stamp + ".summary.txt");
            try (BufferedWriter out = new BufferedWriter(new FileWriter(file))) {
                String s = String.format(Locale.US,
                        "opmode = %s\nloops = %d\nduration_s = %.1f\n"
                        + "loop_mean_ms = %.1f\nloop_p50_ms = %.0f\nloop_p90_ms = %.0f\nloop_p99_ms = %.0f\nloop_worst_ms = %.1f\n"
                        + "loops_over_40ms = %d\nloops_over_60ms = %d\nloops_over_100ms = %d\n"
                        + "sched_ms = %.1f\nshooter_ms = %.1f\nintake_ms = %.1f\nvision_ms = %.1f\ndrive_ms = %.1f\ntel_ms = %.1f\n"
                        + "sh_read_ms = %.1f\nsh_out_ms = %.1f\nin_read_ms = %.1f\nin_out_ms = %.1f\n"
                        + "cpu_c_start = %.1f\ncpu_c_end = %.1f\ncpu_c_max = %.1f\ncpu_mhz_min = %.0f\n"
                        + "gc_count = %.0f\ngc_ms = %.0f\ncam_fps_mean = %.1f\n",
                        opMode.getClass().getSimpleName(), loops, (lastNs - firstNs) / 1e9,
                        sumMs / loops, percentile(0.5), percentile(0.9), percentile(0.99), worstMs,
                        over40, over60, over100,
                        phaseMean(LoopProfiler.Phase.SCHED), phaseMean(LoopProfiler.Phase.SHOOTER),
                        phaseMean(LoopProfiler.Phase.INTAKE), phaseMean(LoopProfiler.Phase.VISION),
                        phaseMean(LoopProfiler.Phase.DRIVE), phaseMean(LoopProfiler.Phase.TELEM),
                        phaseMean(LoopProfiler.Phase.SH_READ), phaseMean(LoopProfiler.Phase.SH_OUT),
                        phaseMean(LoopProfiler.Phase.IN_READ), phaseMean(LoopProfiler.Phase.IN_OUT),
                        Double.isNaN(cpuStart) ? -1 : cpuStart, cpuEnd, cpuMax, mhzMin == Double.MAX_VALUE ? -1 : mhzMin,
                        Double.isNaN(gcStart) ? -1 : gcEnd - gcStart, Double.isNaN(gcMsStart) ? -1 : gcMsEnd - gcMsStart,
                        fpsN == 0 ? -1 : fpsSum / fpsN);
                out.write(s);
            }
            prune(dir);
        } catch (IOException e) {
            // never stop the robot over a summary
        }
    }

    private static void prune(File dir) {
        File[] files = dir.listFiles((d, name) -> name.endsWith(".summary.txt"));
        if (files == null || files.length <= MAX_FILES) return;
        Arrays.sort(files, (a, c) -> Long.compare(a.lastModified(), c.lastModified()));
        for (int i = 0; i < files.length - MAX_FILES; i++) files[i].delete();
    }
}
