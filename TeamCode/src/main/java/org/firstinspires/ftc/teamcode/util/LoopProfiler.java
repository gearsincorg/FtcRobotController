package org.firstinspires.ftc.teamcode.util;

/**
 * Where the loop's time goes (2026-12-04, for the slow-loop hunt).  Each phase adds the milliseconds it
 * took this loop with add(phase, startNs); ShooterLog writes them in its row (sched_ms ... tel_ms) and
 * calls reset() after.  A phase costs two System.nanoTime() calls, so this is always on.
 *
 * SCHED is the whole CommandScheduler.run() (it contains the subsystem periodic()s, the bulk read and
 * every command), so the commands and the rest of the scheduler are SCHED minus the others.  TELEM
 * is the telemetry update, which happens after the log row, so each row shows the PREVIOUS loop's
 * (set(), not added up; reset() leaves it).  Whatever the phases don't add up to (dt_ms minus all of them,
 * minus log_ms) is time outside our code: waiting on the hub, the system, garbage collection.
 * Static because the subsystems have no reference to the robot; one opmode runs at a time.
 */
public final class LoopProfiler {
    private LoopProfiler() {}

    public enum Phase {
        SCHED, DRIVE, SHOOTER, INTAKE, VISION, TELEM,
        // finer: the hub reads and writes inside the shooter and intake periodic()s
        SH_READ, SH_OUT, IN_READ, IN_OUT
    }

    private static final double[] ms = new double[Phase.values().length];

    /** Add the time since startNs (System.nanoTime()) to this phase. */
    public static void add(Phase p, long startNs) {
        ms[p.ordinal()] += (System.nanoTime() - startNs) / 1e6;
    }

    /** Record the time since startNs as this phase's value (replacing it). */
    public static void set(Phase p, long startNs) {
        ms[p.ordinal()] = (System.nanoTime() - startNs) / 1e6;
    }

    public static double get(Phase p) {
        return ms[p.ordinal()];
    }

    /** Start the next loop's totals (TELEM keeps the last loop's value until it is set again). */
    public static void reset() {
        for (Phase p : Phase.values()) if (p != Phase.TELEM) ms[p.ordinal()] = 0;
    }
}
