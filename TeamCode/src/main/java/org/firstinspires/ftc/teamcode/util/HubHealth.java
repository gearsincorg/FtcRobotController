package org.firstinspires.ftc.teamcode.util;

import android.os.Debug;

import org.firstinspires.ftc.teamcode.subsystems.VisionSubsystem;

import java.io.BufferedReader;
import java.io.FileReader;

/**
 * Hub health, read once a second on a background thread so the robot loop never waits on a file read
 * (2026-12-04, for the slow-loop hunt): CPU temperature, CPU clock, garbage-collection count and time,
 * camera frame rate.  The loop only copies the latest values (volatile).  A value that can't be read
 * (a permission or missing file) is -1.  The thread starts at the first poke() and ends by itself when
 * poke() hasn't been called for IDLE_EXIT_MS (the opmode ended), so nothing needs stopping.
 */
public class HubHealth {
    private static final long PERIOD_MS = 1000;
    private static final long IDLE_EXIT_MS = 3000;
    private static final String TEMP = "/sys/class/thermal/thermal_zone0/temp";
    private static final String FREQ = "/sys/devices/system/cpu/cpu0/cpufreq/scaling_cur_freq";

    private volatile double cpuC = -1, cpuMhz = -1, gcCount = -1, gcMs = -1, camFps = -1;
    private volatile long lastPokeMs;
    private volatile VisionSubsystem vision;
    private Thread thread;

    public double cpuC()   { return cpuC; }
    public double cpuMhz() { return cpuMhz; }
    public double gcCount() { return gcCount; }
    public double gcMs()   { return gcMs; }
    public double camFps() { return camFps; }

    /** Call every loop: keeps the thread alive (starting it the first time). */
    public void poke(VisionSubsystem v) {
        vision = v;
        lastPokeMs = System.currentTimeMillis();
        if (thread == null || !thread.isAlive()) {
            thread = new Thread(this::run, "HubHealth");
            thread.setDaemon(true);
            thread.start();
        }
    }

    private void run() {
        while (System.currentTimeMillis() - lastPokeMs < IDLE_EXIT_MS) {
            double t = readNumber(TEMP);
            cpuC = t < 0 ? -1 : (t > 1000 ? t / 1000.0 : t);   // millidegrees on most kernels
            double f = readNumber(FREQ);
            cpuMhz = f < 0 ? -1 : f / 1000.0;                  // kHz
            gcCount = runtimeStat("art.gc.gc-count");
            gcMs = runtimeStat("art.gc.gc-time");
            VisionSubsystem v = vision;
            camFps = v == null ? -1 : v.getFps();
            try {
                Thread.sleep(PERIOD_MS);
            } catch (InterruptedException e) {
                return;
            }
        }
    }

    private static double readNumber(String path) {
        try (BufferedReader r = new BufferedReader(new FileReader(path))) {
            String s = r.readLine();
            return s == null ? -1 : Double.parseDouble(s.trim());
        } catch (Exception e) {
            return -1;
        }
    }

    private static double runtimeStat(String key) {
        try {
            String s = Debug.getRuntimeStat(key);
            return s == null ? -1 : Double.parseDouble(s.trim());
        } catch (Throwable e) {
            return -1;
        }
    }
}
