package org.firstinspires.ftc.teamcode.util;

import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;

import com.pedropathing.math.Pose;
import com.pedropathing.revhub.localizers.OctoQuadLocalizer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.teamcode.BiobuzzRobot;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.util.Locale;

/**
 * USB Watch (2026-12-26, camera fault hunt): where on the field is the robot when the camera's USB link resets?
 * It resets after an auto, when the robot is moved by hand and nothing is using the camera.
 *
 * Reads the odometry only: no motors, servos or camera, so the robot is safe to push.  Writes the pose to the
 * hub's log 10 times a second (tag ROBOTPOSE); tools/usbwatch.py on the PC, on the hub's Wi-Fi, catches the
 * resets and shows them with the pose at that moment.
 *
 * Run an auto, leave the robot where it stopped, INIT this and wait for the pose (START isn't needed), then push it.
 * The pose carries on from where the robot really stopped (BiobuzzRobot.refreshSavedPose()).
 *
 * Each USB event is also shown on the Driver Station (count, time since START / init, the pose at that moment) and
 * gamepad 1 rumbles (2026-12-27, not yet run on the robot).  Two sources: Android's USB attach / detach broadcasts,
 * and the kernel log's last "usb" line (what usbwatch.py reads; a link reset shows only there), read by a background
 * thread with `dmesg`, if the app is allowed to (the display says when it is not).
 */
@Utility(name = "USB Watch", description = "Test")
public class UsbWatchOpMode extends OpMode {

    private static final long LOG_PERIOD_MS = 100;

    private OctoQuadLocalizer localizer;
    private boolean fromLastRun;
    private long lastLogMs = 0;

    private final Object lock = new Object();
    private volatile boolean stopWatching = false;
    private volatile String dmesgState = "starting";    // shown while no reset is seen
    private String lastKernelLine = null;
    private int events = 0;
    private int rumbled = 0;                             // events already rumbled for
    private String lastEvent = "none yet";
    private long startMs;
    private Pose latestPose = new Pose(0, 0, 0);
    private BroadcastReceiver usbReceiver;

    @Override
    public void init() {
        BiobuzzRobot.refreshSavedPose(hardwareMap);   // before the reset below
        localizer = new OctoQuadLocalizer(hardwareMap, Constants.localizerConfig());   // resets it and calibrates the IMU
        Constants.setOctoQuadBusSpeed(localizer.octoQuad, Constants.OCTOQUAD_I2C_FAST);
        Pose saved = BiobuzzRobot.getSavedPose();
        fromLastRun = saved != null;
        if (fromLastRun) {
            localizer.setPose(saved);
            Constants.octoQuadHasFieldPose = true;   // so teleop can start from where it was pushed to
        }
        startMs = System.currentTimeMillis();
        startUsbWatch();
    }

    @Override public void stop() {
        stopWatching = true;
        if (usbReceiver != null) {
            try { hardwareMap.appContext.unregisterReceiver(usbReceiver); } catch (RuntimeException ignored) { }
            usbReceiver = null;
        }
    }

    /** Note a USB event (any thread): count it, keep what it was and where the robot was. */
    private void usbEvent(String what) {
        synchronized (lock) {
            events++;
            Pose p = latestPose;
            lastEvent = String.format(Locale.US, "#%d at %.1f s: %s  (x %.1f y %.1f hdg %.0f)", events,
                    (System.currentTimeMillis() - startMs) / 1000.0, what, p.x(), p.y(), Math.toDegrees(p.heading()));
            RobotLog.ii("USBWATCH", "OPMODE %s", lastEvent);
        }
    }

    private void startUsbWatch() {
        usbReceiver = new BroadcastReceiver() {
            @Override public void onReceive(Context c, Intent i) {
                String a = i.getAction();
                usbEvent(UsbManagerNames.shortName(a));
            }
        };
        IntentFilter f = new IntentFilter();
        f.addAction(UsbManagerNames.DETACHED);
        f.addAction(UsbManagerNames.ATTACHED);
        try { hardwareMap.appContext.registerReceiver(usbReceiver, f); }
        catch (RuntimeException e) { usbReceiver = null; }

        Thread t = new Thread(() -> {
            while (!stopWatching) {
                try {
                    Process pr = new ProcessBuilder("sh", "-c", "dmesg | grep -a \"] usb \" | tail -n 1")
                            .redirectErrorStream(true).start();
                    String line;
                    try (BufferedReader r = new BufferedReader(new InputStreamReader(pr.getInputStream()))) {
                        line = r.readLine();
                    }
                    pr.waitFor();
                    if (line == null || line.isEmpty()) {
                        dmesgState = "kernel log not readable or empty (only USB attach / detach seen)";
                    } else if (line.toLowerCase(Locale.US).contains("denied") || line.toLowerCase(Locale.US).contains("not permitted")) {
                        dmesgState = "kernel log not allowed (only USB attach / detach seen)";
                    } else {
                        dmesgState = "kernel log watched";
                        if (lastKernelLine != null && !line.equals(lastKernelLine)) usbEvent(line.trim());
                        lastKernelLine = line;
                    }
                    Thread.sleep(150);
                } catch (InterruptedException e) {
                    return;
                } catch (Exception e) {
                    dmesgState = "kernel log failed: " + e.getMessage();
                    try { Thread.sleep(1000); } catch (InterruptedException ie) { return; }
                }
            }
        }, "UsbWatch-dmesg");
        t.setDaemon(true);
        t.start();
    }

    /** The USB broadcast action names, kept here so the receiver reads clearly. */
    private static final class UsbManagerNames {
        static final String DETACHED = "android.hardware.usb.action.USB_DEVICE_DETACHED";
        static final String ATTACHED = "android.hardware.usb.action.USB_DEVICE_ATTACHED";
        static String shortName(String a) {
            if (DETACHED.equals(a)) return "USB device DETACHED";
            if (ATTACHED.equals(a)) return "USB device ATTACHED";
            return String.valueOf(a);
        }
    }

    @Override public void init_loop() { watch(); }

    @Override public void loop() { watch(); }

    private void watch() {
        localizer.update();
        Pose p = localizer.state().pose();
        double heading = Math.toDegrees(p.heading());
        synchronized (lock) { latestPose = p; }
        int seen;
        String last;
        synchronized (lock) { seen = events; last = lastEvent; }
        if (seen > rumbled) {
            rumbled = seen;
            gamepad1.rumble(700);
        }
        long now = System.currentTimeMillis();
        if (now - lastLogMs >= LOG_PERIOD_MS) {
            lastLogMs = now;
            RobotLog.ii("ROBOTPOSE", "%.1f %.1f %.0f %s", p.x(), p.y(), heading, fromLastRun ? "field" : "unknown_start");
        }
        telemetry.addLine("Push the robot by hand (nothing is powered). PC: python tools/usbwatch.py");
        telemetry.addData("Pose", "x %5.1f  y %5.1f  hdg %4.0f", p.x(), p.y(), heading);
        telemetry.addData("USB resets", "%d   %s", seen, dmesgState);
        telemetry.addData("Last USB event", last);
        if (fromLastRun) telemetry.addData("Start", BiobuzzRobot.savedPoseStatus);
        else telemetry.addLine("NO SAVED POSE: started at 0, 0. Run an auto first.");
        telemetry.update();
    }
}
