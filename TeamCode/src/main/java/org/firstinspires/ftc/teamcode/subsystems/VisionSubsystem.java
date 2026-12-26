package org.firstinspires.ftc.teamcode.subsystems;

import android.graphics.Canvas;
import android.util.Size;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.util.Range;
import com.seattlesolvers.solverslib.command.Command;
import com.seattlesolvers.solverslib.command.FunctionalCommand;
import com.seattlesolvers.solverslib.command.InstantCommand;
import com.seattlesolvers.solverslib.command.SequentialCommandGroup;
import com.seattlesolvers.solverslib.command.SubsystemBase;
import com.seattlesolvers.solverslib.command.WaitUntilCommand;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.opencv.core.Mat;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.GainControl;
import org.firstinspires.ftc.teamcode.BiobuzzRobot;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;
import java.util.function.BooleanSupplier;
import java.util.function.DoubleSupplier;

/**
 * Webcam AprilTag Cluster tracking.
 *
 * Every scheduler loop (periodic) the latest detections are scanned for the cluster whose name
 * contains the requested target name (e.g. "RED" or "BLUE").  The pose of that cluster is then
 * available from getTargetPose(), which returns null if the cluster is not currently seen.
 *
 * Call setTargetName() or setAlliance() to choose which cluster to look for.
 *
 * Ball finder shares the same camera: a color
 * locator finds yellow blobs (BiobuzzRobot.POLLEN_YELLOW) anywhere in the image and picks the one
 * lowest in the image (the nearest).  getBallError() says how far it is off center, for steering
 * toward it; getBallHeadingErrorRad() turns that into a heading error (radians) for the heading controller.
 *
 * Both finders are OFF after init; an opmode turns on what it needs with enableAprilTags() /
 * enableBallFinder().  They are switched by a wrapper (Switchable), never with
 * VisionPortal.setProcessorEnabled(): a disabled color locator crashes the camera preview (the
 * SDK draws it with no results).
 */
public class VisionSubsystem extends SubsystemBase {

    // #########################################################################
    // ##  FEATURE SWITCHES - true / false settings to change in a hurry
    // ##  Search the project for "FEATURE SWITCHES" to find them all.
    // ##  Re-deploy after changing one.  "Match" = the setting for a match.
    // #########################################################################

    // ---- MANUAL_EXPOSURE --------------------------------------- Match: false
    //  true  : manual camera exposure (EXPOSURE_MS): less motion blur, better
    //          for AprilTags, but the image darkens, so re-measure
    //          POLLEN_YELLOW.
    //  false : auto exposure, matching the Concept: Color-Locator (Rectangle)
    //          test program.
    private static final boolean MANUAL_EXPOSURE = true;

    // ---- LIVE_VIEW --------------------------------------------- Match: false
    //  true  : the camera preview is drawn on the hub's display (what scrcpy
    //          mirrors and the Camera Stream shows).  Costs CPU and, with
    //          scrcpy running, more.
    //  false : no preview is drawn (the camera still streams to the
    //          processors); scrcpy shows no camera picture.
    private static final boolean LIVE_VIEW = false;

    // #########################################################################
    // ##  END OF FEATURE SWITCHES
    // #########################################################################
    private static final String CAMERA_NAME = "Webcam 1";
    private static final Size   CAMERA_SIZE = new Size(640, 480);

    // Defaults for manual exposure (ms) and gain, used until BiobuzzRobot passes the saved auto
    // setup values (setManualExposure()), in every opmode.
    public static final int     EXPOSURE_MS = 1;
    public static final int     GAIN        = 10;
    private int exposureMs = EXPOSURE_MS;
    private int gainValue  = GAIN;

    // Ignore the cluster on the far side of the hive: seen from this end its tags are upside down.  Looking at
    // the hive side-on both sides are rolled near 90, so findCluster() also takes the smaller roll of two.
    private static final double MAX_ABS_ROLL = 90;
    // A tilt below this is the mirrored answer (2026-12-26): the four tags are in one plane, so the pose has two
    // solutions that fit the picture nearly as well, and noise flips between them (5 <-> -76 deg at Garden
    // start, 2 <-> -30 at Top flower Shot).  Not a real tilt: the last good reading is kept instead.  At rest,
    // real tilts went down to -6 and mirrored ones were all below -26.
    public static double MIN_REAL_TILT_DEG = -15;
    private final double MAX_SPEED = 0.3;

    private final OpMode opMode;
    private AprilTagProcessor aprilTag;
    private VisionPortal visionPortal;

    private String targetName = "RED";
    private AprilTagClusterDetection targetCluster = null;
    // The cluster flickers in and out of detection frame to frame.  A cluster not seen for less than
    // this long is still reported (its last pose), so a dropout isn't read as the hive tipping down
    // or the target being lost.  Tune.
    public static long LOST_TIMEOUT_MS = 250;
    private long lastSeenNs = 0;
    // A plan's checkHive waits up to this long for a cluster that isn't seen before it counts as tipped
    // (waitForSeenCommand()).  tools/planner/field.js and tools/playbook/check.py have a copy
    // (HIVE_SEE_WAIT_S) for the worst-case times.
    public static final long HIVE_SEE_WAIT_MS = 300;

    // What a hive seen part way means to a plan's checkHive (2026-12-26, Mr Phil; rule HC4; NOT yet run on the
    // robot).  The hive never rests part way, so MIDWAY (tilt TILT_THRESHOLD_DEG .. MIDWAY_MAX_TILT_DEG) means it
    // is moving, and after a volley of ours that the volley tipped it:
    //   checking the side just shot at:                 it is going down, so it counts as tipped
    //   checking the opposite side (the block's "far"): it is coming up, so it counts as up, and the next shoot
    //                                                   waits for it to be all the way up (waitForRisenHiveCommand())
    //   no volley of ours yet (the partner moved it):   the direction decides, isHiveRising()
    // At rest a tipped hive reads 55-59 and an up one 2-8.
    public static double MIDWAY_MAX_TILT_DEG = 50;
    // The camera often loses the hive while the robot turns: midway this recently and not seen now is still midway.
    public static final long MIDWAY_MEMORY_MS = 1000;
    // A far check that sees no movement yet keeps looking until this long after our last volley ended, then calls it
    // not tipped: an untouched hive started to move 2.5-3.5 s after the volley and was up a bit over 5 s after it.
    // tools/planner/field.js has the most this adds to a check (HIVE_FAR_WAIT_S; check.py has a copy).
    public static final long HIVE_MOVE_BY_MS = 5500;
    // isHiveRising(): the tilt fell this much over the last RISE_WINDOW_MS.
    public static double RISE_MIN_DROP_DEG = 3;
    private static final long RISE_WINDOW_MS = 600;     // readings compared: the newest and the oldest this far back
    private static final long RISE_MIN_SPAN_MS = 200;   // closer together than this: can't tell yet
    public static final long RISE_LOOK_MS = 250;        // how long a check watches when it can't tell yet
    // The shoot after a "midway, coming up" check waits at most this long, counted from the check, then shoots anyway
    // (49 deg to up took about 1.5 s).  tools/planner/field.js and tools/playbook/check.py have a copy
    // (HIVE_RISE_WAIT_S) for the worst-case times.
    public static final long HIVE_RISE_WAIT_MS = 2500;
    private long lastMidwayNs = 0;                      // when the hive was last seen midway (0 = never)
    // Waiting for the partner to tip our side (waitHiveDown): this many camera frames in a row must show it tilted
    // TILT_THRESHOLD_DEG or more, so one bad pose doesn't send the robot off (about 0.07 s a frame).
    private static final int TIPPED_FRAMES = 2;
    private int tippedFrames = 0;                       // frames in a row so far (an unseen hive neither adds nor clears)
    private long tippedFrameNs = 0;                     // the last frame counted
    private long lastVolleyNs = 0;                      // when our last volley ended (0 = none yet this run)
    private final java.util.ArrayDeque<double[]> tiltHistory = new java.util.ArrayDeque<>();   // {time ms, tilt deg}, oldest first
    private String historySide = "";                    // the cluster those readings are from
    private boolean mirrored = false;                   // the latest frame's pose was the mirrored answer (ignored)
    private boolean risePending = false;                // the last check said "coming up" and no shoot has waited for it yet
    private long riseDeadlineNs = 0;

    // Hive tilt (getTiltAngleDeg(): degrees the hive has tipped from up, measured against gravity, so
    // the same from any viewing angle; + = tipping down).  waitForTipUpCommand() waits for the tilt to
    // drop below this, waitForTipDownCommand() for it to rise above it.  10 matches the old raw-pitch
    // threshold of 20 seen square-on (a hive that is up read pitch 10).  Tune: about half the hive's
    // full tip.
    public static double TILT_THRESHOLD_DEG = 10;
    // Camera mount: degrees the camera looks up from horizontal (robot level).  The turret only yaws
    // it, which doesn't change the tilt.  Calibrate: with the hive up, the init Hive line's tilt should
    // stay near 0 seen square-on and from 30-40 deg to each side; if it changes with the viewing
    // angle, adjust this.  35 since 2026-12-15: the camera was tilted down another 10 deg, its center
    // now 55 deg down from vertical (was 45).
    public static double CAMERA_PITCH_DEG = 35;
    // The hive tag's angle against gravity with the hive up (hiveAngleDeg()).  The tag is on the
    // underside of the hive, facing down; measured on the field 2026-12-08 (flat reads about 30 deg
    // of tilt).  Calibrate: the init Hive line's "ang" with the hive up.
    public static double HIVE_UP_ANGLE_DEG = 57;
    // Tilt reported when the cluster isn't seen: counts as above the threshold (tipped down).
    public static final double NO_CLUSTER_TILT_DEG = 90;

    private boolean exposureVerified = false;   // the camera read back manual mode with our values
    private long lastExposureNs = 0;
    // Camera control calls are slow USB transfers that block the loop, so they are kept rare: a fast
    // burst of tries to catch the camera becoming ready, then slow ones if it still doesn't read back.
    private int exposureTries = 0;
    private int lastHiveCheck = -1;
    private int hiveChecks = 0;
    private boolean initLoopSeen = false;   // the opmode calls initLoop(): exposure is only set during init
    private static final int  EXPOSURE_FAST_TRIES = 15;
    private static final long EXPOSURE_RETRY_MS = 100;       // between sends while the first tries last
    private static final long EXPOSURE_SLOW_RETRY_MS = 2000; // after them, until it reads back right
    private static final long EXPOSURE_RECHECK_MS = 5000;    // between checks once it has

    // == Ball finder ==============================================
    // Only blobs in this size range (pixels) count, as in the test program.  Tune.
    public static int MIN_BALL_AREA = 400;
    public static int MAX_BALL_AREA = 6000;
    // Horizontal field of view of the camera at the CAMERA_SIZE resolution, degrees.  Turns the
    // ball's position in the image into a heading error.  Enter by hand (measure it: put a ball at
    // the image edge and measure the angle).  The default is a guess for a 4:3 webcam.
    public static double CAMERA_HFOV_DEG = 60;

    private ColorBlobLocatorProcessor ballLocator;
    private ColorBlobLocatorProcessor.Blob ball = null;

    // On/off wrappers around the two processors (both off after init).
    private Switchable aprilTagSwitch;
    private Switchable ballSwitch;

    // == standard Methods ===================================
    public VisionSubsystem(OpMode myOpMode) {
        opMode = myOpMode;
    }

    /** Opens the camera with both finders OFF.  Opmodes turn on what they use (enableAprilTags / enableBallFinder). */
    public void init() {
        aprilTag = new AprilTagProcessor.Builder()
            .setDrawCubeProjection(true)
            .build();
        // Image decimation 1: full resolution, best range / steadiness, most CPU (the SDK default
        // is 3).
        aprilTag.setDecimation(1);

        // Same settings as the Concept: Color-Locator (Rectangle) test program.
        ballLocator = new ColorBlobLocatorProcessor.Builder()
            .setTargetColorRange(BiobuzzRobot.POLLEN_YELLOW)
            .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
            .setErodeSize(3)
            .setDrawContours(true)   // the default box fit draws a rectangle around each blob
            .setBlurSize(5)
            .build();

        aprilTagSwitch = new Switchable(aprilTag);
        ballSwitch     = new Switchable(ballLocator);

        visionPortal = new VisionPortal.Builder()
            .setCamera(opMode.hardwareMap.get(WebcamName.class, CAMERA_NAME))
            .setCameraResolution(CAMERA_SIZE)
            .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
            .enableLiveView(LIVE_VIEW)
            .addProcessors(aprilTagSwitch, ballSwitch)
            .build();
    }

    // == Enabling =================================================
    // Each finder costs camera-thread CPU (which slows the robot loop), so both start off and an
    // opmode turns on only what it needs, when it needs it.  Not VisionPortal.setProcessorEnabled():
    // a disabled color locator crashes the camera preview (the SDK draws it with no results).

    /** AprilTag cluster tracking on/off.  Off: hasTarget() is false. */
    public void enableAprilTags(boolean on)  { if (aprilTagSwitch != null) aprilTagSwitch.setEnabled(on); }
    /** Yellow ball finder on/off.  Off: hasBall() is false. */
    public void enableBallFinder(boolean on) { if (ballSwitch != null) ballSwitch.setEnabled(on); }
    public boolean isAprilTagsEnabled()  { return aprilTagSwitch != null && aprilTagSwitch.isEnabled(); }
    public boolean isBallFinderEnabled() { return ballSwitch != null && ballSwitch.isEnabled(); }

    /**
     * Wraps a processor so it can be switched off: while off, frames are not processed or drawn.
     * After switching on, results count only once a new frame has been processed, so the
     * processor's last (old) results are never used.
     */
    private static class Switchable implements VisionProcessor {
        private final VisionProcessor inner;
        private volatile boolean enabled = false;
        private volatile boolean fresh   = false;   // a frame has been processed since enabling

        Switchable(VisionProcessor inner) { this.inner = inner; }

        void setEnabled(boolean on) {
            if (on && !enabled) fresh = false;
            enabled = on;
        }
        boolean isEnabled()   { return enabled; }
        boolean hasResults()  { return enabled && fresh; }

        @Override
        public void init(int width, int height, CameraCalibration calibration) {
            inner.init(width, height, calibration);
        }

        @Override
        public Object processFrame(Mat frame, long captureTimeNanos) {
            if (!enabled) return null;
            Object ctx = inner.processFrame(frame, captureTimeNanos);
            fresh = true;
            return ctx;
        }

        @Override
        public void onDrawFrame(Canvas canvas, int onscreenWidth, int onscreenHeight,
                                float scaleBmpPxToCanvasPx, float scaleCanvasDensity, Object userContext) {
            if (userContext == null) return;   // not processed (switched off)
            inner.onDrawFrame(canvas, onscreenWidth, onscreenHeight, scaleBmpPxToCanvasPx,
                    scaleCanvasDensity, userContext);
        }
    }

    @Override
    public void periodic() {
        long profStart = System.nanoTime();
        try {
            periodicInner();
        } finally {
            org.firstinspires.ftc.teamcode.util.LoopProfiler.add(
                    org.firstinspires.ftc.teamcode.util.LoopProfiler.Phase.VISION, profStart);
        }
    }

    private void periodicInner() {
        if (!initLoopSeen) updateExposure();   // an opmode with an init loop sets exposure there only
        updateTarget();
        updateBall();
        showTelemetry();
    }

    private void showTelemetry() {
        // Each finder's line shows only while it is on.
        if (isAprilTagsEnabled()) {
            if (targetCluster != null) {
                AprilTagPoseFtc pose = targetCluster.ftcPose;
                opMode.telemetry.addData("Tags", "%s %d%%  x %4.1f y %4.1f  rng %4.1f brg %4.1f yaw %4.1f  pitch %4.1f",
                        targetCluster.metadata.name, targetCluster.percentClusterFound,
                        pose.x, pose.y, pose.range, pose.bearing, pose.yaw, pose.pitch);
                if ((System.nanoTime() - lastSeenNs) > 50_000_000L) {
                    opMode.telemetry.addLine(String.format("  Tags held, last seen %d ms ago", (System.nanoTime() - lastSeenNs) / 1_000_000L));
                }
            } else {
                opMode.telemetry.addData("Tags", "no %s cluster", targetName);
            }
        }
        if (isBallFinderEnabled()) {
            if (ball != null) {
                double error = getBallHeadingError();
                String side = Math.abs(error) < 0.1 ? "CENTER" : (error < 0 ? "LEFT" : "RIGHT");
                opMode.telemetry.addData("Ball", "%s  x %3.0f y %3.0f  err %5.2f  area %d",
                        side, ball.getBoxFit().center.x, ball.getBoxFit().center.y,
                        error, ball.getContourArea());
            } else {
                opMode.telemetry.addData("Ball", "none");
            }
        }
    }

    // == Target selection =========================================

    /** Convenience for the "RED" / "BLUE" cluster names. */
    public void setAlliance(boolean areWeRed) {
        targetName =  (areWeRed ? "RED" : "BLUE");
    }

    public String getTargetName() {
        return targetName;
    }


    // == Pose data ================================================

    /** @return true if the desired cluster was seen on the most recent update. */
    public boolean hasTarget() {
        return targetCluster != null;
    }

    /**
     * @return the pose of the desired cluster relative to the camera (x right, y forward, z up,
     *         plus range, bearing, elevation, pitch, roll and yaw), or null if it is not visible.
     */
    public AprilTagPoseFtc getTargetPose() {
        return (targetCluster != null) ? targetCluster.ftcPose : null;
    }

    /**
     * Hive tilt in degrees: how far the hive has tipped from up (hiveAngleDeg() - HIVE_UP_ANGLE_DEG),
     * measured against gravity, so it doesn't depend on where the robot views it from; positive as the
     * hive tips down.  With no valid cluster (not seen, AprilTags off, or no frame processed yet) it is
     * NO_CLUSTER_TILT_DEG, i.e. above TILT_THRESHOLD_DEG (counts as tipped down).
     */
    public double getTiltAngleDeg() {
        return (targetCluster == null) ? NO_CLUSTER_TILT_DEG : hiveTiltDeg(targetCluster.ftcPose);
    }

    /** Tilt from up for a cluster pose: hiveAngleDeg() - HIVE_UP_ANGLE_DEG. */
    private static double hiveTiltDeg(AprilTagPoseFtc p) {
        return hiveAngleDeg(p) - HIVE_UP_ANGLE_DEG;
    }

    /**
     * Angle above horizontal of the direction into the tag face (the tag's z axis), in degrees, from
     * the camera-relative ftcPose and the camera's upward tilt CAMERA_PITCH_DEG (robot level).
     * The SDK builds ftcPose from the raw rotation as intrinsic YXZ (yaw = -first, pitch, roll), so
     * the tag's z axis in camera coordinates (x right, y down, z forward) is
     * (-cos P sin Y, -sin P, cos P cos Y), and straight up is (0, -cos phi, sin phi); their dot
     * product is the sine of the angle.  Roll is a spin about the tag's own normal, so it drops out;
     * yaw (viewing off square) is what made raw pitch change with the viewing angle.  Square-on it is
     * CAMERA_PITCH_DEG + pitch.  Camera roll is assumed 0.
     * Past flat the z axis leans back toward the robot (its dot product with horizontal forward,
     * (0, sin phi, cos phi), goes negative) and the angle carries on past 90; the sine alone would
     * fold back, making a tipped hive read as up.
     */
    private static double hiveAngleDeg(AprilTagPoseFtc p) {
        double phi = Math.toRadians(CAMERA_PITCH_DEG);
        double pitch = Math.toRadians(p.pitch), yaw = Math.toRadians(p.yaw);
        double up = Math.sin(phi) * Math.cos(pitch) * Math.cos(yaw) + Math.cos(phi) * Math.sin(pitch);
        double ahead = Math.cos(phi) * Math.cos(pitch) * Math.cos(yaw) - Math.sin(phi) * Math.sin(pitch);
        double angle = Math.toDegrees(Math.asin(Math.max(-1.0, Math.min(1.0, up))));
        return (ahead >= 0) ? angle : 180 - angle;
    }

    /**
     * The tilt angle (getTiltAngleDeg()) as a DoubleSupplier, for conditional commands, e.g.
     * new ConditionalCommand(a, b, () -> vision.tiltAngle().getAsDouble() < 10).
     */
    public DoubleSupplier tiltAngle() {
        return this::getTiltAngleDeg;
    }

    /**
     * True when the hive is up: the tilt is below TILT_THRESHOLD_DEG (the test waitForTipUpCommand()
     * waits for).  False with no valid cluster (the tilt then counts as above the threshold).
     */
    public boolean isHiveUp() {
        return getTiltAngleDeg() < TILT_THRESHOLD_DEG;
    }

    /** What the camera says about the hive: the cluster not seen, or seen up, midway (moving) or tipped down. */
    public enum HiveState { NOT_SEEN, UP, MIDWAY, DOWN }

    /**
     * The hive state right now.  Same cluster, hold window and threshold as isHiveUp(): UP exactly when isHiveUp()
     * is true.  MIDWAY is moving, up or down (see MIDWAY_MAX_TILT_DEG).
     */
    public HiveState getHiveState() {
        if (targetCluster == null) return HiveState.NOT_SEEN;
        double tilt = hiveTiltDeg(targetCluster.ftcPose);
        return tilt < TILT_THRESHOLD_DEG ? HiveState.UP : tilt < MIDWAY_MAX_TILT_DEG ? HiveState.MIDWAY : HiveState.DOWN;
    }

    /** Count camera frames in a row that show the hive tipping or tipped (see TIPPED_FRAMES). */
    private void countTipped(AprilTagClusterDetection found) {
        if (!found.metadata.name.equals(historySide)) tippedFrames = 0;   // the other side of the hive
        if (hiveTiltDeg(found.ftcPose) < TILT_THRESHOLD_DEG) tippedFrames = 0;
        else if (found.frameAcquisitionNanoTime != tippedFrameNs) tippedFrames++;
        tippedFrameNs = found.frameAcquisitionNanoTime;
    }

    /** The hive was seen tipping or tipped in the last TIPPED_FRAMES frames that saw it. */
    public boolean isTipConfirmed() { return tippedFrames >= TIPPED_FRAMES; }

    /** Keep the recent tilt readings.  The same reading again is the same camera frame, so it isn't added. */
    private void noteTilt(double nowMs, double tilt, String side) {
        if (!side.equals(historySide)) tiltHistory.clear();   // the other side of the hive: never compare the two
        historySide = side;
        while (!tiltHistory.isEmpty() && nowMs - tiltHistory.peekFirst()[0] > RISE_WINDOW_MS) tiltHistory.pollFirst();
        if (tilt >= TILT_THRESHOLD_DEG && tilt < MIDWAY_MAX_TILT_DEG) lastMidwayNs = System.nanoTime();
        if (tilt > 75) return;   // a bad pose (mirrored ones never get here, see updateTarget())
        if (tiltHistory.isEmpty() || tiltHistory.peekLast()[1] != tilt) tiltHistory.addLast(new double[] { nowMs, tilt });
    }

    /** The hive is seen midway between up and tipped, so it is moving. */
    private boolean isHivePartWay() {
        return getHiveState() == HiveState.MIDWAY;
    }

    /** Midway now, or not seen now but midway within the last MIDWAY_MEMORY_MS. */
    public boolean isHiveMidway() {
        HiveState st = getHiveState();
        return st == HiveState.MIDWAY || (st == HiveState.NOT_SEEN && lastMidwayNs != 0
                && System.nanoTime() - lastMidwayNs < MIDWAY_MEMORY_MS * 1_000_000L);
    }

    /** A volley of ours has just ended (a plan's shoot block calls this): checks know the hive may be moving. */
    public void noteVolleyEnd() { lastVolleyNs = System.nanoTime(); }

    /** Part way, but not enough readings yet to say which way it is moving. */
    private boolean isHiveMotionUnknown() {
        return isHivePartWay() && (tiltHistory.isEmpty()
                || tiltHistory.peekLast()[0] - tiltHistory.peekFirst()[0] < RISE_MIN_SPAN_MS);
    }

    /** True when the hive is seen part way and on its way up (see RISE_MIN_DROP_DEG). */
    public boolean isHiveRising() {
        return isHivePartWay() && !isHiveMotionUnknown()
                && tiltHistory.peekFirst()[1] - tiltHistory.peekLast()[1] >= RISE_MIN_DROP_DEG;
    }

    /** Which side of the hive the tilt is read from: "AUDIENCE", "SCORING", or "" when not seen. */
    public String getHiveSide() {
        if (targetCluster == null) return "";
        String n = targetCluster.metadata.name;
        return n.contains("AUDIENCE") ? "AUDIENCE" : n.contains("SCORING") ? "SCORING" : n;
    }

    /** Roll of the cluster the tilt is read from, degrees (0 when not seen): near 0 on our side, near 180 on the far side. */
    public double getHiveRollDeg() { return targetCluster == null ? 0 : targetCluster.ftcPose.roll; }

    /** True when the latest frame gave the mirrored pose, which is ignored (MIN_REAL_TILT_DEG). */
    public boolean isPoseMirrored() { return mirrored; }

    /** True from a checkHive that saw the hive coming up (midway) until a shoot has waited for it (or the next check). */
    public boolean isRisePending() { return risePending; }

    /** checkHive(false, false): the side just shot at, not seen counts as tipped. */
    public boolean checkHive() {
        return checkHive(false, false);
    }

    /**
     * The test a plan's checkHive block runs: true = up, or on its way up.  What midway means is explained at
     * MIDWAY_MAX_TILT_DEG.  The result is remembered for the shooter log (getLastHiveCheck(), getHiveCheckCount()).
     * notSeenAsUp (notSeen "up", the check after a waitHiveDown): only a confirmed tip (isTipConfirmed()) counts as
     * tipped; not seen, or one odd frame, must not read as "the partner tipped it".  Tipped: the next shoot, at the
     * other side, first waits for that side to be up, at most HIVE_RISE_WAIT_MS from when that shoot starts.
     * far: this is the opposite side to the one we last shot at.
     */
    public boolean checkHive(boolean notSeenAsUp, boolean far) {
        if (notSeenAsUp) {
            boolean tipped = isTipConfirmed();
            risePending = tipped;
            if (tipped) riseDeadlineNs = Long.MAX_VALUE;   // no deadline from here: the drive over takes longer than that
            lastHiveCheck = tipped ? 0 : 1;
            hiveChecks++;
            return !tipped;
        }
        boolean midway = isHiveMidway();
        boolean comingUp = midway && (far || (lastVolleyNs == 0 && isHiveRising()));
        boolean up = isHiveUp() || comingUp;
        risePending = comingUp;
        if (comingUp) riseDeadlineNs = System.nanoTime() + HIVE_RISE_WAIT_MS * 1_000_000L;
        lastHiveCheck = up ? 1 : 0;
        hiveChecks++;
        return up;
    }

    /** Result of the latest checkHive(): 1 = up, 0 = tipped (or no cluster), -1 = none yet. */
    public int getLastHiveCheck() { return lastHiveCheck; }

    /** How many checkHive() calls so far. */
    public int getHiveCheckCount() { return hiveChecks; }

    /** isHiveUp() as a BooleanSupplier, for conditional commands and triggers. */
    public BooleanSupplier hiveUp() {
        return this::isHiveUp;
    }

    /** @return percent of the cluster's tags that are visible (0 if no target). */
    public int getTargetPercentFound() {
        return (targetCluster != null) ? targetCluster.percentClusterFound : 0;
    }

    // == Ball finder ==============================================

    /** @return true if the ball finder sees a ball. */
    public boolean hasBall() {
        return ball != null;
    }

    /**
     * @return how far the ball is from the image center, -1 (left edge) to +1 (right edge),
     *         or 0 if no ball is seen.
     */
    public double getBallHeadingError() {
        if (ball == null) return 0;
        double half = CAMERA_SIZE.getWidth() / 2.0;
        return (ball.getBoxFit().center.x - half) / half;
    }

    /**
     * @return how far the ball is from the image center, 0 (bottom) to +1 (top),
     *         or 0 if no ball is seen.
     */
    public double getBallForwardError() {
        if (ball == null) return 0;

        double distance = (CAMERA_SIZE.getHeight() - ball.getBoxFit().center.y) / CAMERA_SIZE.getHeight();
        return distance * MAX_SPEED;
    }

    /**
     * @return the heading error to the ball in radians (+ is counter-clockwise, like Pedro): the
     *         angle the robot must turn to point at it, or 0 if no ball is seen.  A ball to the
     *         right is a negative (clockwise) error.  Pinhole camera: the image edge is at
     *         +/- CAMERA_HFOV_DEG / 2.
     */
    public double getBallHeadingErrorRad() {
        if (ball == null) return 0;
        return -Math.atan(getBallHeadingError() * Math.tan(Math.toRadians(CAMERA_HFOV_DEG) / 2));
    }

    /**
     * @return the heading error to the target cluster in radians (+ is counter-clockwise), from the
     *         AprilTag bearing (degrees), or 0 if it is not visible.
     */
    public double getTargetHeadingErrorRad() {
        return (targetCluster == null) ? 0 : Math.toRadians(targetCluster.ftcPose.bearing);
    }

    private void updateBall() {
        ball = null;
        if (ballLocator == null || !ballSwitch.hasResults()) return;

        // Copy: getBlobs() is the SDK's own list, and filtering removes from it.
        List<ColorBlobLocatorProcessor.Blob> blobs = new ArrayList<>(ballLocator.getBlobs());
        ColorBlobLocatorProcessor.Util.filterByCriteria(
                ColorBlobLocatorProcessor.BlobCriteria.BY_CONTOUR_AREA, MIN_BALL_AREA, MAX_BALL_AREA, blobs);

        // The lowest blob in the image (largest y) is the nearest, so it wins.
        for (ColorBlobLocatorProcessor.Blob b : blobs) {
            if (ball == null || b.getBoxFit().center.y > ball.getBoxFit().center.y) ball = b;
        }
    }

    // == Camera control ===========================================

    /** Camera frames per second as the SDK measures it (-1 with no camera); safe from another thread. */
    public double getFps() {
        return visionPortal == null ? -1 : visionPortal.getFps();
    }

    public void stopStreaming() {
        if (visionPortal != null) visionPortal.stopStreaming();
    }

    public void resumeStreaming() {
        if (visionPortal != null) visionPortal.resumeStreaming();
    }

    /** Release the camera.  Call when the OpMode is finished with vision. */
    public void close() {
        if (visionPortal != null) visionPortal.close();
    }

    /**
     * The cluster of our alliance colour on the robot's side of the hive in the latest frame, or null.  No hold.
     * The far side is upside down from here (roll 90 or more); if both sides pass, the smaller roll wins.
     */
    private AprilTagClusterDetection findCluster() {
        if (aprilTag == null) return null;
        AprilTagClusterDetection best = null;
        for (AprilTagDetection detection : aprilTag.getDetections()) {
            if (detection instanceof AprilTagClusterDetection) {
                AprilTagClusterDetection cluster = (AprilTagClusterDetection) detection;
                if (cluster.metadata.name.contains(targetName) &&
                    Math.abs(cluster.ftcPose.roll) < MAX_ABS_ROLL &&
                    (best == null || Math.abs(cluster.ftcPose.roll) < Math.abs(best.ftcPose.roll))) {
                    best = cluster;
                }
            }
        }
        return best;
    }

    /**
     * True if the alliance's cluster is in the latest processed frame, read straight from the detector
     * (no hold window), for init, where periodic() doesn't run.  False until a frame has been processed.
     */
    public boolean isTargetSeenNow() {
        return aprilTag != null && aprilTagSwitch.hasResults() && findCluster() != null;
    }

    /**
     * True until the AprilTag processor has processed a frame since it was switched on (also while the
     * camera or processor doesn't exist): the condition behind the init Hive line's "waiting for a frame".
     * Auto init flashes the indicators for it, so the drive team sees the camera is not giving video.
     */
    public boolean isWaitingForFrame() {
        return aprilTag == null || !aprilTagSwitch.hasResults();
    }

    /**
     * Telemetry line for init (periodic() doesn't run then): the alliance cluster in the latest frame,
     * straight from the detector (no hold window): tilt from up, hive angle (for calibrating
     * HIVE_UP_ANGLE_DEG), the raw pitch and yaw, and range; or "not seen".  AprilTags must be on.
     */
    public String rawPitchText() {
        if (isWaitingForFrame()) return "waiting for a frame";
        AprilTagClusterDetection c = findCluster();
        return (c == null) ? "not seen (" + targetName + ")"
                : (hiveTiltDeg(c.ftcPose) < MIN_REAL_TILT_DEG ? "MIRRORED (ignored) " : "")
                + String.format("%s  tilt %5.1f  ang %5.1f  (pitch %5.1f yaw %5.1f) rng %4.1f",
                        c.metadata.name, hiveTiltDeg(c.ftcPose), hiveAngleDeg(c.ftcPose),
                        c.ftcPose.pitch, c.ftcPose.yaw, c.ftcPose.range);
    }

    private void updateTarget() {
        if (aprilTag == null || !aprilTagSwitch.hasResults()) {
            targetCluster = null;   // finder off or no frame yet: nothing to hold
            mirrored = false;
            return;
        }

        AprilTagClusterDetection found = findCluster();
        mirrored = found != null && hiveTiltDeg(found.ftcPose) < MIN_REAL_TILT_DEG;
        if (mirrored) found = null;   // as if not seen: the last good reading is held for LOST_TIMEOUT_MS

        long now = System.nanoTime();
        if (found != null) {
            targetCluster = found;
            lastSeenNs = now;
            countTipped(found);   // before noteTilt(), which updates historySide
            noteTilt(now / 1e6, hiveTiltDeg(found.ftcPose), found.metadata.name);
        } else if (targetCluster != null && (now - lastSeenNs) > LOST_TIMEOUT_MS * 1_000_000L) {
            targetCluster = null;   // gone for longer than the window: really lost
        }
        // else: keep the last cluster (a dropout shorter than LOST_TIMEOUT_MS)
    }

    /**
     * Manual exposure can only be set once the camera is streaming, and "streaming" is not always
     * "ready to take controls": a mode or exposure sent too early can be dropped without an error (seen
     * on the robot: sometimes manual exposure didn't take until the menu value was changed).  So this
     * doesn't trust a single send: every EXPOSURE_RETRY_MS (then slower) until it reads back right (mode Manual, the
     * exposure and gain we asked for) it sends all three again, then keeps checking every
     * EXPOSURE_RECHECK_MS in case the camera restarted and fell back to auto.
     */
    private void updateExposure() {
        if (!MANUAL_EXPOSURE || visionPortal == null) return;
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) return;

        long now = System.nanoTime();
        long wait = exposureVerified ? EXPOSURE_RECHECK_MS
                : exposureTries < EXPOSURE_FAST_TRIES ? EXPOSURE_RETRY_MS : EXPOSURE_SLOW_RETRY_MS;
        if (now - lastExposureNs < wait * 1_000_000L) return;
        lastExposureNs = now;
        exposureTries++;

        ExposureControl exposure = visionPortal.getCameraControl(ExposureControl.class);
        GainControl gain = visionPortal.getCameraControl(GainControl.class);
        // The camera's gain range is device specific (the Arducam OV9782 is 0..100): clamp.
        int wantGain = Math.max(gain.getMinGain(), Math.min(gain.getMaxGain(), gainValue));

        boolean ok = exposure.getMode() == ExposureControl.Mode.Manual
                && Math.abs(exposure.getExposure(TimeUnit.MILLISECONDS) - exposureMs) <= 1
                && gain.getGain() == wantGain;
        if (ok) {
            exposureVerified = true;
            exposureTries = 0;
            return;
        }
        exposureVerified = false;
        if (exposure.getMode() != ExposureControl.Mode.Manual) {
            exposure.setMode(ExposureControl.Mode.Manual);   // exposure is sent on the next try
            return;
        }
        exposure.setExposure((long) exposureMs, TimeUnit.MILLISECONDS);
        gain.setGain(wantGain);
    }

    /** True once the camera has read back manual mode with our exposure and gain (telemetry). */
    public boolean isExposureSet() {
        return !MANUAL_EXPOSURE || exposureVerified;
    }

    /**
     * Choose the manual exposure (ms) and gain.  Safe to call every loop: it only re-applies to the
     * camera when a value changes (so a menu change shows up live during init).  No effect unless
     * MANUAL_EXPOSURE is on.
     */
    public void setManualExposure(int exposureMs, int gain) {
        if (exposureMs == this.exposureMs && gain == this.gainValue) return;
        this.exposureMs = exposureMs;
        this.gainValue = gain;
        exposureVerified = false;   // send the new values at the next opportunity
        exposureTries = 0;
        lastExposureNs = 0;
    }

    /**
     * Call from an opmode's initialize_loop(): the scheduler (and so periodic()) doesn't run before
     * START, but the camera streams during init, so apply manual exposure there too.
     */
    public void initLoop() {
        initLoopSeen = true;
        updateExposure();
    }

    // == Command methods  ==========================================

    /**
     * Wait for the hive to tip up: finishes once getTiltAngleDeg() is below TILT_THRESHOLD_DEG.
     * With no valid cluster the tilt counts as above the threshold, so it keeps waiting.  Add a
     * timeout (waitForTipUpCommand(timeoutMs)).
     */
    public Command waitForTipUpCommand() {
        return waitForTilt(this::isHiveUp);
    }

    /** Same, but gives up after timeoutMs as a safety net (for auto). */
    public Command waitForTipUpCommand(long timeoutMs) {
        return waitForTipUpCommand().withTimeout(timeoutMs);
    }

    /**
     * Wait for the hive to tip down: finishes once getTiltAngleDeg() is above TILT_THRESHOLD_DEG.
     * With no valid cluster the tilt counts as above the threshold, so losing the cluster ends
     * the wait.  Add a timeout (waitForTipDownCommand(timeoutMs)).
     */
    public Command waitForTipDownCommand() {
        return waitForTilt(() -> getTiltAngleDeg() > TILT_THRESHOLD_DEG);
    }

    /** Same, but gives up after timeoutMs as a safety net (for auto). */
    public Command waitForTipDownCommand(long timeoutMs) {
        return waitForTipDownCommand().withTimeout(timeoutMs);
    }

    /**
     * Wait until the hive is SEEN tipped down (isTipConfirmed(): midway or down, TIPPED_FRAMES frames in a row), for a plan's waitHiveDown block
     * (2026-12-15: the robot waits at its own end for the partner to tip that side).  Unlike
     * waitForTipDownCommand(), losing the cluster does NOT end it, so a hive the camera can't see
     * never reads as tipped.  timeoutMs 0 = wait for ever.
     */
    public Command waitForSeenDownCommand(long timeoutMs) {
        // midway counts too: the side we wait at was up, so it is going down
        Command c = waitForTilt(this::isTipConfirmed);
        return timeoutMs > 0 ? c.withTimeout(timeoutMs) : c;
    }

    /**
     * Wait until the hive cluster is seen, up or down (ends at once if it already is, or with no camera),
     * at most timeoutMs.  A plan's checkHive runs this first (2026-12-24): right after a fast turn the
     * camera (about 14 fps) may not have found the tags again yet, and "not seen" counts as tipped.
     */
    public Command waitForSeenCommand(long timeoutMs) {
        return waitForTilt(() -> aprilTag == null || getHiveState() != HiveState.NOT_SEEN).withTimeout(timeoutMs);
    }

    /**
     * Watch a hive that is seen part way until there are enough readings to say which way it is moving, at most
     * RISE_LOOK_MS.  Ends at once when it is up, tipped, not seen, or already known, and when we have shot a volley:
     * midway then needs no direction.
     */
    public Command waitForHiveMotionCommand() {
        return waitForTilt(() -> aprilTag == null || lastVolleyNs != 0 || !isHiveMotionUnknown()).withTimeout(RISE_LOOK_MS);
    }

    /**
     * Before a far checkHive: look for the hive to be up or midway, until HIVE_MOVE_BY_MS after our last volley ended,
     * and at least HIVE_SEE_WAIT_MS if it isn't seen.  Not longer than that with no camera or no frames.  AprilTags
     * must be on (auto keeps them on for the whole run).
     */
    public Command waitForFarHiveCommand() {
        long[] startNs = { 0 };
        return new SequentialCommandGroup(
                new InstantCommand(() -> startNs[0] = System.nanoTime()),
                new WaitUntilCommand(() -> {
                    if (isHiveUp() || isHiveMidway()) return true;
                    long now = System.nanoTime();
                    boolean looked = getHiveState() != HiveState.NOT_SEEN
                            || now - startNs[0] >= HIVE_SEE_WAIT_MS * 1_000_000L;
                    boolean lateEnough = lastVolleyNs == 0 || isWaitingForFrame()
                            || now - lastVolleyNs >= HIVE_MOVE_BY_MS * 1_000_000L;
                    return looked && lateEnough;
                }));
    }

    /**
     * After a "coming up" check, or a partner's tip (checkHive(true, ...)): wait until the hive is up, or HIVE_RISE_WAIT_MS after that check.  A plan's
     * shoot runs this first when isRisePending().
     */
    public Command waitForRisenHiveCommand() {
        return waitForTilt(() -> {
            boolean done = isHiveUp()
                    || (riseDeadlineNs != Long.MAX_VALUE && System.nanoTime() - riseDeadlineNs >= 0);
            if (done) risePending = false;
            return done;
        }).withTimeout(HIVE_RISE_WAIT_MS);
    }

    /**
     * Wait until done is true.  Turns AprilTags on for the wait, and back to how they were when it
     * ends (done, timed out or cancelled): auto keeps them on for the whole run, so this mustn't
     * turn them off.  Nothing is decided until a frame has been processed with them on, so
     * turning them on here doesn't read as "no cluster" (and end a tip-down wait at once).
     */
    private Command waitForTilt(BooleanSupplier done) {
        boolean[] wasOn = { false };
        return new FunctionalCommand(
                () -> {
                    wasOn[0] = isAprilTagsEnabled();
                    enableAprilTags(true);
                },
                () -> {},
                interrupted -> enableAprilTags(wasOn[0]),
                () -> {
                    // Also restored here: SolversLib 0.3.6's withTimeout() never calls end() on a
                    // command that finished by itself (see IntakeSubsystem.shootAllCommand).
                    boolean processed = aprilTagSwitch == null || aprilTagSwitch.hasResults();   // no camera: decide now
                    if (!processed || !done.getAsBoolean()) return false;
                    enableAprilTags(wasOn[0]);
                    return true;
                });
    }

    public Command stopStreamingCommand() {
        return new InstantCommand(() -> stopStreaming());
    }

    public Command resumeStreamingCommand() {
        return new InstantCommand(() -> resumeStreaming());
    }
}
