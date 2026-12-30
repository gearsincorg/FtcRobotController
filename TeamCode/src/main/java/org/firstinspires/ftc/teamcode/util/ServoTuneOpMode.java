package org.firstinspires.ftc.teamcode.util;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.Utility;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.util.ServoSettings.Item;

/**
 * Servo Tune: adjust the gate (closed / open), flower (up / down) and hood (90 / 65 deg) servo positions on the
 * robot and save them on the hub (ServoSettings), where teleop and auto read them at their next init.
 *
 * Hood: adjust each point until the hood itself measures that angle (degrees from horizontal: 90 = straight up).
 * Every other hood angle is worked out on the straight line between the two, and the hood never goes outside them.
 *
 * Nothing moves during init.  After START the SELECTED position is sent to its servo, so THE SERVO MOVES as
 * soon as a position is selected or changed.  The other servos stay where they were.  No motors are used.
 *   D-pad up / down      select a position (starts on Gate closed)
 *   D-pad left / right   -/+ STEP; hold to repeat
 *   L1 / R1              -/+ BIG_STEP
 *   Cross                swap to the same servo's other position (check the full movement)
 *   Square               back to the saved values
 *   Triangle             back to the code defaults
 *   Touchpad (click)     SAVE (the changes are lost without it)
 */
@Utility(name = "Servo Tune", description = "Tuning")
public class ServoTuneOpMode extends OpMode {

    private static final double STEP            = 0.005;
    private static final double BIG_STEP        = 0.02;
    private static final double REPEAT_DELAY_MS = 400;   // D-pad left / right held this long starts repeating
    private static final double REPEAT_MS       = 100;

    private static final Item[] ITEMS = Item.values();

    private final ServoSettings saved   = new ServoSettings();   // what is on the hub
    private final ServoSettings working = new ServoSettings();   // what is being adjusted
    private final Servo[] servos = new Servo[ITEMS.length];      // each item's servo, null if not in the config
    private int   selected = 0;
    private String message = "";

    private int lastDir = 0;             // D-pad left / right: -1, 0, +1
    private double repeatAtMs = 0;
    private final ElapsedTime holdTimer = new ElapsedTime();

    @Override
    public void init() {
        for (int i = 0; i < ITEMS.length; i++) servos[i] = hardwareMap.tryGet(Servo.class, ITEMS[i].servoName);
        saved.load();
        working.load();
    }

    @Override
    public void init_loop() {
        telemetry.addLine("After START THE SERVOS MOVE: the gate first, the others when selected.");
        telemetry.addData("Servos", saved.status());
        showItems();
    }

    @Override
    public void start() {
        gamepad1.resetEdgeDetection();   // ignore anything pressed during init
    }

    @Override
    public void loop() {
        if (gamepad1.dpadDownWasPressed()) selected = (selected + 1) % ITEMS.length;
        if (gamepad1.dpadUpWasPressed())   selected = (selected + ITEMS.length - 1) % ITEMS.length;
        if (gamepad1.crossWasPressed())    selected ^= 1;   // the items are in pairs, one pair per servo

        double change = STEP * dpadSteps();
        if (gamepad1.leftBumperWasPressed())  change -= BIG_STEP;   // L1
        if (gamepad1.rightBumperWasPressed()) change += BIG_STEP;   // R1
        Item item = ITEMS[selected];
        if (change != 0) {
            working.set(item, working.get(item) + change);
            message = "";
        }

        if (gamepad1.squareWasPressed()) {
            for (Item i : ITEMS) working.set(i, saved.get(i));
            message = "Back to the saved values";
        }
        if (gamepad1.triangleWasPressed()) {
            working.setDefaults();
            message = "Code defaults (Touchpad to save)";
        }
        if (gamepad1.touchpadWasPressed()) save();

        Servo servo = servos[selected];
        if (servo != null) servo.setPosition(working.get(item));

        showItems();
        telemetry.addLine(isChanged() ? "* NOT SAVED: Touchpad saves" : "All saved");
        if (!message.isEmpty()) telemetry.addLine(message);
        telemetry.addLine("D-pad up/down select");
        telemetry.addLine("D-pad left/right -/+ " + STEP + ", L1/R1 -/+ " + BIG_STEP);
        telemetry.addLine("Cross other pos, Square Sav, Triangle Def");
    }

    /** -1 / 0 / +1: one step when D-pad left / right is pressed, then repeating while it is held. */
    private int dpadSteps() {
        int dir = (gamepad1.dpad_right ? 1 : 0) - (gamepad1.dpad_left ? 1 : 0);
        if (dir != lastDir) {
            lastDir = dir;
            holdTimer.reset();
            repeatAtMs = REPEAT_DELAY_MS;
            return dir;
        }
        if (dir != 0 && holdTimer.milliseconds() >= repeatAtMs) {
            repeatAtMs = holdTimer.milliseconds() + REPEAT_MS;
            return dir;
        }
        return 0;
    }

    private void save() {
        try {
            working.save();
            saved.load();   // read the file back, so the screen shows what teleop and auto will get
            message = isChanged() ? "SAVE FAILED: read back " + saved.status() : "SAVED";
        } catch (Exception e) {
            message = "SAVE FAILED: " + e.getMessage();
        }
        gamepad1.rumbleBlips(message.equals("SAVED") ? 1 : 3);
    }

    private boolean isChanged() {
        for (Item i : ITEMS) if (isChanged(i)) return true;
        return false;
    }

    private boolean isChanged(Item i) { return Math.abs(working.get(i) - saved.get(i)) > 0.0001; }

    private void showItems() {
        for (int i = 0; i < ITEMS.length; i++) {
            Item item = ITEMS[i];
            telemetry.addData((i == selected ? "> " : "   ") + item.label, "%.3f%s  (Sav %.3f, Def %.3f)%s",
                    working.get(item), isChanged(item) ? " *" : "", saved.get(item), item.defaultValue,
                    servos[i] == null ? "  NOT IN CONFIG" : "");
        }
    }
}
