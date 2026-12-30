package org.firstinspires.ftc.teamcode.util;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.util.Locale;
import java.util.Properties;

/**
 * The gate and flower servo positions and the hood's 90 and 65 deg (from horizontal) points, adjusted with the "Servo Tune"
 * opmode and saved on the hub in /sdcard/FIRST/servo_settings.properties.  IntakeSubsystem.init() and
 * ShooterSubsystem.init() load them, so teleop, auto and every other opmode that uses those subsystems gets
 * the saved values.  Each robot's hub has its own file.
 *
 * The code defaults are the GATE_* and FLOWER_* constants in IntakeSubsystem and HOOD_SERVO_A / _B in
 * ShooterSubsystem.  The first opmode that finds no file writes one with the defaults.  Each value is saved
 * with the code default of the time (NAME.default): a value equal to it was never tuned, so it follows the
 * constant if that changes later.  A TUNED VALUE WINS: changing its constant does nothing on that robot.
 * The hood points are saved per shooter (ShooterSubsystem.FLYWHEEL_VERSION): V2's as HOOD_A_V2 / HOOD_B_V2, so
 * both shooters' points stay in the file and each version loads and saves only its own.
 * A value missing from the file uses its default.  A file with any bad value is ignored as a whole, and left
 * alone (Servo Tune's save replaces it).
 */
public class ServoSettings {

    private static final String FILE_NAME = "servo_settings.properties";
    private static final String DEFAULT_SUFFIX = ".default";

    /** The adjustable positions, in menu order: two per servo (Servo Tune's Cross swaps within a pair). */
    public enum Item {
        GATE_CLOSED("gate",   "Gate closed", IntakeSubsystem.GATE_CLOSED),
        GATE_OPEN  ("gate",   "Gate open",   IntakeSubsystem.GATE_OPEN),
        FLOWER_UP  ("flower", "Flower up",   IntakeSubsystem.FLOWER_UP),
        FLOWER_DOWN("flower", "Flower down", IntakeSubsystem.FLOWER_DOWN),
        HOOD_A     ("hood",   "Hood " + (int) ShooterSubsystem.HOOD_ANGLE_A_DEG + " deg", ShooterSubsystem.HOOD_SERVO_A),
        HOOD_B     ("hood",   "Hood " + (int) ShooterSubsystem.HOOD_ANGLE_B_DEG + " deg", ShooterSubsystem.HOOD_SERVO_B);

        public final String servoName;      // name in the robot configuration
        public final String label;
        public final double defaultValue;

        Item(String servoName, String label, double defaultValue) {
            this.servoName = servoName;
            this.label = label;
            this.defaultValue = defaultValue;
        }

        /** Its name in the file. */
        String key() {
            return servoName.equals("hood") && ShooterSubsystem.isV2() ? name() + "_V2" : name();
        }
    }

    private final double[] values = new double[Item.values().length];
    private String status = "Def";

    public ServoSettings() { setDefaults(); }

    public double get(Item item) { return values[item.ordinal()]; }

    /** Change a value (limited to the servo range 0..1); not saved until save(). */
    public void set(Item item, double value) {
        values[item.ordinal()] = Math.max(0, Math.min(1, value));
    }

    /** Back to the code defaults; not saved until save(). */
    public void setDefaults() {
        for (Item item : Item.values()) values[item.ordinal()] = item.defaultValue;
    }

    /** Where the loaded values came from, for telemetry. */
    public String status() { return status; }

    /**
     * Read the saved values; with no file, write one with the code defaults (an existing file is
     * never changed here, only by save()).  Never throws: if the file is bad
     * or can't be written, the code defaults are used and status() says so.
     */
    public void load() {
        setDefaults();
        File file = file();
        if (!file.exists()) {
            status = "Def, " + (trySave() ? "file created" : "FILE NOT WRITTEN");
            return;
        }
        try (InputStream in = new FileInputStream(file)) {
            Properties p = new Properties();
            p.load(in);
            double[] read = new double[values.length];
            for (Item item : Item.values()) {
                double v          = parse(p, item.key(), item.defaultValue);
                double oldDefault = parse(p, item.key() + DEFAULT_SUFFIX, Double.NaN);
                if (same(v, oldDefault)) v = item.defaultValue;   // never tuned: follow the constant
                read[item.ordinal()] = v;
            }
            System.arraycopy(read, 0, values, 0, read.length);
        } catch (Exception e) {
            status = "BAD FILE, using Def: " + e.getMessage();
            return;
        }
        boolean tuned = false;
        for (Item item : Item.values()) if (!same(get(item), item.defaultValue)) tuned = true;
        status = !tuned ? "Def"
                : String.format(Locale.US, "Sav: gate %.3f/%.3f flower %.3f/%.3f hood %.3f/%.3f",
                    get(Item.GATE_CLOSED), get(Item.GATE_OPEN), get(Item.FLOWER_UP), get(Item.FLOWER_DOWN),
                    get(Item.HOOD_A), get(Item.HOOD_B));
    }

    /** A servo position from the file, or the fallback if it isn't there. */
    private static double parse(Properties p, String name, double fallback) throws IOException {
        String text = p.getProperty(name);
        if (text == null) return fallback;
        double v = Double.parseDouble(text.trim());
        if (!(v >= 0 && v <= 1)) throw new IOException(name + " = " + text);   // also NaN
        return v;
    }

    /** Equal to the 4 decimals that are saved (false if either is NaN). */
    private static boolean same(double a, double b) { return Math.abs(a - b) < 0.0001; }

    private boolean trySave() {
        try {
            save();
            return true;
        } catch (IOException e) {
            return false;
        }
    }

    /** Save the values.  Written to a temporary file first, so a power cut can't leave half a file. */
    public void save() throws IOException {
        File file = file();
        Properties p = new Properties();
        if (file.exists()) {        // keep the other shooter's hood points
            try (InputStream in = new FileInputStream(file)) {
                p.load(in);
            } catch (Exception e) {
                p.clear();          // unreadable: replace it
            }
        }
        for (Item item : Item.values()) {
            p.setProperty(item.key(), String.format(Locale.US, "%.4f", get(item)));
            p.setProperty(item.key() + DEFAULT_SUFFIX, String.format(Locale.US, "%.4f", item.defaultValue));
        }
        File temp = new File(file.getPath() + ".tmp");
        try (FileOutputStream out = new FileOutputStream(temp)) {
            p.store(out, "Servo positions, saved by the Servo Tune opmode (NAME.default = the code default then)");
            out.getFD().sync();
        }
        if (!temp.renameTo(file)) throw new IOException("can't write " + file);
    }

    private static File file() { return new File(AppUtil.FIRST_FOLDER, FILE_NAME); }
}
