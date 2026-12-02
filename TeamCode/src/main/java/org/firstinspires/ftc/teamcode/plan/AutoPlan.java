package org.firstinspires.ftc.teamcode.plan;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileInputStream;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * An autonomous plan made on the PC (tools/planner/index.html) and pushed to the hub with
 * tools/plan_push.py: a start pose and a list of blocks (goto, shoot, collect, ...).
 * Files live in /sdcard/FIRST/auto_plans/<name>.json.  RED side only: poses are Pedro
 * coordinates as drawn (nothing is mirrored; the alliance setting only picks the AprilTag cluster).
 *
 * load() checks the whole file (block types, required numbers) so a bad plan fails at init,
 * where the menu shows why, rather than halfway through a match.
 */
public class AutoPlan {

    public static final String FOLDER = "auto_plans";
    public static final double FIELD_IN = 144;

    public final String name;
    public final Pose startPose;
    public final JSONArray blocks;
    public final int blockCount;            // every block, including those inside groups and branches
    public final List<String> warnings = new ArrayList<>();

    private int counted;

    private AutoPlan(String name, JSONObject json) throws Exception {
        this.name = name;
        JSONObject sp = json.getJSONObject("startPose");
        PoseFactory poses = PoseFactory.degrees();
        this.startPose = poses.of(sp.getDouble("x"), sp.getDouble("y"), sp.getDouble("headingDeg"));
        checkPoint("startPose", sp.getDouble("x"), sp.getDouble("y"));
        this.blocks = json.getJSONArray("blocks");
        check(blocks, "blocks");
        this.blockCount = counted;
    }

    public static File dir() {
        return new File(AppUtil.FIRST_FOLDER, FOLDER);
    }

    /** Plan names (file names without .json), sorted; empty if none. */
    public static List<String> listNames() {
        List<String> names = new ArrayList<>();
        File[] files = dir().listFiles();
        if (files == null) return names;
        for (File f : files) {
            String n = f.getName();
            if (f.isFile() && n.endsWith(".json")) names.add(n.substring(0, n.length() - 5));
        }
        Collections.sort(names);
        return names;
    }

    /** Read and check a plan.  Throws with a short reason if the file is missing or wrong. */
    public static AutoPlan load(String name) throws Exception {
        File file = new File(dir(), name + ".json");
        byte[] bytes = new byte[(int) file.length()];
        try (FileInputStream in = new FileInputStream(file)) {
            int off = 0;
            while (off < bytes.length) {
                int n = in.read(bytes, off, bytes.length - off);
                if (n < 0) break;
                off += n;
            }
        }
        return new AutoPlan(name, new JSONObject(new String(bytes, "UTF-8")));
    }

    // == Checking ==============================================================

    private static final List<String> TYPES = Arrays.asList(
            "goto", "shoot", "collect", "jiggle", "prune", "flower", "wait", "checkHive", "waitHiveUp",
            "parallel", "sequence");

    private void check(JSONArray list, String where) throws Exception {
        for (int i = 0; i < list.length(); i++) {
            JSONObject b = list.getJSONObject(i);
            String type = b.getString("type");
            String at = where + "[" + (i + 1) + "] " + type;
            counted++;
            if (!TYPES.contains(type)) throw new Exception(at + ": unknown block type");
            switch (type) {
                case "goto":
                    b.getDouble("x"); b.getDouble("y"); b.getDouble("headingDeg");
                    checkPoint(at, b.getDouble("x"), b.getDouble("y"));
                    JSONArray via = b.optJSONArray("via");
                    if (via != null) {
                        if (via.length() > 2) throw new Exception(at + ": at most 2 via points");
                        for (int v = 0; v < via.length(); v++) {
                            checkPoint(at + " via", via.getJSONObject(v).getDouble("x"), via.getJSONObject(v).getDouble("y"));
                        }
                    }
                    break;
                case "flower":
                    String pos = b.getString("position");
                    if (!pos.equals("up") && !pos.equals("down") && !pos.equals("bump"))
                        throw new Exception(at + ": position must be up, down or bump");
                    break;
                case "checkHive":
                    check(b.getJSONArray("ifUp"), at + ".ifUp");
                    check(b.getJSONArray("ifTipped"), at + ".ifTipped");
                    break;
                case "parallel":
                case "sequence":
                    check(b.getJSONArray("blocks"), at);
                    break;
                default:
                    break;   // the rest only have optional numbers
            }
        }
    }

    private void checkPoint(String at, double x, double y) {
        // Red half only: x up to the centre line.
        if (x < 0 || x > FIELD_IN / 2 || y < 0 || y > FIELD_IN) {
            warnings.add(at + ": (" + x + ", " + y + ") is off the red half of the field");
        }
    }
}
