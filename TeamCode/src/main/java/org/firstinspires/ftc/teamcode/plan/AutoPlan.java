package org.firstinspires.ftc.teamcode.plan;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.json.JSONArray;
import org.json.JSONObject;

import java.io.File;
import java.io.FileInputStream;
import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.Date;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;

/**
 * An autonomous plan made on the PC (tools/planner/index.html) and pushed to the hub with
 * tools/plan_push.py: a start pose and a list of blocks (goto, shoot, collect, ...).
 * Files live in /sdcard/FIRST/auto_plans/<name>.json.  RED side only: poses are Pedro
 * coordinates as drawn (nothing is mirrored; the alliance setting only picks the AprilTag cluster).
 *
 * load() checks the whole file (block types, required numbers) so a bad plan fails at init,
 * where the menu shows why, rather than halfway through a match.
 *
 * Named points: a start pose or goto with a "pointId" is LINKED to a named point.  The points live in
 * /sdcard/FIRST/auto_points.json (pushed on its own with `plan_push.py push-points`) and load() copies
 * each linked pose's x, y and heading from there, so editing a point moves it in every plan that uses
 * it.  The numbers saved in the plan are only a cache for the editor and are NOT used for a linked pose:
 * a missing points file or a missing point fails the load, so a plan never runs on stale positions.
 */
public class AutoPlan {

    public static final String FOLDER = "auto_plans";
    public static final String POINTS_FILE = "auto_points.json";
    public static final double FIELD_IN = 144;

    public final String name;
    public final Pose startPose;
    public final JSONArray blocks;
    public final int blockCount;            // every block, including those inside groups and branches
    public final List<String> warnings = new ArrayList<>();
    /** What the lookup used, for the init screen: e.g. "points: 11 (14:32:05)", or "points: none used". */
    public final String pointsInfo;

    private int counted;
    private final java.util.Set<String> flagsSet = new java.util.HashSet<>(), flagsTested = new java.util.HashSet<>();
    private final Map<String, JSONObject> points;   // id -> {name, x, y}; null if the plan links no point

    private AutoPlan(String name, JSONObject json) throws Exception {
        this.name = name;
        JSONObject sp = json.getJSONObject("startPose");
        boolean linked = usesPoints(json);
        File pf = pointsFile();
        if (linked) {
            this.points = readPoints(pf);
            this.pointsInfo = "points: " + points.size() + " ("
                    + new SimpleDateFormat("MMM d HH:mm:ss", Locale.US).format(new Date(pf.lastModified())) + ")";
        } else {
            this.points = null;
            this.pointsInfo = "points: none used";
        }
        resolve(sp, "startPose");
        PoseFactory poses = PoseFactory.degrees();
        this.startPose = poses.of(sp.getDouble("x"), sp.getDouble("y"), sp.getDouble("headingDeg"));
        checkPoint("startPose", sp.getDouble("x"), sp.getDouble("y"));
        this.blocks = json.getJSONArray("blocks");
        check(blocks, "blocks");
        this.blockCount = counted;
        for (String f : flagsTested) if (!flagsSet.contains(f)) warnings.add("flag '" + f + "' is tested by an ifFlag but nothing sets it (always not set)");
        for (String f : flagsSet) if (!flagsTested.contains(f)) warnings.add("flag '" + f + "' is set but never tested");
    }

    public static File pointsFile() {
        return new File(AppUtil.FIRST_FOLDER, POINTS_FILE);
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

    // == Named points ==========================================================

    /** True if any start pose or goto in the plan has a pointId. */
    private static boolean usesPoints(Object node) {
        if (node instanceof JSONObject) {
            JSONObject o = (JSONObject) node;
            if (o.has("pointId") && o.has("x")) return true;
            for (java.util.Iterator<String> it = o.keys(); it.hasNext(); ) {
                if (usesPoints(o.opt(it.next()))) return true;
            }
        } else if (node instanceof JSONArray) {
            JSONArray a = (JSONArray) node;
            for (int i = 0; i < a.length(); i++) if (usesPoints(a.opt(i))) return true;
        }
        return false;
    }

    private static Map<String, JSONObject> readPoints(File pf) throws Exception {
        if (!pf.isFile()) {
            throw new Exception("plan uses named points but " + pf.getName()
                    + " is not on the hub (python tools/plan_push.py push-points)");
        }
        byte[] bytes = new byte[(int) pf.length()];
        try (FileInputStream in = new FileInputStream(pf)) {
            int off = 0;
            while (off < bytes.length) {
                int n = in.read(bytes, off, bytes.length - off);
                if (n < 0) break;
                off += n;
            }
        }
        JSONArray list = new JSONObject(new String(bytes, "UTF-8")).getJSONArray("points");
        Map<String, JSONObject> map = new HashMap<>();
        for (int i = 0; i < list.length(); i++) {
            JSONObject p = list.getJSONObject(i);
            p.getDouble("x"); p.getDouble("y");
            map.put(p.getString("id"), p);
        }
        return map;
    }

    /** If the pose is linked (has a pointId), copy x and y from its named point (the heading stays the pose's own); fail if it is gone. */
    private void resolve(JSONObject pose, String at) throws Exception {
        String id = pose.optString("pointId", "");
        if (id.isEmpty()) return;
        JSONObject p = points.get(id);
        if (p == null) {
            String label = pose.optString("point", "");
            throw new Exception(at + ": point " + id + (label.isEmpty() ? "" : " '" + label + "'")
                    + " is not in " + POINTS_FILE + " (deleted? relink it in the planner and push again)");
        }
        pose.put("x", p.getDouble("x"));
        pose.put("y", p.getDouble("y"));
    }

    // == Checking ==============================================================

    private static final List<String> TYPES = Arrays.asList(
            "goto", "shoot", "collect", "jiggle", "prune", "flower", "wait", "checkHive", "waitHiveUp", "waitHiveDown", "setFlag", "ifFlag",
            "parallel", "sequence", "path");

    private void check(JSONArray list, String where) throws Exception {
        for (int i = 0; i < list.length(); i++) {
            JSONObject b = list.getJSONObject(i);
            String type = b.getString("type");
            String at = where + "[" + (i + 1) + "] " + type;
            counted++;
            if (!TYPES.contains(type)) throw new Exception(at + ": unknown block type");
            switch (type) {
                case "goto":
                    checkGoto(b, at);
                    break;
                case "path":
                    JSONArray legs = b.getJSONArray("blocks");
                    if (legs.length() == 0) throw new Exception(at + ": a path needs at least one goto");
                    for (int l = 0; l < legs.length(); l++) {
                        JSONObject leg = legs.getJSONObject(l);
                        if (!"goto".equals(leg.getString("type")))
                            throw new Exception(at + "[" + (l + 1) + "]: a path can only hold gotos");
                        counted++;
                        checkGoto(leg, at + "[" + (l + 1) + "] goto");
                    }
                    break;
                case "flower":
                    String pos = b.getString("position");
                    if (!pos.equals("up") && !pos.equals("down"))
                        throw new Exception(at + ": position must be up or down");
                    break;
                case "checkHive":
                    check(b.getJSONArray("ifUp"), at + ".ifUp");
                    check(b.getJSONArray("ifTipped"), at + ".ifTipped");
                    { String ns = b.optString("notSeen", "tipped");
                      if (!ns.equals("tipped") && !ns.equals("up")) throw new Exception(at + ": notSeen must be tipped or up"); }
                    if (!b.optString("remember", "").trim().isEmpty()) flagsSet.add(b.getString("remember").trim());
                    break;
                case "setFlag":
                    if (b.optString("flag", "").trim().isEmpty()) throw new Exception(at + ": needs a flag name");
                    flagsSet.add(b.getString("flag").trim());
                    break;
                case "ifFlag":
                    if (b.optString("flag", "").trim().isEmpty()) throw new Exception(at + ": needs a flag name");
                    flagsTested.add(b.getString("flag").trim());
                    check(b.getJSONArray("ifSet"), at + ".ifSet");
                    check(b.getJSONArray("ifNotSet"), at + ".ifNotSet");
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

    /** A goto (alone or inside a path): numbers, linked point, at most 2 via points, and a timeout > 0 (no default). */
    private void checkGoto(JSONObject b, String at) throws Exception {
        String label = b.optString("label", "");
        String where = label.isEmpty() ? at : at + " '" + label + "'";
        resolve(b, where);
        b.getDouble("x"); b.getDouble("y"); b.getDouble("headingDeg");
        if (!b.has("timeoutMs") || b.optDouble("timeoutMs", 0) <= 0)
            throw new Exception(where + ": needs a timeout (timeoutMs above 0)");
        checkPoint(at, b.getDouble("x"), b.getDouble("y"));
        JSONArray via = b.optJSONArray("via");
        if (via != null) {
            if (via.length() > 2) throw new Exception(where + ": at most 2 via points");
            // A via only bends the curve, so it may lie past the centre line (some paths need it; Mr Phil,
            // 2026-12-27): its numbers are read (a bad one fails the load) but not checked against the field.
            // Stinger and check.py check the robot's footprint along the path instead.
            for (int v = 0; v < via.length(); v++) {
                via.getJSONObject(v).getDouble("x"); via.getJSONObject(v).getDouble("y");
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
