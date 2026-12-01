#!/usr/bin/env python3
"""Convert Turtle Tracer .turt files into one path class per file-name group.

Each sub-folder of /turt_files is a group (turt_files/G1A/start.turt, turt_files/G1A/2.turt ->
group "G1A"); the file names are just the path names.  Each group becomes
TeamCode/.../teamcode/paths/Path_<Group>.java.  Every folder needs exactly one start.turt; its
starting position becomes getStartPose().  Within a group the files are sorted (numbers in
natural order, so 2 comes before 10) and each becomes a method path_<name>().

It also writes paths/AutoRoutine.java, an enum with one entry per path FAMILY that the auto setup
menu (util/AutoConfig) lists and GFORCE_Auto runs.  A group named <Family>_NT (e.g. Fred_NT) is the
no-turret version of <Family> (Fred); the menu's "Use turret" option picks which one runs.

A new Path_<Group>.java is created from the template Path_GroupName.java (or, if that file
is gone, from any existing Path_*.java).  After that,
everything above the "Do not change anything above this line" banner is left alone (so
autoCommand() can be edited by hand) and everything below it is regenerated on every run.

Usage:  python tools/turt2java.py
"""

import json
import math
import re
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
TURT_DIR = ROOT / "turt_files"
PATHS_DIR = ROOT / "TeamCode/src/main/java/org/firstinspires/ftc/teamcode/paths"
TEMPLATE_NAME = "GroupName"          # Path_GroupName.java is the template for new groups
START_SUFFIX = "start"
NO_TURRET_TAG = "_NT"           # Fred_NT is the no-turret version of family Fred

BANNER_TEXT = "Do not change anything above this line"
BANNER_RULE = "// ===="

JAVA_KEYWORDS = {
    "abstract", "assert", "boolean", "break", "byte", "case", "catch", "char", "class", "const",
    "continue", "default", "do", "double", "else", "enum", "extends", "final", "finally", "float",
    "for", "goto", "if", "implements", "import", "instanceof", "int", "interface", "long", "native",
    "new", "package", "private", "protected", "public", "return", "short", "static", "strictfp",
    "super", "switch", "synchronized", "this", "throw", "throws", "transient", "try", "void",
    "volatile", "while", "true", "false", "null",
}


class TurtError(Exception):
    pass


def identifier(text):
    """Turn free text ("Path 1", "Auto1") into a lowerCamelCase Java identifier."""
    words = re.findall(r"[A-Za-z0-9]+", text)
    if not words:
        return ""
    name = words[0][0].lower() + words[0][1:] + "".join(w[0].upper() + w[1:] for w in words[1:])
    if name[0].isdigit() or name in JAVA_KEYWORDS:
        name = "_" + name
    return name


def num(value):
    """Format a number the way the visualizer does: 4 decimals, no trailing zeros."""
    text = f"{round(float(value), 4):.4f}".rstrip("0").rstrip(".")
    return "0" if text in ("-0", "") else text


def normalize_deg(deg):
    """Wrap an angle into (-180, 180]."""
    deg = math.fmod(deg, 360)
    if deg > 180:
        deg -= 360
    elif deg <= -180:
        deg += 360
    return deg


def bezier(points, t):
    pts = list(points)
    while len(pts) > 1:
        pts = [((1 - t) * a[0] + t * b[0], (1 - t) * a[1] + t * b[1]) for a, b in zip(pts, pts[1:])]
    return pts[0]


def end_tangent_deg(points):
    """Direction of travel at the end of a segment (sampled like the visualizer's export)."""
    ax, ay = bezier(points, 0.99)
    bx, by = points[-1]
    return math.degrees(math.atan2(by - ay, bx - ax))


def first_key(mapping, *keys):
    for key in keys:
        if key in mapping:
            return mapping[key]
    raise TurtError(f"heading is missing one of {keys}: {mapping}")


def line_heading(line):
    """Heading of a line, from the layouts Turtle Tracer writes.

    The heading the editor shows for a path is stored on the line's endPoint ("heading":
    "linear" plus startDeg / endDeg / degrees).  The "heading" object on the line itself can be
    stale (it is not updated when the angles are edited), so the endPoint wins and the object
    is only a fallback.
    """
    end = line.get("endPoint", {})
    if isinstance(end.get("heading"), str):
        merged = {k: v for k, v in end.items() if k not in ("x", "y")}
        merged["type"] = merged.pop("heading")
        return merged
    heading = line.get("heading")
    if isinstance(heading, dict):
        return heading
    return {}


def line_max_speed(line):
    """Speed cap (in/s) set on a line, or None.

    Turtle Tracer writes it as "maxSpeed" or "chainMaxSpeed"; any key ending in maxSpeed counts,
    and if there are several the lowest wins.
    """
    speeds = [v for k, v in line.items()
              if k.lower().endswith("maxspeed") and isinstance(v, (int, float)) and not isinstance(v, bool) and v > 0]
    return min(speeds) if speeds else None


def ordered_lines(data):
    """Lines in the order given by the sequence list (waits and other entries are skipped)."""
    lines = data.get("lines", [])
    sequence = [s for s in data.get("sequence", []) if s.get("kind") == "path"]
    if not sequence:
        return lines
    by_id = {line.get("id"): line for line in lines}
    try:
        return [by_id[s["lineId"]] for s in sequence]
    except KeyError as missing:
        raise TurtError(f"sequence refers to unknown line {missing}")


def build_method(turt_path, method, is_start):
    data = json.loads(turt_path.read_text(encoding="utf-8"))
    start = data["startPoint"]
    start_deg = first_key(start, "headingDeg", "startDeg", "degrees")
    # A linear first line starts at its own startDeg, so the start pose takes that heading.
    first = ordered_lines(data)[:1]
    if first:
        first_heading = line_heading(first[0])
        if first_heading.get("type") == "linear" and "startDeg" in first_heading:
            start_deg = first_heading["startDeg"]
    poses = [("start", start["x"], start["y"], start_deg)]
    segments = []
    line_names = []                     # each line's end-point name, for telemetry
    used = {"start", "robot", "poseFactory", method + "Path"}

    def unique(name):
        candidate, n = name, 2
        while candidate in used:
            candidate, n = f"{name}_{n}", n + 1
        used.add(candidate)
        return candidate

    prev_name, prev_xy, prev_deg = "start", (start["x"], start["y"]), start_deg

    for index, line in enumerate(ordered_lines(data), start=1):
        if "endPoint" not in line:
            raise TurtError(f"line {index} (kind '{line.get('kind')}') has no endPoint")
        name = unique(identifier(line.get("name") or "") or f"point{index}")
        end = line["endPoint"]
        end_xy = (end["x"], end["y"])
        controls = [(c["x"], c["y"]) for c in line.get("controlPoints", [])]
        shape = [prev_xy] + controls + [end_xy]

        heading = line_heading(line)
        kind = heading.get("type")
        if kind == "linear":
            # The path starts at this line's startDeg and ends at its endDeg; the heading
            # comes from the poses, so the start/end poses carry those angles.
            end_deg = heading["endDeg"]
            from_name = prev_name
            if not math.isclose(normalize_deg(heading["startDeg"] - prev_deg), 0, abs_tol=1e-6):
                # The previous pose ended at a different heading, so add a pose at the
                # same spot that has this line's startDeg.
                from_name = unique(f"{name}From")
                poses.append((from_name, prev_xy[0], prev_xy[1], heading["startDeg"]))
            interpolation = f".linear({from_name}, {name})"
        elif kind == "constant":
            end_deg = first_key(heading, "degrees", "deg", "constantDeg", "headingDeg")
            interpolation = f".constant({name})"
        elif kind in ("tangential", "tangent"):
            reverse = bool(heading.get("reverse"))
            end_deg = normalize_deg(end_tangent_deg(shape) + (180 if reverse else 0))
            interpolation = ".reverseTangent()" if reverse else ".tangent()"
        else:
            raise TurtError(f"line {index} has unsupported heading type '{kind}'")

        control_names = []
        for c_index, (cx, cy) in enumerate(controls, start=1):
            control_name = unique(f"{name}Control{c_index}")
            control_names.append(control_name)
            poses.append((control_name, cx, cy, 0))
        # Declare the end pose ahead of its control points, as the visualizer's export does.
        poses.insert(len(poses) - len(controls), (name, end["x"], end["y"], end_deg))

        if controls:
            geometry = f"curve({', '.join([prev_name] + control_names + [name])})"
        else:
            geometry = f"line({prev_name}, {name})"
        max_speed = line_max_speed(line)
        modifier = f".with(maxVelocity({num(max_speed)}))" if max_speed is not None else ""
        segments.append(geometry + interpolation + modifier)
        line_names.append(name)
        prev_name, prev_xy, prev_deg = name, end_xy, end_deg

    if not segments:
        raise TurtError("file contains no paths")

    out = [f"    // Generated from {turt_path.parent.name}/{turt_path.name}",
           f"    public FollowPathCommand {method}() {{"]
    for name, x, y, deg in poses:
        if name == "start" and is_start:
            out.append("        final Pose start = getStartPose();")
        else:
            out.append(f"        final Pose {name} = poseFactory.of({num(x)}, {num(y)}, {num(deg)});")
    out.append("")
    out.append(f"        Path {method}Path = Paths.path(")
    out.append(",\n".join(" " * 16 + s for s in segments))
    out.append("        );")
    out.append("")
    # NamedFollowPathCommand (same package) is a FollowPathCommand that also reports the path
    # and line names for telemetry.
    names = ", ".join(f'"{n}"' for n in line_names)
    # Telemetry name keeps the old <Group>_<name> form (G1A_NT_2).
    out.append(f"        return new NamedFollowPathCommand(robot, \"{turt_path.parent.name}_{turt_path.stem}\", "
               f"new String[] {{{names}}}, {method}Path);")
    out.append("    }")
    start_pose = (num(poses[0][1]), num(poses[0][2]), num(poses[0][3]))
    return "\n".join(out), start_pose


def natural_key(text):
    # (0, number) / (1, text) pairs, so a name that starts with a number and one that doesn't can be compared.
    return [(0, int(t), "") if t.isdigit() else (1, 0, t.lower()) for t in re.findall(r"\d+|\D+", text)]


def clean(text):
    return re.sub(r"[^A-Za-z0-9]+", "_", text).strip("_")


def header_of(text, source):
    """Lines up to and including the rule below the banner."""
    lines = text.splitlines()
    for i, line in enumerate(lines):
        if BANNER_TEXT in line:
            for j in range(i + 1, len(lines)):
                if lines[j].strip().startswith(BANNER_RULE):
                    return lines[:j + 1]
            break
    raise TurtError(f'could not find the "{BANNER_TEXT}" banner in {source}')


def read_text(path):
    raw = path.read_bytes()
    return raw.decode("utf-8"), ("\r\n" if b"\r\n" in raw else "\n")


def find_groups():
    """One group per sub-folder of turt_files; each file's stem (start, 1, 2...) is its suffix."""
    strays = sorted(p.name for p in TURT_DIR.glob("*.turt"))
    if strays:
        raise TurtError(f"{', '.join(strays)}: .turt files must be in a folder named after their group "
                        f"(turt_files/<Group>/<name>.turt)")
    groups = {}
    for folder in sorted(p for p in TURT_DIR.iterdir() if p.is_dir()):
        files = sorted(folder.glob("*.turt"), key=lambda p: natural_key(p.name))
        if files:
            groups[clean(folder.name)] = [(clean(p.stem), p) for p in files]
    return groups


def template_source(template_text):
    """(file name, text) to copy a new path class from: the template, else any existing path class."""
    if template_text is not None:
        return f"Path_{TEMPLATE_NAME}.java", template_text
    for path in sorted(PATHS_DIR.glob("Path_*.java")):
        return path.name, read_text(path)[0]
    raise TurtError(f"no template Path_{TEMPLATE_NAME}.java and no existing path class to copy from")


NEW_AUTO_COMMAND = """    public Command autoCommand() {

        SequentialCommandGroup auto = new SequentialCommandGroup();
        robot.setStartPose(getStartPose());

        // Add paths and other subsystem commands here
        return auto;
    }""".splitlines()


def replace_auto_command(header):
    """Swap the template's autoCommand() method for the empty one (NEW_AUTO_COMMAND)."""
    start = next((i for i, l in enumerate(header) if "public Command autoCommand()" in l), None)
    if start is None:
        raise TurtError("the template has no autoCommand() method to reset")
    end = next((j for j in range(start + 1, len(header)) if header[j] == "    }"), None)
    if end is None:
        raise TurtError("could not find the end of autoCommand() in the template")
    return header[:start] + NEW_AUTO_COMMAND + header[end + 1:]


def build_group(group, members, template_text):
    """Returns (file text, target path) for Path_<group>.java, or raises TurtError."""
    cls = f"Path_{group}"
    starts = [m for m in members if m[0].lower() == START_SUFFIX]
    if len(starts) != 1:
        raise TurtError(f"needs exactly one {START_SUFFIX}.turt file (found {len(starts)})")
    # The start file first, then the rest in natural order.
    ordered = starts + sorted((m for m in members if m not in starts), key=lambda m: natural_key(m[0]))

    methods, names = [], []
    for suffix, path in ordered:
        is_start = path is starts[0][1]
        method = f"path_{suffix}"
        try:
            code, pose = build_method(path, method, is_start)
        except TurtError as error:
            raise TurtError(f"{path.parent.name}/{path.name}: {error}")
        except (KeyError, TypeError, ValueError) as error:
            raise TurtError(f"{path.parent.name}/{path.name}: {error!r}")
        if is_start:
            marker = f"    // Generated from {path.parent.name}/{path.name}\n"
            code = code.replace(marker,
                                marker +
                                "    public Pose getStartPose() {\n"
                                f"        return poseFactory.of({', '.join(pose)}); // from start path in this name group\n"
                                "    }\n\n", 1)
        methods.append(code)
        names.append(method)

    # Lines with a maxSpeed in the .turt file get .with(maxVelocity(...)).  It must change the
    # follower's own Foresight config: Constants.foresightConfig() returns a fresh copy.
    methods.append(
        "    /** Caps path speed (in/s) on one line of a path; from maxSpeed in the .turt file. */\n"
        "    private com.pedropathing.config.Modifier maxVelocity(double inchesPerSec) {\n"
        "        return ((com.pedropathing.algorithm.Foresight) robot.drive.algorithm())\n"
        "                .config.maxVelocityConstraint.at(inchesPerSec);\n"
        "    }")

    target = PATHS_DIR / f"{cls}.java"
    if target.exists():
        header = header_of(read_text(target)[0], target.name)
    else:
        source_name, source_text = template_source(template_text)
        header = header_of(source_text, source_name)
        header = [l.replace(source_name[:-len(".java")], cls) for l in header]
        # A brand-new file gets an empty autoCommand() to fill in by hand.
        header = replace_auto_command(header)
    return "\n".join(header) + "\n\n" + "\n\n".join(methods) + "\n}\n", target


def words_of(group):
    """Split a CamelCase group name into words: G1A -> ['G', '1', 'A']."""
    return re.findall(r"[A-Z]+(?![a-z])|[A-Z]?[a-z]+|\d+", group) or [group]


# Menu label for a family's leading letter: G1A -> "Garden 1 A".
AREA_NAMES = {"G": "Garden", "L": "Loading"}


def menu_label(words):
    return " ".join([AREA_NAMES.get(words[0], words[0])] + words[1:])


def families(groups):
    """Pair turret and no-turret groups: {base: {"turret": group or None, "nt": group or None}}.

    A group whose name ends in _NT (Fred_NT) is the no-turret version of the family Fred.
    """
    result = {}
    for group in groups:
        if group.endswith(NO_TURRET_TAG) and len(group) > len(NO_TURRET_TAG):
            result.setdefault(group[:-len(NO_TURRET_TAG)], {})["nt"] = group
        else:
            result.setdefault(group, {})["turret"] = group
    return result


def build_routines(groups):
    """Text of AutoRoutine.java: one enum entry per family, for the auto setup menu.

    command(robot, useTurret) runs the Fred paths when useTurret is true and Fred exists,
    otherwise Fred_NT; if only one version exists it is used either way.
    """
    entries = []
    for base, versions in families(groups).items():
        words = words_of(base)
        const = "_".join(w.upper() for w in words)
        if const[0].isdigit():
            const = "_" + const
        turret, nt = versions.get("turret"), versions.get("nt")
        t_call = f"new Path_{turret}(robot).autoCommand()" if turret else None
        n_call = f"new Path_{nt}(robot).autoCommand()" if nt else None
        t_call = t_call or n_call
        n_call = n_call or t_call
        has_t, has_n = ("true" if turret else "false"), ("true" if nt else "false")
        entries.append(
            f'    {const}("{menu_label(words)}", {has_t}, {has_n}) {{\n'
            f"        public Command command(BiobuzzRobot robot, boolean useTurret) {{\n"
            f"            return useTurret ? {t_call} : {n_call};\n"
            f"        }}\n"
            f"    }}")
    return ("package org.firstinspires.ftc.teamcode.paths;\n\n"
            "import com.seattlesolvers.solverslib.command.Command;\n\n"
            "import org.firstinspires.ftc.teamcode.BiobuzzRobot;\n\n"
            "/**\n"
            " * Generated by tools/turt2java.py: one entry per path family (Fred, with Fred_NT as its\n"
            " * no-turret version).  Do not edit.\n"
            " */\n"
            "public enum AutoRoutine {\n"
            + ",\n".join(entries) + ";\n\n"
            "    public final String label;\n"
            "    /** Which versions have paths: with a turret, and without (_NT). */\n"
            "    public final boolean hasTurret, hasNoTurret;\n\n"
            "    AutoRoutine(String label, boolean hasTurret, boolean hasNoTurret) {\n"
            "        this.label = label;\n"
            "        this.hasTurret = hasTurret;\n"
            "        this.hasNoTurret = hasNoTurret;\n"
            "    }\n\n"
            "    public abstract Command command(BiobuzzRobot robot, boolean useTurret);\n\n"
            "    /** True if the chosen version exists (otherwise the other one runs). */\n"
            "    public boolean hasVersion(boolean useTurret) { return useTurret ? hasTurret : hasNoTurret; }\n"
            "}\n"), PATHS_DIR / "AutoRoutine.java"


def main():
    template = PATHS_DIR / f"Path_{TEMPLATE_NAME}.java"
    try:
        # Only needed to create a path class that does not exist yet.
        template_text, template_newline = read_text(template) if template.exists() else (None, "\n")
        groups = find_groups()
        if not groups:
            raise TurtError(f"no .turt files found in {TURT_DIR}")
    except TurtError as error:
        print(f"ERROR {error}")
        return 1

    outputs, failed = [], False
    for group, members in groups.items():
        try:
            text, target = build_group(group, members, template_text)
            outputs.append((text, target))
            print(f"  {group}/: {', '.join(p.name for _, p in members)} -> {target.name}")
        except TurtError as error:
            failed = True
            print(f"  {group}: ERROR {error}")

    if failed:
        print("No path files were updated. Fix the errors above and run again.")
        return 1

    outputs.append(build_routines(groups))

    for text, target in outputs:
        newline = read_text(target)[1] if target.exists() else template_newline
        new_bytes = text.replace("\n", newline).encode("utf-8")
        if target.exists() and target.read_bytes() == new_bytes:
            print(f"{target.name} is already up to date.")
        else:
            target.write_bytes(new_bytes)
            print(f"Wrote {target.name}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
