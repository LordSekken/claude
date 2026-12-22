#!/usr/bin/env python3
"""DiRT Rally 2.0 stage -> our racing line, from the player's own unpacked files.

Reads the EGO binary XML files of one stage route (ai_track.xml, the co-driver file) and the plain
track_spline.xml, and writes
  racing_line.json   the shape DriftGame already reads (closed=false, points [x, y, z, speed m/s]) plus
                     per-point road limits (distance from the centre line to the left / right road edge)
  pacenotes.json     the co-driver calls with their distance along the stage
  ai_track.txt / codriver.txt   readable text of the binary XML (optional, --text)

Own code, written from looking at the files; nothing from the game is copied here. The input and output
data is the game's content: keep it out of git (it goes to E:\\dr2_extract\\...).

Binary XML layout (little endian), found by inspection:
  header: three chunk headers (tag u32 = 0x7252221a / 17 / 1d, size u32). The first chunk's size is the file
          size minus 8; the 0x1d chunk's size is the length of the string block that follows (at byte 24).
  strings: NUL terminated, padded to 4 bytes.
  chunk 0x1e: u32 offset of every string in that block (strings are referred to by index).
  chunk 0x1b: node records, 6 x u32 = name, text, n_attrs, first_attr, n_children, first_child.
              Children of a node are consecutive node records; text is a string index (0 = none).
  chunk 0x1c: attribute pairs (name string index, value string index), indexed by first_attr.

Usage:
  py -3.13 dr2_stage.py <route dir> <out dir> [--step 10] [--text]
  py -3.13 dr2_stage.py --dump <binary xml file> <out txt>
"""
import json
import math
import os
import re
import struct
import sys

TAG_BASE = 0x72522200
G = 9.81


# ---------------------------------------------------------------------------------------- binary XML

class Node:
    __slots__ = ("name", "text", "attrs", "children")

    def __init__(self, name, text="", attrs=None, children=None):
        self.name = name
        self.text = text
        self.attrs = attrs or {}
        self.children = children or []

    def find(self, name):
        for c in self.children:
            if c.name == name:
                return c
        return None

    def findall(self, name):
        return [c for c in self.children if c.name == name]


def read_bxml(data):
    """Parses EGO binary XML bytes into a Node tree."""
    if len(data) < 24 or struct.unpack_from("<I", data, 0)[0] != TAG_BASE + 0x1A:
        raise ValueError("not an EGO binary XML file")
    str_size = struct.unpack_from("<I", data, 20)[0]
    strings = data[24:24 + str_size]
    off = 24 + str_size
    chunks = {}
    while off + 8 <= len(data):
        tag, size = struct.unpack_from("<II", data, off)
        if tag & ~0xFF != TAG_BASE:
            raise ValueError("bad chunk tag %#x at %d" % (tag, off))
        chunks[tag & 0xFF] = (off + 8, size)
        off += 8 + size
    for need in (0x1E, 0x1B, 0x1C):
        if need not in chunks:
            raise ValueError("missing chunk %#x" % need)
    o, size = chunks[0x1E]
    offsets = struct.unpack_from("<%dI" % (size // 4), data, o)

    def s(i):
        a = offsets[i]
        return strings[a:strings.index(b"\0", a)].decode("latin-1")

    o, size = chunks[0x1B]
    records = [struct.unpack_from("<6I", data, o + i * 24) for i in range(size // 24)]
    o, size = chunks[0x1C]
    pairs = struct.unpack_from("<%dI" % (size // 4), data, o)

    nodes = []
    for name, text, n_attr, a0, n_child, c0 in records:
        attrs = {s(pairs[2 * (a0 + k)]): s(pairs[2 * (a0 + k) + 1]) for k in range(n_attr)}
        nodes.append((Node(s(name), s(text) if text else "", attrs), n_child, c0))
    for node, n_child, c0 in nodes:
        node.children = [nodes[c0 + k][0] for k in range(n_child)]
    return nodes[0][0]


def write_bxml(root):
    """Inverse of read_bxml (used by the tests to build made-up files)."""
    strings = []
    index = {}

    def sid(x):
        if x not in index:
            index[x] = len(strings)
            strings.append(x)
        return index[x]

    sid("")
    order = []
    queue = [root]
    while queue:   # breadth first: the children of a node are consecutive records
        n = queue.pop(0)
        order.append(n)
        queue.extend(n.children)
    pos = {id(n): i for i, n in enumerate(order)}
    pairs = []
    recs = []
    for n in order:
        a0 = len(pairs) // 2
        for k, v in n.attrs.items():
            pairs += [sid(k), sid(str(v))]
        recs.append((sid(n.name), sid(n.text) if n.text else 0, len(n.attrs), a0, len(n.children),
                     pos[id(n.children[0])] if n.children else 0))
    block = b""
    offsets = []
    for x in strings:
        offsets.append(len(block))
        block += x.encode("latin-1") + b"\0"
    block += b"\0" * (-len(block) % 4)
    c1e = struct.pack("<%dI" % len(offsets), *offsets)
    c1b = b"".join(struct.pack("<6I", *r) for r in recs)
    c1c = struct.pack("<%dI" % len(pairs), *pairs)
    body = (struct.pack("<II", TAG_BASE + 0x17, len(c1b)) + struct.pack("<II", TAG_BASE + 0x1D, len(block)) + block +
            struct.pack("<II", TAG_BASE + 0x1E, len(c1e)) + c1e + struct.pack("<II", TAG_BASE + 0x1B, len(c1b)) + c1b +
            struct.pack("<II", TAG_BASE + 0x1C, len(c1c)) + c1c)
    return struct.pack("<II", TAG_BASE + 0x1A, len(body)) + body


def to_text(node, depth=0, out=None):
    """Readable XML-like text of a Node tree."""
    top = out is None
    out = [] if out is None else out
    attrs = "".join(' %s="%s"' % (k, v) for k, v in node.attrs.items())
    pad = "  " * depth
    if node.children:
        out.append("%s<%s%s>%s" % (pad, node.name, attrs, node.text))
        for c in node.children:
            to_text(c, depth + 1, out)
        out.append("%s</%s>" % (pad, node.name))
    else:
        out.append("%s<%s%s>%s</%s>" % (pad, node.name, attrs, node.text, node.name) if node.text else "%s<%s%s/>" % (pad, node.name, attrs))
    return "\n".join(out) + "\n" if top else out


# ------------------------------------------------------------------------------------ stage data

def _floats(text):
    return [float(x) for x in text.split()]


def parse_ai_track(root):
    """-> (gates, brakes). gate = {pos (x, y, z), normal (x, y, z), left, right, line} with left/right the
    distances along `normal` from the gate position to the road edges; brake = {gate, min_speed, max_speed, hold_gate}."""
    gates = []
    gnode = root.find("track").find("gates")
    for g in gnode.findall("gate"):
        pos = _floats(g.find("position").text)
        nrm = _floats(g.find("normal").text)
        limits = {}
        for w in g.find("waypoints").findall("waypoint"):
            limits[w.attrs["type"]] = float(w.attrs["length"])
        gates.append({"pos": pos, "normal": nrm, "left": limits.get("left_track_limit", 0.0),
                      "right": limits.get("right_track_limit", 0.0), "line": limits.get("racing_line", None)})
    holds = {}
    hl = root.find("track").find("hold_lines")
    for h in (hl.findall("hold_line") if hl is not None else []):
        holds[int(h.attrs["id"])] = int(h.attrs["gate_id"])
    brakes = []
    bl = root.find("track").find("brake_lines")
    for b in (bl.findall("brake_line") if bl is not None else []):
        d = b.find("brake_data")
        if d is None:
            continue
        brakes.append({"gate": int(b.attrs["gate_id"]), "min_speed": float(d.attrs["min_speed"]), "max_speed": float(d.attrs["max_speed"]),
                       "hold_gate": holds.get(int(d.attrs.get("hold_line_id", -1)))})
    return gates, brakes


def parse_spline(text, section="CentralSplineOriginal"):
    """Control points [(x, y, z, fx, fy, fz)] of one spline of track_spline.xml."""
    start = text.index("<%s>" % section)
    block = text[start:text.index("</%s>" % section, start)]
    pts = []
    for m in re.finditer(r'<cp posX="([-\d.eE+]+)" posY="([-\d.eE+]+)" posZ="([-\d.eE+]+)" forX="([-\d.eE+]+)" forY="([-\d.eE+]+)" forZ="([-\d.eE+]+)"', block):
        pts.append(tuple(float(v) for v in m.groups()))
    return pts


def parse_pacenotes(root):
    """-> {cutoff, finish_call, calls: [{distance, audio, subcalls: [{type, angle, delay, link}]}]}"""
    info = root.find("shakedown_info")
    out = {"cutoff_distance": float(info.attrs.get("cutoffDistance", 0)) if info is not None else 0.0,
           "finish_call_distance": float(info.attrs.get("finishCallDistance", 0)) if info is not None else 0.0, "calls": []}
    for c in root.find("codriver_calls").findall("call"):
        subs = [{"type": int(s.attrs.get("type", 0)), "angle": float(s.attrs.get("angle", 0)), "delay_ms": float(s.attrs.get("delay", 0)),
                 "link": float(s.attrs.get("distanceLink", 0))} for s in c.findall("subcall")]
        out["calls"].append({"distance": float(c.attrs.get("distanceAlongTrack", 0)), "audio": c.attrs.get("audioName", ""), "subcalls": subs})
    return out


def dedupe_cps(cps, tol=0.06, look=60):
    """The stored central spline repeats stretches: now and then (59 times on Wales route 0) it jumps back onto
    control points it already passed and runs over them again, which made it 17 % longer than the road (12.3 km against
    10.5 km by the AI gates). When a point lands on one of the last `look` kept points, the points after that one are
    dropped, so each stretch is kept once."""
    out = []
    for c in cps:
        hit = None
        for j in range(len(out) - 1, max(-1, len(out) - 1 - look), -1):
            if math.dist(out[j][:3], c[:3]) < tol:
                hit = j
                break
        if hit is not None:
            del out[hit + 1:]
        else:
            out.append(c)
    return out


def resample(cps, step):
    """Cubic Hermite through the control points (tangent = forward vector x chord), a point every ~step m.
    -> (points [(x, y, z)], arclength [m])."""
    pts = []
    for i in range(len(cps) - 1):
        p0, p1 = cps[i][:3], cps[i + 1][:3]
        chord = math.dist(p0, p1)
        n = max(1, int(round(chord / step)))
        t0 = [c * chord for c in cps[i][3:6]]
        t1 = [c * chord for c in cps[i + 1][3:6]]
        for k in range(n):
            u = k / n
            h00, h10, h01, h11 = 2 * u**3 - 3 * u**2 + 1, u**3 - 2 * u**2 + u, -2 * u**3 + 3 * u**2, u**3 - u**2
            pts.append(tuple(h00 * p0[j] + h10 * t0[j] + h01 * p1[j] + h11 * t1[j] for j in range(3)))
    pts.append(tuple(cps[-1][:3]))
    pts = [p for i, p in enumerate(pts) if i == 0 or math.dist(p, pts[i - 1]) > 0.25 * step or i == len(pts) - 1]   # joins can double up
    s = [0.0]
    for i in range(1, len(pts)):
        s.append(s[-1] + math.dist(pts[i], pts[i - 1]))
    return pts, s


def _nearest_gate(p, gates, hint, window):
    """Index of the gate whose road centre is nearest to p (XZ), searching around `hint` first."""
    best, bd = hint, float("inf")
    lo, hi = max(0, hint - window), min(len(gates), hint + window + 1)
    for i in range(lo, hi):
        c = gate_centre(gates[i])
        d = (c[0] - p[0]) ** 2 + (c[2] - p[2]) ** 2
        if d < bd:
            best, bd = i, d
    if bd > 40.0 ** 2:   # lost: search everywhere
        for i, g in enumerate(gates):
            c = gate_centre(g)
            d = (c[0] - p[0]) ** 2 + (c[2] - p[2]) ** 2
            if d < bd:
                best, bd = i, d
    return best, math.sqrt(bd)


def gate_centre(g):
    half = 0.5 * (g["left"] + g["right"])
    return (g["pos"][0] + g["normal"][0] * half, g["pos"][1], g["pos"][2] + g["normal"][2] * half)


def speed_profile(s, corner_events, cruise, brake_decel=8.0, accel=4.0):
    """Speed per point from corner events [(s_corner, s_hold_end, v_min)]: slow to v_min at the corner (braking at
    brake_decel from the cruise speed), hold it to s_hold_end, then accelerate away at `accel`. Capped at `cruise`."""
    v = []
    for x in s:
        best = cruise
        for sc, sh, vm in corner_events:
            if x <= sc:
                best = min(best, math.sqrt(vm * vm + 2 * brake_decel * (sc - x)))
            elif x <= sh:
                best = min(best, vm)
            else:
                best = min(best, math.sqrt(vm * vm + 2 * accel * (x - sh)))
        v.append(best)
    return v


def extend_to_gates(cps, gates):
    """The spline starts and ends a little inside the stage (Wales route 0: 183 m after the start, ~100 m before the
    finish); the AI gates cover the whole stage. Adds the gate centres before the first / after the last spline point."""
    def nearest(p):
        return min(range(len(gates)), key=lambda i: (gate_centre(gates[i])[0] - p[0]) ** 2 + (gate_centre(gates[i])[2] - p[2]) ** 2)
    g0, g1 = nearest(cps[0]), nearest(cps[-1])
    if g1 < g0:
        return cps
    def cp(c, a, b):   # control point at c, facing from a to b
        f = [b[j] - a[j] for j in range(3)]
        n = math.sqrt(sum(x * x for x in f)) or 1.0
        return (c[0], c[1], c[2], f[0] / n, f[1] / n, f[2] / n)
    head = [gate_centre(gates[i]) for i in range(0, g0)]
    tail = [gate_centre(gates[i]) for i in range(g1 + 1, len(gates))]
    out = []
    for i, c in enumerate(head):
        out.append(cp(c, c, head[i + 1] if i + 1 < len(head) else cps[0][:3]))
    out += list(cps)
    for c in tail:
        out.append(cp(c, out[-1][:3], c))
    return out


def build_stage(cps, gates, brakes, notes=None, step=10.0, brake_decel=8.0, accel=4.0, extend=True):
    """-> (racing_line dict, pacenotes dict or None, report dict)."""
    raw_length = sum(math.dist(cps[i][:3], cps[i - 1][:3]) for i in range(1, len(cps)))
    n_raw = len(cps)
    cps = dedupe_cps(cps)
    removed = n_raw - len(cps)
    if extend:
        cps = extend_to_gates(cps, gates)
    pts, s = resample(cps, step)
    # Width: the gate nearest to each point gives the road edges along its normal; the point's offset from the
    # gate's left edge splits the width into a left and a right limit around the point.
    limits = []
    gi = 0
    covered = 0
    point_gate = []
    for p in pts:
        gi, dist = _nearest_gate(p, gates, gi, 12)
        g = gates[gi]
        off = (p[0] - g["pos"][0]) * g["normal"][0] + (p[2] - g["pos"][2]) * g["normal"][2]   # from the left edge
        left = max(off - g["left"], 0.0)
        right = max(g["right"] - off, 0.0)
        if dist > 30.0:
            left = right = 0.5 * (g["right"] - g["left"])   # off the AI's coverage: no information
        else:
            covered += 1
        limits.append((round(left, 2), round(right, 2)))
        point_gate.append(gi)
    # Speed: gate id -> arclength along our line (first point nearest to the gate).
    gate_s = {}
    for k, gi_ in enumerate(point_gate):
        gate_s.setdefault(gi_, s[k])
    def s_of(g):
        keys = sorted(gate_s)
        if g in gate_s:
            return gate_s[g]
        near = min(keys, key=lambda x: abs(x - g))
        return gate_s[near]
    events = []
    for b in brakes:
        sc = s_of(b["gate"])
        sh = s_of(b["hold_gate"]) if b["hold_gate"] is not None else sc
        events.append((sc, max(sh, sc), b["min_speed"]))
    cruise = max([b["max_speed"] for b in brakes] or [30.0])
    speed = speed_profile(s, events, cruise, brake_decel, accel)
    # Stage distance (what the pacenotes use) = distance along the AI gates from gate 0; the line starts a little later.
    gate_dist = [0.0]
    for i in range(1, len(gates)):
        gate_dist.append(gate_dist[-1] + math.dist(gates[i]["pos"], gates[i - 1]["pos"]))
    stage_offset = gate_dist[point_gate[0]]
    line = {"format": "drift_lab_racing_line_1", "closed": False, "length": round(s[-1], 1), "speed_source": "dr2_ai_brake_lines_derived",
            "stage_distance_at_start": round(stage_offset, 1),
            "frame": "dr2_world", "columns": ["x", "y", "z", "speed_ms"], "limit_columns": ["left_m", "right_m"],
            "points": [[round(p[0], 2), round(p[1], 2), round(p[2], 2), round(v, 1)] for p, v in zip(pts, speed)], "limits": [list(l) for l in limits]}
    widths = [l + r for l, r in limits]
    report = {"points": len(pts), "length_m": s[-1], "raw_spline_length_m": raw_length, "spline_points_removed": removed, "gate_path_m": gate_dist[-1], "stage_offset_m": stage_offset, "width_min": min(widths), "width_max": max(widths), "speed_min": min(speed), "speed_max": max(speed),
              "covered_by_ai": covered, "gates": len(gates), "brake_lines": len(brakes)}
    notes_out = None
    if notes is not None:
        notes_out = dict(notes, format="drift_lab_pacenotes_1", stage_distance_at_line_start=round(stage_offset, 1),
                         distance_basis="distance = distanceAlongTrack as stored (metres from the stage start, along the AI gates); "
                                        "line_distance = distance - stage_distance_at_line_start = metres along racing_line.json")
        notes_out["calls"] = [dict(c, line_distance=round(c["distance"] - stage_offset, 1)) for c in notes["calls"]]
    return line, notes_out, report


def build_from_route(route_dir, out_dir, step=10.0, text=False):
    with open(os.path.join(route_dir, "ai_track.xml"), "rb") as f:
        ai = read_bxml(f.read())
    with open(os.path.join(route_dir, "track_spline.xml"), encoding="utf-8") as f:
        cps = parse_spline(f.read())
    notes = None
    pn = [n for n in os.listdir(route_dir) if "codriver" in n and n.endswith(".xml")]
    if pn:
        with open(os.path.join(route_dir, sorted(pn)[0]), "rb") as f:
            cd = read_bxml(f.read())
        notes = parse_pacenotes(cd)
        if text:
            os.makedirs(out_dir, exist_ok=True)
            with open(os.path.join(out_dir, "codriver.txt"), "w", encoding="utf-8") as f:
                f.write(to_text(cd))
    gates, brakes = parse_ai_track(ai)
    line, notes_out, report = build_stage(cps, gates, brakes, notes, step)
    os.makedirs(out_dir, exist_ok=True)
    with open(os.path.join(out_dir, "racing_line.json"), "w", encoding="utf-8") as f:
        json.dump(line, f)
    if notes_out is not None:
        with open(os.path.join(out_dir, "pacenotes.json"), "w", encoding="utf-8") as f:
            json.dump(notes_out, f, indent=1)
    if text:
        with open(os.path.join(out_dir, "ai_track.txt"), "w", encoding="utf-8") as f:
            f.write(to_text(ai))
    return line, notes_out, report


def main(argv):
    if len(argv) >= 3 and argv[0] == "--dump":
        with open(argv[1], "rb") as f:
            text = to_text(read_bxml(f.read()))
        with open(argv[2], "w", encoding="utf-8") as f:
            f.write(text)
        print("wrote", argv[2], len(text), "chars")
        return 0
    if len(argv) < 2:
        print(__doc__)
        return 2
    step = float(argv[argv.index("--step") + 1]) if "--step" in argv else 10.0
    line, notes, r = build_from_route(argv[0], argv[1], step, "--text" in argv)
    print("length %.0f m, %d points, width %.1f-%.1f m, speed %.1f-%.1f m/s (%.0f-%.0f km/h)" % (
        r["length_m"], r["points"], r["width_min"], r["width_max"], r["speed_min"], r["speed_max"], r["speed_min"] * 3.6, r["speed_max"] * 3.6))
    print("points inside AI gate coverage: %d of %d; gates %d, brake lines %d" % (r["covered_by_ai"], r["points"], r["gates"], r["brake_lines"]))
    print("raw spline %.0f m -> %d repeated points removed -> line %.0f m; AI gate path %.0f m; line starts %.0f m into the stage" % (
        r["raw_spline_length_m"], r["spline_points_removed"], r["length_m"], r["gate_path_m"], r["stage_offset_m"]))
    if notes:
        for c in notes["calls"][:3]:
            print("pacenote", c)
    return 0


if __name__ == "__main__":
    sys.exit(main(sys.argv[1:]))
