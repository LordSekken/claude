"""Adds suspension hardpoints and engine data from an AC car's data folder to a DriftGame car JSON.

Usage: python add_suspension_geometry.py <AC car data dir> <car.json>

Reads suspensions.ini (geom_f/geom_r, springs, dampers, ARB), aero.ini (wings) and engine.ini (cylinders,
firing order, limiter/idle, turbo boost, displacement or bore/stroke) into the car spec. If the AC car is
encrypted (data.acd only, no loose data/engine.ini) it is skipped with a note.

AC hardpoints are relative to the wheel centre, x towards the car centre, y up, z forward. DriftCore wants the
left wheel relative to its wheel centre in body axes (+X towards the car centre, +Y up, -Z forward): (x, y, -z).
"""
import json
import math
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ac_to_chrono import read_ini  # noqa: E402


def default_firing_order(cyl):
    """Common 4-stroke firing order (1-based)."""
    return {1: [1], 2: [1, 2], 3: [1, 2, 3], 4: [1, 3, 4, 2], 5: [1, 2, 4, 5, 3],
            6: [1, 5, 3, 6, 2, 4], 8: [1, 8, 4, 3, 6, 5, 7, 2],
            10: [1, 10, 9, 4, 3, 6, 5, 8, 7, 2],
            12: [1, 7, 5, 11, 3, 9, 6, 12, 2, 8, 4, 10]}.get(cyl, list(range(1, cyl + 1)))


def parse_firing_order(text, cyl):
    """"1-3-4-2", "1,5,3,6,2,4", "153624" -> [1, 3, 4, 2] ... Invalid -> common default."""
    compact = "".join(ch for ch in str(text) if ch.isdigit())
    out = []
    if cyl > 1 and len(compact) == cyl:
        out = [int(ch) for ch in compact]
        if sorted(out) != list(range(1, cyl + 1)):
            out = []
    if not out:
        run = ""
        for ch in str(text):
            if ch.isdigit():
                run += ch
            elif run:
                out.append(int(run))
                run = ""
        if run:
            out.append(int(run))
    if sorted(out) != list(range(1, cyl + 1)):
        return default_firing_order(cyl)
    return out


def _ini_any(ini, keys):
    for key in keys:
        for sec in ini.values():
            for k, v in sec.items():
                if k.upper() == key:
                    return v
    return None


def _ini_num(ini, keys, default=-1.0):
    v = _ini_any(ini, keys)
    if v is None:
        return default
    try:
        return float(str(v).split(",")[0].strip())
    except ValueError:
        return default


def _sec_num(sec, key, default=0.0):
    for k, v in sec.items():
        if k.upper() == key:
            try:
                return float(str(v).split(",")[0].strip())
            except ValueError:
                return default
    return default


def engine_data(data_dir):
    """Engine fields for the DriftCore sound model from AC data/engine.ini, or None if encrypted/missing."""
    eng_path = os.path.join(data_dir, "engine.ini")
    if not os.path.exists(eng_path):
        return None
    eng = read_ini(eng_path)
    cyl = int(_ini_num(eng, ["CYLINDERS", "NUM_CYLINDERS", "CYLINDER_COUNT", "N_CYLINDERS", "NUMBER_OF_CYLINDERS"]))
    if cyl < 1:
        cyl = 4
    cyl = max(1, min(12, cyl))
    fo_text = _ini_any(eng, ["FIRING_ORDER", "FIRINGORDER"])
    firing_order = parse_firing_order(fo_text, cyl) if fo_text is not None and str(fo_text).strip() else default_firing_order(cyl)
    bore = _ini_num(eng, ["BORE_MM", "BORE"])
    if 0 < bore <= 20:
        bore *= 10.0 if bore >= 1 else 1000.0   # cm or m -> mm
    stroke = _ini_num(eng, ["STROKE_MM", "STROKE"])
    if 0 < stroke <= 20:
        stroke *= 10.0 if stroke >= 1 else 1000.0
    disp = _ini_num(eng, ["DISPLACEMENT_L", "SWEPT_VOLUME_L"])
    if disp <= 0:
        cc = _ini_num(eng, ["DISPLACEMENT_CC", "ENGINE_DISPLACEMENT", "DISPLACEMENT"])
        if cc > 0:
            disp = cc / 1000.0 if cc > 30 else cc
    if disp <= 0 and bore > 0 and stroke > 0:
        disp = math.pi * 0.25 * (bore / 1000.0) ** 2 * (stroke / 1000.0) * cyl * 1000.0
    if disp <= 0:
        disp = 2.0
    limiter = _ini_num(eng, ["LIMITER"], 0.0)
    if limiter <= 0:
        limiter = _ini_num(eng, ["RPM_THRESHOLD"], 7500.0)
        if limiter <= 0:
            limiter = 7500.0
    idle = _ini_num(eng, ["MINIMUM"], 900.0)
    if idle <= 0:
        idle = 900.0
    limiter_hz = _ini_num(eng, ["LIMITER_HZ"], 0.0)
    boost = 0.0
    for sec_name, sec in eng.items():
        if not sec_name.upper().startswith("TURBO_"):
            continue
        mx = _sec_num(sec, "MAX_BOOST", 0.0)
        wg = _sec_num(sec, "WASTEGATE", 0.0)
        boost = max(boost, min(mx, wg) if wg > 0 else mx)
    return {"cylinders": cyl, "firing_order": firing_order, "displacement_l": round(max(0.3, min(10.0, disp)), 3),
            "limiter_rpm": limiter, "idle_rpm": idle, "limiter_hz": limiter_hz,
            "turbo": boost > 0.0, "boost_stock": boost, "boost_target": boost}


def vec(sec, key):
    x, y, z = (float(v) for v in sec[key].split(",")[:3])
    return [x, y, -z]


def geom(sec):
    strut = sec.get("TYPE", "DWB").strip().upper() == "STRUT"
    g = {"type": "strut" if strut else "dwb",
         "car_lower_front": vec(sec, "WBCAR_BOTTOM_FRONT"), "car_lower_rear": vec(sec, "WBCAR_BOTTOM_REAR"),
         "hub_lower": vec(sec, "WBTYRE_BOTTOM"),
         "car_steer": vec(sec, "WBCAR_STEER"), "hub_steer": vec(sec, "WBTYRE_STEER"),
         "toe_out": float(sec.get("TOE_OUT", "0") or 0), "static_camber_deg": float(sec.get("STATIC_CAMBER", "0") or 0)}
    if strut:
        g["hub_upper"] = vec(sec, "STRUT_TYRE")
        g["car_strut"] = vec(sec, "STRUT_CAR")
    else:
        g["car_upper_front"] = vec(sec, "WBCAR_TOP_FRONT")
        g["car_upper_rear"] = vec(sec, "WBCAR_TOP_REAR")
        g["hub_upper"] = vec(sec, "WBTYRE_TOP")
    return g


def main():
    data_dir, car_json = sys.argv[1], sys.argv[2]
    if not os.path.exists(os.path.join(data_dir, "suspensions.ini")):
        acd = os.path.join(os.path.dirname(os.path.abspath(data_dir.rstrip("/\\"))), "data.acd")
        if os.path.exists(os.path.join(data_dir, "data.acd")) or os.path.exists(acd):
            print("SKIP %s: AC car data is encrypted (data.acd only). Unpack it first." % data_dir)
            return
    ini = read_ini(os.path.join(data_dir, "suspensions.ini"))
    with open(car_json, encoding="utf-8") as f:
        doc = json.load(f)
    spec = doc.get("spec", doc)
    engine = engine_data(data_dir)
    if engine:
        spec.update(engine)
        print("engine:", engine["cylinders"], "cyl", "-".join(str(c) for c in engine["firing_order"]),
              "limiter", engine["limiter_rpm"], "idle", engine["idle_rpm"], "disp", engine["displacement_l"],
              "L", ("turbo %.2f bar" % engine["boost_stock"]) if engine["turbo"] else "na")
    # Springs / dampers / stops (AC: wheel rates, from the design position; thresholds in m/s).
    for key, sec in (("f", "FRONT"), ("r", "REAR")):
        s = ini.get(sec, {})
        n = lambda k, d=0.0: float(s.get(k, d) or d)
        if "SPRING_RATE" in s:
            spec["spring_" + key] = n("SPRING_RATE")
            spec["bump_" + key] = n("DAMP_BUMP")
            spec["rebound_" + key] = n("DAMP_REBOUND")
            spec["susp_" + key] = {"prog": n("PROGRESSIVE_SPRING_RATE"), "bumpstop_up": n("BUMPSTOP_UP"),
                                   "bumpstop_dn": n("BUMPSTOP_DN"), "packer_range": n("PACKER_RANGE"),
                                   "bump_fast": n("DAMP_FAST_BUMP"), "rebound_fast": n("DAMP_FAST_REBOUND"),
                                   "bump_thr": n("DAMP_FAST_BUMPTHRESHOLD", 0.1), "rebound_thr": n("DAMP_FAST_REBOUNDTHRESHOLD", 0.1)}
    # Aero elements (aero.ini WING_n): area = chord x span, AC position (x, y, z fwd) -> body (-x, y, -z).
    aero_path = os.path.join(data_dir, "aero.ini")
    if os.path.exists(aero_path):
        aero = read_ini(aero_path)
        wings = []
        for name in sorted(k for k in aero if k.startswith("WING_")):
            w = aero[name]
            def lut(key):
                fn = w.get(key, "").strip()
                pts = []
                if fn and os.path.exists(os.path.join(data_dir, fn)):
                    for line in open(os.path.join(data_dir, fn), encoding="latin1"):
                        line = line.split(";")[0].strip()
                        if "|" in line:
                            a, b = line.split("|")[:2]
                            pts.append([float(a), float(b)])
                return pts
            x, y, z = (float(v) for v in w.get("POSITION", "0,0,0").split(",")[:3])
            wings.append({"pos": [-x, y, -z], "area": float(w.get("CHORD", 1)) * float(w.get("SPAN", 1)),
                          "angle": float(w.get("ANGLE", 0)), "cl_gain": float(w.get("CL_GAIN", 1)),
                          "cd_gain": float(w.get("CD_GAIN", 1)), "cl": lut("LUT_AOA_CL"), "cd": lut("LUT_AOA_CD")})
        if wings:
            spec["wings"] = wings
            print("wings", len(wings))
    arb = ini.get("ARB", {})
    if "FRONT" in arb:
        spec["arb_f"], spec["arb_r"] = float(arb["FRONT"]), float(arb.get("REAR", 0))
    for key, sec in (("geom_f", "FRONT"), ("geom_r", "REAR")):
        s = ini.get(sec, {})
        if s.get("TYPE", "").upper() in ("DWB", "STRUT"):
            spec[key] = geom(s)
            print(key, spec[key]["type"])
        else:
            print(key, "skipped (type %s)" % s.get("TYPE"))
    with open(car_json, "w", encoding="utf-8") as f:
        json.dump(doc, f, indent=1)


if __name__ == "__main__":
    main()
