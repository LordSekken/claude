"""Adds suspension hardpoints from an AC car's suspensions.ini to a DriftGame car JSON (geom_f / geom_r).

Usage: python add_suspension_geometry.py <AC car data dir> <car.json>

AC hardpoints are relative to the wheel centre, x towards the car centre, y up, z forward. DriftCore wants the
left wheel relative to its wheel centre in body axes (+X towards the car centre, +Y up, -Z forward): (x, y, -z).
"""
import json
import os
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from ac_to_chrono import read_ini  # noqa: E402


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
    ini = read_ini(os.path.join(data_dir, "suspensions.ini"))
    with open(car_json, encoding="utf-8") as f:
        doc = json.load(f)
    spec = doc.get("spec", doc)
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
